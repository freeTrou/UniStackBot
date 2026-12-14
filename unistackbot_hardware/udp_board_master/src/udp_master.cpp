#include "unistackbot_udp_board/udp_master.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "rt_tune/rt_tune.hpp"
#include "unistackbot_bus/master_factory.hpp"
#include "unistackbot_udp_board/board_assembly.hpp"
#include "unistackbot_protocol/board_protocol.hpp"

namespace unistackbot_udp_board
{
using unistackbot_bus::MasterConfig;
using unistackbot_bus::NodeSnapshot;
using unistackbot_protocol::NodeCommand;
using unistackbot_protocol::NodeFeedback;
using NeutralState = unistackbot_statemachine::NeutralState;

namespace
{
inline std::uint64_t nowNs()
{
	return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
		std::chrono::steady_clock::now().time_since_epoch()).count());
}

inline std::uint8_t bitsOf(const bool (&v)[4])
{
	std::uint8_t bits = 0;
	for (std::size_t b = 0; b < 4; ++b)
	{
		bits = static_cast<std::uint8_t>(bits | (v[b] ? (1u << b) : 0u));
	}
	return bits;
}
}   // namespace

UdpMaster::~UdpMaster()
{
	stop();
}

bool UdpMaster::openSocket(const std::string &endpoint)
{
	// endpoint = "dest_ip:dest_port[:bind_port]"
	const auto c1 = endpoint.find(':');
	if (c1 == std::string::npos || c1 == 0 || c1 + 1 >= endpoint.size())
	{
		return false;
	}
	const std::string ip = endpoint.substr(0, c1);
	std::string rest = endpoint.substr(c1 + 1);
	const auto c2 = rest.find(':');
	const int dest_port = std::atoi(rest.substr(0, c2 == std::string::npos ? rest.size() : c2).c_str());
	bind_port_ = static_cast<std::uint16_t>(c2 == std::string::npos ? dest_port
		: std::atoi(rest.substr(c2 + 1).c_str()));
	if (dest_port <= 0 || bind_port_ == 0)
	{
		return false;
	}
	sock_ = socket(AF_INET, SOCK_DGRAM, 0);
	if (sock_ < 0)
	{
		return false;
	}
	sockaddr_in bind_addr{};
	bind_addr.sin_family = AF_INET;
	bind_addr.sin_addr.s_addr = INADDR_ANY;
	bind_addr.sin_port = htons(bind_port_);
	if (bind(sock_, reinterpret_cast<sockaddr *>(&bind_addr), sizeof(bind_addr)) < 0)
	{
		close(sock_);
		sock_ = -1;
		return false;
	}
	const int flags = fcntl(sock_, F_GETFL, 0);
	fcntl(sock_, F_SETFL, flags | O_NONBLOCK);
	std::memset(&board_addr_, 0, sizeof(board_addr_));
	board_addr_.sin_family = AF_INET;
	board_addr_.sin_addr.s_addr = inet_addr(ip.c_str());
	board_addr_.sin_port = htons(static_cast<std::uint16_t>(dest_port));
	return true;
}

bool UdpMaster::start(const MasterConfig &cfg)
{
	if (running_.load())
	{
		return false;
	}
	if (!(cfg.rate_hz > 0.0) || cfg.endpoint.empty() || cfg.nodes.empty())
	{
		return false;
	}
	// 槽上限 = 协议帧容量 (单一事实源住 board_protocol.hpp, 不在此复写数字)
	constexpr std::size_t kMaxSlots =
		unistackbot_protocol::kArmBusCount * unistackbot_protocol::kArmMotorsPerBus +
		unistackbot_protocol::kChassisMotorCount;
	if (cfg.nodes.size() > kMaxSlots)
	{
		return false;
	}
	// V2: 布局必填且须过装配校验 (节点表序 = slots 序; 主站零机型知识)
	if (cfg.board_layout.slots.size() != cfg.nodes.size())
	{
		return false;
	}
	std::string why;
	if (!unistackbot_protocol::validateBoardLayout(cfg.board_layout, &why))
	{
		(void)why;
		return false;
	}
	// 模式字词表校验 (未知字 = 未知事务, start 拒)
	for (std::size_t b = 0; b < 4; ++b)
	{
		switch (cfg.board_ctrl_word[b])
		{
		case unistackbot_protocol::kCtrlWordQuery:
		case unistackbot_protocol::kCtrlWordReset:
		case unistackbot_protocol::kCtrlWordPdMit:
		case unistackbot_protocol::kCtrlWordPcl:
		case unistackbot_protocol::kCtrlWordAdrc:
		case unistackbot_protocol::kCtrlWordSpeedPi:
		case unistackbot_protocol::kCtrlWordCatastrophe:
			break;
		default:
			return false;
		}
	}
	// 名字解析 (MasterConfig 四规则的本实现版): 协议名统一 "udp_board" (聚合帧族
	// 不入 per-node 协议工厂——节点表 protocol 字段在本段只作一致性校验)
	for (std::size_t i = 0; i < cfg.nodes.size(); ++i)
	{
		const std::string &proto = cfg.nodes[i].protocol.empty() ? cfg.protocol : cfg.nodes[i].protocol;
		if (proto != "udp_board")
		{
			return false;   // 诊断: 节点 [i] 协议名非 udp_board
		}
		const std::string &sm = cfg.nodes[i].statemachine.empty() ? cfg.statemachine : cfg.nodes[i].statemachine;
		if (sm.empty())
		{
			return false;   // A批 R4: bus4 节点须装配层显式给 udp_board_chassis (按 slot kind)
		}
	}
	if (!openSocket(cfg.endpoint))
	{
		return false;
	}
	n_ = cfg.nodes.size();
	layout_ = cfg.board_layout;
	period_ = std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / cfg.rate_hz));
	fb_timeout_ns_ = cfg.board_feedback_timeout_s > 0.0
		? static_cast<std::uint64_t>(cfg.board_feedback_timeout_s * 1e9)
		: 500000000ull;
	pump_prio_ = cfg.thread_priority;
	pump_cpu_ = cfg.cpu_affinity;
	// 每总线模式握手初值 + 在册槽统计 (R9: 确认 = 全部在册槽, 非任一)
	for (std::size_t b = 0; b < 4; ++b)
	{
		word_[b] = cfg.board_ctrl_word[b];
		pcl_wanted_[b] = false;
		pcl_pending_[b] = false;
		pcl_done_[b] = true;
		confirmed_[b] = false;
		bus_slots_[b] = 0;
		bus_pcl_slots_[b] = 0;
		if (b < 3)
		{
			for (std::size_t m = 0; m < unistackbot_protocol::kArmMotorsPerBus; ++m)
			{
				pcl_params_[b][m] = cfg.board_pcl[b][m];
				pcl_wanted_[b] = pcl_wanted_[b] || cfg.board_pcl[b][m].enable;
			}
		}
	}
	for (std::size_t i = 0; i < n_; ++i)
	{
		const std::size_t b = layout_.slots[i].bus < 3 ? layout_.slots[i].bus : 3;
		if (layout_.slots[i].kind != unistackbot_protocol::SlotKind::kUnused)
		{
			++bus_slots_[b];
			if (b < 3 && pcl_params_[b][layout_.slots[i].motor].enable)
			{
				++bus_pcl_slots_[b];
			}
		}
	}
	for (std::size_t b = 0; b < 4; ++b)
	{
		if (word_[b] == unistackbot_protocol::kCtrlWordPcl && pcl_wanted_[b])
		{
			pcl_pending_[b] = true;   // HAL 流程: 0x72 补充字先于模式字 (§11.3/待实机)
			pcl_done_[b] = false;
		}
	}
	safety_.clear();
	for (std::size_t i = 0; i < n_; ++i)
	{
		const std::string &sm = cfg.nodes[i].statemachine.empty() ? cfg.statemachine : cfg.nodes[i].statemachine;
		safety_.push_back(unistackbot_statemachine::createNodeSafety(sm));
		if (!safety_.back())
		{
			safety_.clear();
			close(sock_);
			sock_ = -1;
			return false;
		}
	}
	cmd_ch_.init(n_, NodeCommand{});
	state_ch_.init(n_, unistackbot_bus::NodeSnapshot{});
	cmd_rx_.assign(n_, NodeCommand{});
	fb_buf_.assign(n_, NodeFeedback{});
	snap_.assign(n_, unistackbot_bus::NodeSnapshot{});
	idle_.assign(n_, NodeCommand{});
	eff_.assign(n_, NodeCommand{});
	node_bus_.assign(n_, 0);
	node_chassis_.assign(n_, false);
	for (std::size_t i = 0; i < n_; ++i)
	{
		idle_[i] = safety_[i]->idle_command();   // 安全怠速 (start 后未发命令的驻留帧)
		node_bus_[i] = layout_.slots[i].bus < 3 ? layout_.slots[i].bus : 3;
		node_chassis_[i] = node_bus_[i] == 3;
	}
	rx_count_.store(0, std::memory_order_relaxed);
	last_rx_ns_.store(0, std::memory_order_relaxed);
	worst_state_.store(static_cast<std::uint8_t>(NeutralState::kUnknown), std::memory_order_relaxed);
	enable_wanted_.store(0, std::memory_order_relaxed);
	disable_wanted_.store(0, std::memory_order_relaxed);
	fault_clear_wanted_.store(false, std::memory_order_relaxed);
	quick_stop_wanted_.store(false, std::memory_order_relaxed);
	pcl_done_bits_.store(0, std::memory_order_relaxed);
	confirmed_bits_.store(0, std::memory_order_relaxed);
	stop_latched_a_.store(false, std::memory_order_relaxed);
	last_cmd_seq_ = 0;
	invalidated_cmd_seq_ = 0;
	last_state_seq_ = 0;
	prev_fresh_ = false;
	stop_latched_ = false;
	recovery_pending_ = false;
	reset_beats_left_ = 0;
	reset_done_beat_ = 0;
	beat_ = 0;
	running_.store(true, std::memory_order_release);
	pump_ = std::thread([this]() { pumpMain(); });
	return true;
}

void UdpMaster::stop()
{
	if (!running_.exchange(false, std::memory_order_acq_rel))
	{
		return;
	}
	if (pump_.joinable())
	{
		pump_.join();
	}
	if (sock_ >= 0)
	{
		close(sock_);
		sock_ = -1;
	}
}

void UdpMaster::pumpMain()
{
	unistackbot_common::rt_tune::apply(pump_cpu_, pump_prio_, 0, "udp_bus");
	auto next = std::chrono::steady_clock::now();
	while (running_.load(std::memory_order_acquire))
	{
		next += period_;
		std::this_thread::sleep_until(next);
		++beat_;
		const std::uint64_t now = nowNs();

		// ── 意图邮箱消费 (A批 R6: 泵单写者; 外部只投递原子位图, 不触碰安全机) ──
		const std::uint64_t want_en = enable_wanted_.exchange(0, std::memory_order_acq_rel);
		const std::uint64_t want_dis = disable_wanted_.exchange(0, std::memory_order_acq_rel);
		if (want_en != 0u)
		{
			for (std::size_t i = 0; i < n_; ++i)
			{
				if ((want_en >> i) & 1u)
				{
					safety_[i]->request_enable();
				}
			}
		}
		if (want_dis != 0u)
		{
			for (std::size_t i = 0; i < n_; ++i)
			{
				if ((want_dis >> i) & 1u)
				{
					safety_[i]->request_disable();
				}
			}
		}
		if (quick_stop_wanted_.exchange(false, std::memory_order_acq_rel))
		{
			stop_latched_ = true;   // R3: 锁存; 单节点 enable 不清, 出口=复位事务
		}
		if (fault_clear_wanted_.exchange(false, std::memory_order_acq_rel))
		{
			bool any_fault = false;
			for (auto & s : safety_)
			{
				s->request_fault_clear();
				any_fault = any_fault || s->fault_clear_requested();   // 仅 FAULT 机受理
			}
			recovery_pending_ = true;   // R3: 事务完成时解锁停止锁存+作废旧命令
			if (any_fault)
			{
				reset_beats_left_ = 2;   // 复位拍 ×2 (单拍可能被板内时序吞)
				for (std::size_t b = 0; b < 4; ++b)
				{
					pcl_done_[b] = !(word_[b] == unistackbot_protocol::kCtrlWordPcl && pcl_wanted_[b]);
					pcl_pending_[b] = !pcl_done_[b];
					confirmed_[b] = false;   // 板复位后模式可能已丢: 重新握手后才放行运动
				}
			}
			// 无 FAULT 时 = recovery-only 事务: 不打扰板 (不发复位拍/不重握手),
			// 完成判据同样要求复位后无未确认总线 + 新合格帧。
		}

		// ── RX (A批 R11): 每数据报独立校验后才提交; 拒绝包不覆盖已接受字节 ──
		// scratch 1024B: 恰好 474 才收——超长报文在此可见 (普通 474 缓冲会静默截断)。
		// 预算 8 报/拍 (有界)。
		bool have = false;
		for (int drain = 0; drain < 8; ++drain)
		{
			sockaddr_in from{};
			socklen_t flen = sizeof(from);
			const ssize_t r = recvfrom(sock_, scratch_, sizeof(scratch_), MSG_DONTWAIT,
				reinterpret_cast<sockaddr *>(&from), &flen);
			if (r < 0)
			{
				break;   // EAGAIN: 排空完成
			}
			if (r != static_cast<ssize_t>(sizeof(rx_)))
			{
				continue;   // 短包/超长: 拒收, 不覆盖, 继续排空
			}
			if (from.sin_addr.s_addr != board_addr_.sin_addr.s_addr ||
				from.sin_port != board_addr_.sin_port)
			{
				continue;   // 陌生来源: 拒收, 不覆盖, 继续排空
			}
			std::memcpy(rx_, scratch_, sizeof(rx_));   // 合格字节提交 (仅此刻写 rx_)
			have = true;
		}
		if (have && unistackbot_protocol::decodeBoardResponseV2(rx_, sizeof(rx_), layout_,
			unistackbot_protocol::kRunResponseId, fb_buf_.data(), n_))
		{
			last_rx_ns_.store(now, std::memory_order_relaxed);   // 仅合格新反馈推进
			rx_count_.fetch_add(1, std::memory_order_relaxed);
			// D1-R2: 聚合用原三层规则 (kFault > kQuickStop > kUnknown > 首节点态)
			NeutralState agg = NeutralState::kReady;
			bool any = false;
			for (std::size_t i = 0; i < n_; ++i)
			{
				// kNeverSeen 由交换层初值承载: 首帧前状态机吃不到数据 (无 update 调用)
				safety_[i]->update(fb_buf_[i]);
				// R5 清故障事务: 复位拍完成后到达的合格帧 + error==0 + status≠0x7E
				if (safety_[i]->fault_clear_requested() && fb_buf_[i].error_raw == 0u &&
					(fb_buf_[i].state_raw & 0xFFu) != unistackbot_protocol::kCtrlWordCatastrophe &&
					beat_ > reset_done_beat_)
				{
					safety_[i]->acknowledge_fault_clear();
					safety_[i]->confirm_fault_cleared();   // 复位后证据: FAULT 解除
				}
				snap_[i].fb = fb_buf_[i];
				snap_[i].state = safety_[i]->state();
				snap_[i].valid = true;        // R2: 合格新反馈 → 有效
				snap_[i].stamp_ns = now;      // R2: 数据接收时刻 (单调)
				const NeutralState st = snap_[i].state;
				if (!any)
				{
					agg = st;
					any = true;
					continue;
				}
				if (st == NeutralState::kFault ||
					(st == NeutralState::kQuickStop && agg != NeutralState::kFault) ||
					(st == NeutralState::kUnknown && agg != NeutralState::kFault &&
						agg != NeutralState::kQuickStop))
				{
					agg = st;
				}
			}
			worst_state_.store(static_cast<std::uint8_t>(any ? agg : NeutralState::kUnknown),
				std::memory_order_relaxed);
			// 模式确认扫描 (R9: 该总线**全部在册槽** status==期望字才确认——一个电机
			// 确认不证明其余已配置; HAL sendAndVerify 同口径)
			for (std::size_t b = 0; b < 4; ++b)
			{
				if (word_[b] == 0u || bus_slots_[b] == 0u)
				{
					continue;   // 未配置总线/总线无在册槽: 不确认
				}
				std::size_t ok_word = 0;
				std::size_t ok_pcl = 0;
				for (std::size_t i = 0; i < n_; ++i)
				{
					if (node_bus_[i] != b || layout_.slots[i].kind == unistackbot_protocol::SlotKind::kUnused)
					{
						continue;
					}
					const std::uint32_t status = b < 3
						? (fb_buf_[i].state_raw & 0xFFu)
						: (fb_buf_[i].state_raw & 0xFFFFu);
					if (status == word_[b])
					{
						++ok_word;
					}
					if (pcl_pending_[b] && status == 0x72u &&
						(b >= 3 || pcl_params_[b][layout_.slots[i].motor].enable))
					{
						++ok_pcl;
					}
				}
				if (pcl_pending_[b] && ok_pcl >= bus_pcl_slots_[b] && bus_pcl_slots_[b] > 0)
				{
					pcl_pending_[b] = false;
					pcl_done_[b] = true;
				}
				if (pcl_done_[b] && !confirmed_[b] && ok_word >= bus_slots_[b])
				{
					confirmed_[b] = true;
				}
			}
			pcl_done_bits_.store(bitsOf(pcl_done_), std::memory_order_relaxed);
			confirmed_bits_.store(bitsOf(confirmed_), std::memory_order_relaxed);
			state_ch_.publish(snap_);
		}

		// ── R3 恢复事务完成判据: 复位拍已发完 + 复位后已有合格帧 + 已配置总线全部
		//    重新确认 → 解锁停止锁存 + 作废此前的命令流 (旧目标不复活) ──
		if (recovery_pending_ && reset_beats_left_ == 0 && beat_ > reset_done_beat_ &&
			last_rx_ns_.load(std::memory_order_relaxed) > 0)
		{
			bool buses_ok = true;
			for (std::size_t b = 0; b < 4; ++b)
			{
				if (word_[b] != 0u && bus_slots_[b] > 0 && !confirmed_[b])
				{
					buses_ok = false;
				}
			}
			if (buses_ok)
			{
				recovery_pending_ = false;
				stop_latched_ = false;
				invalidated_cmd_seq_ = cmd_ch_.seq();   // 恢复后须新 publish_cmd
			}
		}
		stop_latched_a_.store(stop_latched_, std::memory_order_relaxed);

		// ── 新鲜度: 超时撤销反馈有效性 (valid=false + state kUnknown 信念撤销; 数值
		//    保留供诊断不冒充当前观测, stamp 不刷新——R2) ──
		const std::uint64_t last_rx = last_rx_ns_.load(std::memory_order_relaxed);
		const bool fb_fresh = last_rx != 0u && now - last_rx < fb_timeout_ns_;
		if (!fb_fresh && prev_fresh_)
		{
			for (std::size_t i = 0; i < n_; ++i)
			{
				snap_[i].state = NeutralState::kUnknown;
				snap_[i].valid = false;
			}
			worst_state_.store(static_cast<std::uint8_t>(NeutralState::kUnknown), std::memory_order_relaxed);
			state_ch_.publish(snap_);   // 失鲜发布一次 (旧反馈重读不刷新)
		}
		prev_fresh_ = fb_fresh;

		// ── TX: 命令选源 + 逐节点门控 (最终门控; R3 三态分治) ──
		// 命令流 (变化才全量 read, seq 轮询; serial 先例)。R3: 停止/恢复作废序号后,
		// 旧命令流不复活——live = 有新 publish 且序号未被作废。
		if (cmd_ch_.seq() != last_cmd_seq_)
		{
			// A bounded read miss leaves the previous frame and sequence intact.
			(void)cmd_ch_.read(cmd_rx_.data(), cmd_rx_.size(), last_cmd_seq_);
		}
		const bool cmd_live = last_cmd_seq_ != invalidated_cmd_seq_ &&
			cmd_ch_.frameKind(last_cmd_seq_) == decltype(cmd_ch_)::FrameKind::kLive;

		for (std::size_t i = 0; i < n_; ++i)
		{
			const auto & ns = *safety_[i];
			NodeCommand eff{};
			if (reset_beats_left_ > 0)
			{
				eff = NodeCommand{};   // 复位拍载荷全零化 (golden: 零化帧语义)
			}
			else if (stop_latched_)
			{
				eff = ns.safety_stop_command();   // 软停保持 (臂=锚定实测位零速; bus4=零占位)
			}
			else if (ns.state() == NeutralState::kFault)
			{
				eff = ns.disable_command();
			}
			else if (ns.disable_requested())
			{
				eff = ns.disable_command();   // 驱动断能 (显式操作员; 与软停分治)
			}
			else if (!cmd_live)
			{
				eff = idle_[i];   // 安全怠速 (命令流未开始/已被停止作废)
			}
			else if (!confirmed_[node_bus_[i]])
			{
				eff = idle_[i];   // 总线模式未确认: 不开放运动使能 (§12.1-5)
			}
			else if (!fb_fresh)
			{
				// 通信失效: 冻结最后锚定 (保持 pos + **零速**——不重发非零速度旧目标,
				// R3; enable/增益保留 = 位置保持, 板看门狗由帧节拍维持)
				eff = eff_[i];
				eff.speed = 0.0;
			}
			else if (ns.enable_requested())
			{
				eff = ns.enable_command();   // 锚定实测位 (使能不产生运动)
			}
			else
			{
				// 运动授权 (R4 分置): 臂 = enable 位证据 (kEnabled);
				// bus4 = 模式确认证据 (confirmed 已过 + kReady——无使能位不捏造)
				const bool authorized = node_chassis_[i]
					? ns.state() == NeutralState::kReady
					: ns.state() == NeutralState::kEnabled;
				const bool finite = std::isfinite(cmd_rx_[i].position) && std::isfinite(cmd_rx_[i].speed) &&
					std::isfinite(cmd_rx_[i].kp) && std::isfinite(cmd_rx_[i].kd) && std::isfinite(cmd_rx_[i].tau);
				if (authorized && finite)
				{
					eff = cmd_rx_[i];   // 正常命令流
				}
				else
				{
					eff = eff_[i];   // 未授权/非有限值: 冻结
					eff.speed = 0.0;
				}
			}
			// 增益单一来源 = 槽位配置 (§11.1 产品配置; 使能/正常流同源注入)
			eff.kp = layout_.slots[i].pcl_kp;
			eff.kd = layout_.slots[i].pcl_kd;
			eff_[i] = eff;
		}
		// 每总线模式字 (帧面): 复位拍全 Reset; PCL 0x72 未确认总线=查询形态 0x00
		// (递减在发送后——两拍复位帧全程带 Reset 字)
		const bool reset_frame = reset_beats_left_ > 0;
		std::uint8_t words[4] = {0, 0, 0, 0};
		for (std::size_t b = 0; b < 4; ++b)
		{
			words[b] = reset_frame ? unistackbot_protocol::kCtrlWordReset
				: (pcl_done_[b] ? word_[b] : 0x00);
		}
		if (unistackbot_protocol::encodeBoardControlV2(eff_.data(), n_, layout_, words, tx_, sizeof(tx_)))
		{
			tx_[0] = static_cast<std::uint8_t>(now & 0xFF);   // ts 滚动章
			sendto(sock_, tx_, sizeof(tx_), 0,
				reinterpret_cast<const sockaddr *>(&board_addr_), sizeof(board_addr_));
		}
		else
		{
			// 门控后仍拒收 = 主站装配 bug (输入已全预校验) → 兜底全停帧, 绝不静默断流
			std::fill(eff_.begin(), eff_.end(), NodeCommand{});
			std::uint8_t safe_words[4] = {0, 0, 0, 0};
			for (std::size_t b = 0; b < 4; ++b)
			{
				safe_words[b] = pcl_done_[b] ? word_[b] : 0x00;
			}
			if (unistackbot_protocol::encodeBoardControlV2(eff_.data(), n_, layout_, safe_words, tx_, sizeof(tx_)))
			{
				tx_[0] = static_cast<std::uint8_t>(now & 0xFF);
				sendto(sock_, tx_, sizeof(tx_), 0,
					reinterpret_cast<const sockaddr *>(&board_addr_), sizeof(board_addr_));
			}
		}

		if (reset_frame)
		{
			--reset_beats_left_;
			if (reset_beats_left_ == 0)
			{
				reset_done_beat_ = beat_;   // R5: 此 beat 之后的合格帧才可作为清故障证据
			}
		}

		// PCL 0x72 补充字重发 (pending 总线; 每 25 拍一帧 ≈50ms@500Hz, 受控重试)
		if ((beat_ % 25u) == 0u)
		{
			for (std::size_t b = 0; b < 3; ++b)
			{
				if (pcl_pending_[b])
				{
					if (unistackbot_protocol::encodePclConfigFrame(static_cast<std::uint8_t>(b),
						pcl_params_[b], pcl_tx_, sizeof(pcl_tx_)))
					{
						pcl_tx_[0] = static_cast<std::uint8_t>(now & 0xFF);
						sendto(sock_, pcl_tx_, sizeof(pcl_tx_), 0,
							reinterpret_cast<const sockaddr *>(&board_addr_), sizeof(board_addr_));
					}
				}
			}
		}
	}
}

void UdpMaster::publish_cmd(const NodeCommand *cmds, std::size_t n)
{
	if (cmds == nullptr || n != n_)
	{
		return;   // 交换层尺寸契约 (调用方 bug 静默忽略)
	}
	// §12.3: 普通命令不清除停止/故障锁存——恢复唯一出口 = fault_clear 复位事务 (R3)
	cmd_ch_.publish(cmds, n);
}

bool UdpMaster::take_state(std::vector<NodeSnapshot> &out)
{
	if (out.size() < n_)
	{
		out.resize(n_);
	}
	std::uint64_t seq = 0;
	if (!state_ch_.read(out.data(), out.size(), seq))
	{
		return false;
	}
	if (seq == last_state_seq_)
	{
		return false;   // R2 契约: 同一快照重读 → false (true 只代表新发布)
	}
	last_state_seq_ = seq;
	return true;
}

void UdpMaster::enable(std::uint8_t node_id)
{
	// A批 R3/R6: 只投递意图位; 不触碰安全机; **不清除 quick_stop 锁存**
	if (node_id < n_ && node_id < 64)
	{
		enable_wanted_.fetch_or(1ull << node_id, std::memory_order_acq_rel);
	}
}

void UdpMaster::disable(std::uint8_t node_id)
{
	if (node_id < n_ && node_id < 64)
	{
		disable_wanted_.fetch_or(1ull << node_id, std::memory_order_acq_rel);
	}
}

void UdpMaster::fault_clear()
{
	// 复位事务入口 (R3/R5): 请求清故障 + 复位拍 + 模式重握手; 事务完成时才解锁
	// 停止锁存并作废旧命令流。清故障与重新使能分走 (enable 意图另发)。
	fault_clear_wanted_.store(true, std::memory_order_release);
}

NeutralState UdpMaster::state() const
{
	// A批 R6: 读泵发布的原子 worst-of 快照——外部不再直读安全机 (单写者)
	return static_cast<NeutralState>(worst_state_.load(std::memory_order_acquire));
}

UdpMaster::BoardDiag UdpMaster::diag() const
{
	BoardDiag d;
	const std::uint8_t done = pcl_done_bits_.load(std::memory_order_relaxed);
	const std::uint8_t conf = confirmed_bits_.load(std::memory_order_relaxed);
	for (std::size_t b = 0; b < 4; ++b)
	{
		d.word[b] = word_[b];
		d.pcl_done[b] = ((done >> b) & 1u) != 0u;
		d.confirmed[b] = ((conf >> b) & 1u) != 0u;
	}
	d.rx_frames = rx_count_.load(std::memory_order_relaxed);
	d.last_rx_ns = last_rx_ns_.load(std::memory_order_relaxed);
	d.fresh = d.last_rx_ns != 0u && nowNs() - d.last_rx_ns < fb_timeout_ns_;
	d.stop_latched = stop_latched_a_.load(std::memory_order_relaxed);
	return d;
}

bool UdpMaster::registerToMasterFactory()
{
	const bool registered = unistackbot_bus::registerMaster("udp",
		[]() -> std::unique_ptr<MasterBase> { return std::make_unique<UdpMaster>(); });
	return unistackbot_bus::registerBusConfigurator("udp", &configureUdpBoard) && registered;
}

}  // namespace unistackbot_udp_board
