#include "unistackbot_robot_system/robot_system.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>

#include <yaml-cpp/yaml.h>

#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"
#include "unistackbot_bus/master_factory.hpp"
#include "unistackbot_protocol/board_protocol.hpp"
#include "unistackbot_statemachine/neutral_state.hpp"
#include "unistackbot_udp_board/board_assembly.hpp"
#include "unistackbot_udp_board/udp_master.hpp"
#include "unistackbot_serial/serial_master.hpp"
#include "unistackbot_canfd/canfd_master.hpp"

namespace unistackbot_robot_system
{

static auto & logger() { static auto lg = rclcpp::get_logger("robot_system"); return lg; }

void RobotSystem::registerKnownBuses()
{
	// 组合根注册表 (加总线 = 加一行; 各包自注册幂等)
	static const bool done = []() {
		(void)unistackbot_udp_board::UdpMaster::registerToMasterFactory();
		(void)unistackbot_serial::registerToMasterFactory();
		(void)unistackbot_canfd::registerToMasterFactory();
		return true;
	}();
	(void)done;
}

// ── D3-B: 物理整板槽位库存 (board_layout_file) ──
// 逻辑装配 (deploy/2 parts) 裁剪公开关节不改变物理帧: 库存 = 全部已安装电机
// (不伪装 kUnused), URDF joint = 逻辑导出子集。双源对账: URDF 关节声明了 slot param
// 时与库存逐字段比较, 不一致拒启 (装配资产漂移防线)。
namespace
{
struct PhysNode
{
	std::string name;
	unistackbot_udp_board::JointSlot slot;
};

[[nodiscard]] bool loadBoardLayoutFile(const std::string & path, std::vector<PhysNode> & nodes,
	std::string & error)
{
	YAML::Node doc;
	try
	{
		doc = YAML::LoadFile(path);
	}
	catch (const YAML::Exception & e)
	{
		error = "板库存 yaml 读取失败: " + std::string(e.what());
		return false;
	}
	if (!doc["joints"] || !doc["joints"].IsSequence())
	{
		error = "板库存缺 joints 序列: " + path;
		return false;
	}
	std::map<std::string, bool> seen;
	for (const auto & j : doc["joints"])
	{
		PhysNode n;
		if (!j["name"] || !j["kind"] || !j["bus"] || !j["motor"])
		{
			error = "板库存条目缺 name/kind/bus/motor: " + path;
			return false;
		}
		n.name = j["name"].as<std::string>();
		if (seen.count(n.name) != 0)
		{
			error = "板库存关节重名: " + n.name;
			return false;
		}
		seen[n.name] = true;
		// 槽位字段复用 parseJointSlot 的词表与缺省 (kind 字符串 → SlotKind/状态机选择)
		std::unordered_map<std::string, std::string> p;
		p["slot_kind"] = j["kind"].as<std::string>();
		p["slot_bus"] = std::to_string(j["bus"].as<int>());
		p["slot_motor"] = std::to_string(j["motor"].as<int>());
		if (j["direction"]) { p["slot_direction"] = j["direction"].as<std::string>(); }
		if (j["rx_extra_sign"]) { p["slot_rx_extra_sign"] = j["rx_extra_sign"].as<std::string>(); }
		if (j["pcl_kp"]) { p["slot_pcl_kp"] = j["pcl_kp"].as<std::string>(); }
		if (j["pcl_kd"]) { p["slot_pcl_kd"] = j["pcl_kd"].as<std::string>(); }
		n.slot = unistackbot_udp_board::parseJointSlot(p);
		if (n.slot.slot.kind == unistackbot_protocol::SlotKind::kUnused)
		{
			error = "板库存条目 kind 不在词表 (arm_head|wheel_drive|steer|lift): " + n.name;
			return false;
		}
		nodes.push_back(std::move(n));
	}
	if (nodes.empty())
	{
		error = "板库存为空: " + path;
		return false;
	}
	return true;
}

// 双源槽位对账: URDF slot param 与库存逐字段相等 (未声明字段跳过——库存为单一来源)
[[nodiscard]] bool slotParamsMatch(const std::unordered_map<std::string, std::string> & urdf,
	const unistackbot_protocol::SlotConv & slot, std::string & why)
{
	// 每次调用现算 (static 会固化首次传入的 slot 值——实测所有关节都跟第一个关节比, 装配对账全错)
	const struct { const char * key; double value; } fields[] = {
		{"slot_bus", static_cast<double>(slot.bus)},
		{"slot_motor", static_cast<double>(slot.motor)},
		{"slot_direction", slot.direction},
		{"slot_rx_extra_sign", slot.rx_extra_sign},
		{"slot_pcl_kp", slot.pcl_kp},
		{"slot_pcl_kd", slot.pcl_kd},
	};
	for (const auto & f : fields)
	{
		const auto it = urdf.find(f.key);
		if (it == urdf.end())
		{
			continue;
		}
		if (std::atof(it->second.c_str()) != f.value)
		{
			why = std::string(f.key) + "=" + it->second + " vs 库存 " + std::to_string(f.value);
			return false;
		}
	}
	const auto kind = urdf.find("slot_kind");
	if (kind != urdf.end())
	{
		std::unordered_map<std::string, std::string> p{{"slot_kind", kind->second}};
		const auto parsed = unistackbot_udp_board::parseJointSlot(p);
		if (parsed.slot.kind != slot.kind)
		{
			why = std::string("slot_kind=") + kind->second + " vs 库存 kind 不一致";
			return false;
		}
	}
	return true;
}
}  // namespace


hardware_interface::CallbackReturn RobotSystem::on_init(const hardware_interface::HardwareInfo & info)
{
	if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
	{
		return hardware_interface::CallbackReturn::ERROR;
	}
	const auto & params = info_.hardware_parameters;
	auto it = params.find("bus");
	if (it == params.end() || it->second.empty())
	{
		RCLCPP_ERROR(logger(), "robot_system: 缺 <param name=\"bus\"> (总线名 = createMaster 工厂 key)");
		return hardware_interface::CallbackReturn::ERROR;
	}
	const std::string bus = it->second;
	it = params.find("endpoint");
	if (it == params.end() || it->second.empty())
	{
		RCLCPP_ERROR(logger(), "robot_system: 缺 <param name=\"endpoint\"> (格式由总线解释)");
		return hardware_interface::CallbackReturn::ERROR;
	}
	double rate_hz = 500.0;
	it = params.find("rate_hz");
	if (it != params.end())
	{
		rate_hz = std::atof(it->second.c_str());
	}

	// 节点表 = URDF joint 声明序 (槽位表 = 逐关节 param; state-only 关节 = 只读节点)
	joint_names_.clear();
	unistackbot_bus::MasterConfig cfg;
	cfg.endpoint = params.at("endpoint");
	cfg.rate_hz = rate_hz;
	wait_ready_s_ = 0.0;
	if ((it = params.find("wait_ready_s")) != params.end())
	{
		wait_ready_s_ = std::atof(it->second.c_str());
	}
	if ((it = params.find("protocol")) != params.end())
	{
		cfg.protocol = it->second;
	}
	if ((it = params.find("statemachine")) != params.end())
	{
		cfg.statemachine = it->second;
	}
	if ((it = params.find("board_feedback_timeout_s")) != params.end())
	{
		cfg.board_feedback_timeout_s = std::atof(it->second.c_str());
	}
	// 每总线模式字 ("0x04,0x04,0x04,0x00"; 缺 = 全 0x00 = 全总线不开放运动)
	if ((it = params.find("board_ctrl_words")) != params.end())
	{
		const std::string & ws = it->second;
		std::size_t b = 0, start = 0;
		while (b < 4 && start <= ws.size())
		{
			const auto comma = ws.find(',', start);
			cfg.board_ctrl_word[b] = static_cast<std::uint8_t>(
				std::strtoul(ws.substr(start, comma == std::string::npos ? ws.size() - start : comma - start).c_str(),
					nullptr, 0));
			++b;
			if (comma == std::string::npos)
			{
				break;
			}
			start = comma + 1;
		}
	}
	// ── D2 (R8 权限源头统一): 运动允许集单一权威 = profile 文件 ──
	// motion_profile_file (hardware param, xacro 以 $(find unistackbot_bringup) 解析安装位):
	//   groups.*.joints 并集 = 允许集; 允许集含 URDF 未声明关节 / 关节名不存在 → 拒启;
	//   文件缺失/解析失败 → 拒启 (缺项明确失败, 不静默降级)。
	// 未设置 profile → 回退 URDF 逐关节 motion 参数 (旧配方; 打日志标"旧权限源")。
	std::vector<std::string> profile_allow;
	std::string profile_name;
	bool profile_authoritative = false;
	const std::string topology_path =
		(it = params.find("topology_file")) != params.end() ? it->second : "";
	if ((it = params.find("motion_profile_file")) != params.end() && !it->second.empty())
	{
		const std::string pf = it->second;
		try
		{
			const YAML::Node prof = YAML::LoadFile(pf);
			profile_name = prof["profile"] ? prof["profile"].as<std::string>() : "";
			// D2-R2: profile 以**组名**引用 topology 定义的组 (schema profile/1)
			if (!prof["motion_allow"] || !prof["motion_allow"]["groups"])
			{
				RCLCPP_ERROR(logger(), "robot_system: profile '%s' 缺 motion_allow.groups——拒启", pf.c_str());
				return hardware_interface::CallbackReturn::ERROR;
			}
			// topology_file 必填 (组定义权威): 缺文件/缺组 = 拒启 (反向校验, 总线启动前)
			if (topology_path.empty())
			{
				RCLCPP_ERROR(logger(), "robot_system: 缺 topology_file (profile 组名引用的组定义权威)——拒启");
				return hardware_interface::CallbackReturn::ERROR;
			}
			const YAML::Node topo = YAML::LoadFile(topology_path);
			if (!topo["groups"])
			{
				RCLCPP_ERROR(logger(), "robot_system: topology '%s' 缺 groups——拒启", topology_path.c_str());
				return hardware_interface::CallbackReturn::ERROR;
			}
			std::map<std::string, std::vector<std::string>> groups;
			for (const auto & g : topo["groups"])
			{
				std::vector<std::string> js;
				for (const auto & jn : g.second["joints"])
				{
					js.push_back(jn.as<std::string>());
				}
				groups[g.first.as<std::string>()] = js;
			}
			// 展开 profile 引用的组 → 允许集; 未知组名 = 拒启 (反向校验 ①)
			for (const auto & gn : prof["motion_allow"]["groups"])
			{
				const std::string name = gn.as<std::string>();
				const auto itg = groups.find(name);
				if (itg == groups.end())
				{
					RCLCPP_ERROR(logger(), "robot_system: profile 引用未知组 '%s' (topology 未定义)——拒启", name.c_str());
					return hardware_interface::CallbackReturn::ERROR;
				}
				for (const auto & jn : itg->second)
				{
					profile_allow.push_back(jn);
				}
			}
			if (profile_allow.empty())
			{
				RCLCPP_ERROR(logger(), "robot_system: profile '%s' 允许集为空——拒启", pf.c_str());
				return hardware_interface::CallbackReturn::ERROR;
			}
			profile_authoritative = true;
		}
		catch (const YAML::Exception & e)
		{
			RCLCPP_ERROR(logger(), "robot_system: profile/topology '%s' 解析失败 (%s)——拒启", pf.c_str(), e.what());
			return hardware_interface::CallbackReturn::ERROR;
		}
	}

	std::size_t motion_count = 0;
	// ── D3-B 装配接缝: board_layout_file = 物理整板库存 (节点表 = 库存全集,
	//    URDF joint = 逻辑导出子集); 未设置 = 旧行为 (URDF joint 即物理库存)。
	const auto layout_it = params.find("board_layout_file");
	const bool use_layout_file = layout_it != params.end() && !layout_it->second.empty();
	std::vector<PhysNode> phys_nodes;
	if (use_layout_file)
	{
		std::string load_err;
		if (!loadBoardLayoutFile(layout_it->second, phys_nodes, load_err))
		{
			RCLCPP_ERROR(logger(), "robot_system: %s——拒启", load_err.c_str());
			return hardware_interface::CallbackReturn::ERROR;
		}
		RCLCPP_INFO(logger(), "robot_system: 板库存 '%s' (%zu 物理槽; 逻辑导出 = URDF 声明子集)",
			layout_it->second.c_str(), phys_nodes.size());
	}
	// 物理节点循环: 库存模式 = 库存条目建节点; 旧模式 = URDF joint 逐条
	if (use_layout_file)
	{
		for (const auto & pn : phys_nodes)
		{
			joint_names_.push_back(pn.name);
			cfg.board_layout.slots.push_back(pn.slot.slot);
			unistackbot_bus::NodeSpec spec;
			spec.id = static_cast<std::uint8_t>(cfg.nodes.size());
			// A批 R4: 反馈能力分置 (bus4 → udp_board_chassis; 臂/头 → udp_board)
			spec.statemachine = pn.slot.statemachine;
			cfg.nodes.push_back(spec);
			// 库存模式: 运动权限只授予逻辑关节 (下方 URDF 映射回填); 非逻辑物理槽 false
			motion_.push_back(false);
			anchor_ok_.push_back(false);
			seeded_.push_back(false);
			arm_kind_.push_back(pn.slot.slot.kind == unistackbot_protocol::SlotKind::kArmHead);
			cruise_.push_back(0.0);
		}
		// URDF 逻辑关节 → 物理槽映射 + 双源对账 + 权限回填
		for (const auto & j : info_.joints)
		{
			const auto pit = std::find(joint_names_.begin(), joint_names_.end(), j.name);
			if (pit == joint_names_.end())
			{
				RCLCPP_ERROR(logger(), "robot_system: 逻辑关节 '%s' 不在物理板库存中——拒启 "
					"(逻辑装配不得超过已安装电机)", j.name.c_str());
				return hardware_interface::CallbackReturn::ERROR;
			}
			const std::size_t idx = static_cast<std::size_t>(pit - joint_names_.begin());
			std::string why;
			if (!slotParamsMatch(j.parameters, cfg.board_layout.slots[idx], why))
			{
				RCLCPP_ERROR(logger(), "robot_system: 关节 '%s' URDF slot param 与板库存不一致 (%s)——拒启",
					j.name.c_str(), why.c_str());
				return hardware_interface::CallbackReturn::ERROR;
			}
			bool motion = false;
			if (profile_authoritative)
			{
				motion = std::find(profile_allow.begin(), profile_allow.end(), j.name) != profile_allow.end();
			}
			else
			{
				const bool legacy_ok = params.count("allow_legacy_motion_params") != 0 &&
					params.at("allow_legacy_motion_params") == "true";
				motion = legacy_ok && j.parameters.count("motion") != 0 && j.parameters.at("motion") == "true";
			}
			motion_[idx] = motion;
			motion_count += motion ? 1 : 0;
			const auto mv = j.parameters.find("max_velocity");
			cruise_[idx] = mv != j.parameters.end() ? std::atof(mv->second.c_str()) : 0.0;
			logical_names_.push_back(j.name);
			logical_phys_.push_back(idx);
		}
	}
	else
	{
		for (const auto & j : info_.joints)
		{
			joint_names_.push_back(j.name);
			const auto js = unistackbot_udp_board::parseJointSlot(j.parameters);
			cfg.board_layout.slots.push_back(js.slot);
			unistackbot_bus::NodeSpec spec;
			spec.id = static_cast<std::uint8_t>(cfg.nodes.size());
			// A批 R4: 反馈能力分置——bus4 (底盘/升降) 无使能位, 状态机走
			// udp_board_chassis (干净帧→kReady 永不 kEnabled); 臂/头走 udp_board (bit8)
			spec.statemachine = js.statemachine;
			cfg.nodes.push_back(spec);
			// 运动权限: profile 权威 → 允许集成员判定; 旧 URDF motion 参数仅无 profile 时回退
			bool motion = false;
			if (profile_authoritative)
			{
				motion = std::find(profile_allow.begin(), profile_allow.end(), j.name) != profile_allow.end();
			}
			else
			{
				// 旧 URDF motion 参数回退: 显式配方门控 (D2-R2; 默认 OFF——普通部署漏配拒启,
				// 不悄悄换权限源; 旧隔离回归链配方显式 ON)
				const bool legacy_ok = params.count("allow_legacy_motion_params") != 0 &&
					params.at("allow_legacy_motion_params") == "true";
				motion = legacy_ok && j.parameters.count("motion") != 0 && j.parameters.at("motion") == "true";
			}
			motion_.push_back(motion);
			motion_count += motion ? 1 : 0;
			anchor_ok_.push_back(false);
			seeded_.push_back(false);
			arm_kind_.push_back(cfg.board_layout.slots.back().kind == unistackbot_protocol::SlotKind::kArmHead);
			const auto mv = j.parameters.find("max_velocity");
			cruise_.push_back(mv != j.parameters.end() ? std::atof(mv->second.c_str()) : 0.0);
			// 缺省模式: 逻辑面 = 恒等映射 (URDF joint 即物理节点)
			logical_names_.push_back(j.name);
			logical_phys_.push_back(joint_names_.size() - 1);
		}
	}
	// D2-R2 反向校验 ②: 允许集关节必须存在于 URDF ros2_control 块——
	// profile 拼错的名字此前被静默忽略 (仅正向成员查询); 现在未知名字 = 拒启,
	// 且在总线 start 之前 (节点循环已建完 joint_names_)
	if (profile_authoritative)
	{
		for (const auto & allow : profile_allow)
		{
			if (std::find(joint_names_.begin(), joint_names_.end(), allow) == joint_names_.end())
			{
				RCLCPP_ERROR(logger(), "robot_system: 允许集关节 '%s' 不在 URDF ros2_control 声明中——拒启 (总线启动前反向校验)",
					allow.c_str());
				return hardware_interface::CallbackReturn::ERROR;
			}
		}
	}
	std::string why;
	if (!unistackbot_protocol::validateBoardLayout(cfg.board_layout, &why))
	{
		RCLCPP_ERROR(logger(), "robot_system: 槽位布局校验失败 (%s)", why.c_str());
		return hardware_interface::CallbackReturn::ERROR;
	}
	const std::size_t n = joint_names_.size();
	cmd_pos_.assign(n, 0.0);
	state_pos_.assign(n, 0.0);
	state_vel_.assign(n, 0.0);
	state_eff_.assign(n, 0.0);
	cmd_tx_.assign(n, unistackbot_protocol::NodeCommand{});
	snap_.assign(n, unistackbot_bus::NodeSnapshot{});
	valid_.assign(n, 0.0);   // D2: 反馈有效伴生量 (export 指针在 on_init 定址; on_configure 只重置值)
	stamp_.assign(n, 0.0);   // D2-R4 (修1): 源时间伴生量定容 (同批评审指出的越界缺口)
	// D2-R4 (修3 前移): 漏配 profile 在**主站创建/启动之前**拒绝——
	// 原检查位于 master_->start 之后 (主站已带旧权限源运行, 拒启无效)。
	// 此处 profile_authoritative=false = 文件未设 (解析失败路径已在上方 return)
	const bool legacy_ok = params.count("allow_legacy_motion_params") != 0 &&
		params.at("allow_legacy_motion_params") == "true";
	if (!profile_authoritative && !legacy_ok)
	{
		RCLCPP_ERROR(logger(), "robot_system: 缺 motion_profile_file 且未显式启用 allow_legacy_motion_params——拒启 (主站启动前)");
		return hardware_interface::CallbackReturn::ERROR;
	}
	if (legacy_ok)
	{
		RCLCPP_WARN(logger(), "robot_system: 旧 URDF 权限源 (显式隔离配方 allow_legacy_motion_params=true)");
	}

	// D2-H1: 板级参数从后端装配入口解析 (ctrl_words/timeout)
	const auto board = unistackbot_udp_board::parseBoardParams(params);
	cfg.board_ctrl_word[0] = board.ctrl_words[0];
	cfg.board_ctrl_word[1] = board.ctrl_words[1];
	cfg.board_ctrl_word[2] = board.ctrl_words[2];
	cfg.board_ctrl_word[3] = board.ctrl_words[3];
	cfg.board_feedback_timeout_s = board.feedback_timeout_s;

	registerKnownBuses();
	master_ = unistackbot_bus::createMaster(bus);
	if (!master_)
	{
		RCLCPP_ERROR(logger(), "robot_system: createMaster('%s') 失败 (未注册的总线名)", bus.c_str());
		return hardware_interface::CallbackReturn::ERROR;
	}
	if (!master_->start(cfg))
	{
		RCLCPP_ERROR(logger(), "robot_system: 总线 '%s' start 拒绝 (endpoint=%s, %zu 节点)",
			bus.c_str(), cfg.endpoint.c_str(), n);
		master_.reset();
		return hardware_interface::CallbackReturn::ERROR;
	}
	if (profile_authoritative)
	{
		// D2 装配证据行: 允许集逐名 (可追溯; 数量≠覆盖证明)
		std::string allow_list;
		for (std::size_t i = 0; i < joint_names_.size(); ++i)
		{
			if (motion_[i])
			{
				allow_list += (allow_list.empty() ? "" : ",") + joint_names_[i];
			}
		}
		RCLCPP_INFO(logger(), "robot_system: profile '%s' 权威, 允许集 (%zu 轴): [%s]",
			profile_name.c_str(), motion_count, allow_list.c_str());
	}
	RCLCPP_INFO(logger(), "robot_system: 总线 '%s' 启动 (%zu 关节, 运动权限 %zu 轴, 模式字 [%02X %02X %02X %02X], %s @%.0fHz)",
		bus.c_str(), n, motion_count,
		cfg.board_ctrl_word[0], cfg.board_ctrl_word[1], cfg.board_ctrl_word[2], cfg.board_ctrl_word[3],
		cfg.endpoint.c_str(), rate_hz);
	return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotSystem::on_configure(const rclcpp_lifecycle::State &)
{
	// A批 R1: 重新 configure 清旧锚点/播种授权——首份有效快照重新播种前不发任何目标
	std::fill(cmd_pos_.begin(), cmd_pos_.end(), 0.0);
	std::fill(state_pos_.begin(), state_pos_.end(), 0.0);
	std::fill(state_vel_.begin(), state_vel_.end(), 0.0);
	std::fill(anchor_ok_.begin(), anchor_ok_.end(), false);
	std::fill(seeded_.begin(), seeded_.end(), false);
	std::fill(valid_.begin(), valid_.end(), 0.0);   // D2-R3 (修2): 锚点重置时有效标志一并清零
	return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotSystem::on_activate(const rclcpp_lifecycle::State &)
{
	// 激活 = 走总线接口 (2026-11-02 用户纠偏): 等就绪用 state() (总线状态机持有 kNeverSeen
	// → 首帧语义, 不自写探测循环), 使能走 enable() 意图 (协议语义住安全机)。
	// wait_ready_s > 0 时: 等 state() 离开 kUnknown (首帧已喂状态机) → 逐节点发使能意图。
	// 超时 = 板未上电/endpoint 不通, 拒激活 (诚实失败, 重试即活)。0 = 不等 (kinematic)。
	if (wait_ready_s_ > 0.0 && master_)
	{
		RCLCPP_INFO(logger(), "robot_system: 等总线就绪 (上限 %.1fs)...", wait_ready_s_);
		const auto deadline = std::chrono::steady_clock::now() +
			std::chrono::duration<double>(wait_ready_s_);
		while (std::chrono::steady_clock::now() < deadline)
		{
			if (master_->state() != unistackbot_statemachine::NeutralState::kUnknown)
			{
				break;
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(5));
		}
		if (master_->state() == unistackbot_statemachine::NeutralState::kUnknown)
		{
			RCLCPP_ERROR(logger(),
				"robot_system: %.1fs 内总线未就绪 (板未上电/endpoint 不通), 拒激活", wait_ready_s_);
			return hardware_interface::CallbackReturn::ERROR;
		}
		for (std::uint8_t i = 0; i < joint_names_.size(); ++i)
		{
			master_->enable(i);   // 意图请求: 安全机守卫 (READY 才受), 泵下一拍发协议使能帧
		}
		RCLCPP_INFO(logger(), "robot_system: 总线就绪, %zu 节点使能意图已发, 激活",
			joint_names_.size());
		return hardware_interface::CallbackReturn::SUCCESS;
	}
	RCLCPP_INFO(logger(), "robot_system: 激活");
	return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
	// 断使能意图 (与 on_activate 的 enable 对称; MasterBase 契约: 泵经安全机守卫下一拍发协议
	// 断能帧)。语义警示: 断能 = 无保持力 (BoardSafety disable=kStop), 无刹车关节会掉——
	// ros2_control deactivate 本义即"停止控制", 这是正确的安全默认。
	if (master_)
	{
		for (std::uint8_t i = 0; i < joint_names_.size(); ++i)
		{
			master_->disable(i);
		}
	}
	RCLCPP_INFO(logger(), "robot_system: 去激活 (%zu 节点断使能意图已发)", joint_names_.size());
	return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RobotSystem::export_state_interfaces()
{
	// D3-B: 导出面 = 逻辑关节 (URDF 声明序); 缺省模式 logical_phys_ = 恒等, 与旧版一致。
	// 指针定址到物理槽位存储 (反馈随物理帧走, 逻辑装配只决定公开面)。
	std::vector<hardware_interface::StateInterface> interfaces;
	for (std::size_t i = 0; i < logical_names_.size(); ++i)
	{
		const std::size_t p = logical_phys_[i];
		interfaces.emplace_back(logical_names_[i], "position", &state_pos_[p]);
		interfaces.emplace_back(logical_names_[i], "velocity", &state_vel_[p]);
		interfaces.emplace_back(logical_names_[i], "effort", &state_eff_[p]);
		// D2 反馈健康接缝: valid 伴生状态接口 (1=最新合格反馈, 0=失鲜/未发布;
		// 数值旧值保留不冒充; JSB/EEB 消费为后续批)
		interfaces.emplace_back(logical_names_[i], "feedback_valid", &valid_[p]);
		interfaces.emplace_back(logical_names_[i], "feedback_stamp", &stamp_[p]);
	}
	return interfaces;
}

std::vector<hardware_interface::CommandInterface> RobotSystem::export_command_interfaces()
{
	// 命令面 = 逻辑关节声明了 command_interface 且有运动权限 (state-only 轮系不导出;
	// motion 裁剪在 write() 门控——接口存在 ≠ 可运动)。
	// D3-B: 逻辑序遍历, 指针定址物理槽位; 缺省模式与旧版逐位一致。
	std::vector<hardware_interface::CommandInterface> interfaces;
	for (std::size_t i = 0; i < logical_names_.size() && i < info_.joints.size(); ++i)
	{
		const std::size_t p = logical_phys_[i];
		if (motion_[p] && !info_.joints[i].command_interfaces.empty())
		{
			interfaces.emplace_back(logical_names_[i], "position", &cmd_pos_[p]);
		}
	}
	return interfaces;
}

hardware_interface::return_type RobotSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
	if (!master_ || !master_->take_state(snap_))
	{
		return hardware_interface::return_type::OK;   // 无新快照, 状态保持
	}
	for (std::size_t i = 0; i < joint_names_.size() && i < snap_.size(); ++i)
	{
		// 反馈新鲜度 (A批 R2): valid=false (从未见过合格反馈/失鲜撤销) 时不采——
		// 历史数值保留供诊断, 不冒充当前观测
		if (!snap_[i].valid)
		{
			valid_[i] = 0.0;   // D2 反馈健康接缝: 失鲜/未发布 → 伴生接口显式 0 (旧值不冒充)
			continue;
		}
		valid_[i] = 1.0;
		stamp_[i] = static_cast<double>(snap_[i].stamp_ns) * 1e-9;   // 源时间 (单调秒; D2 主任务)
		state_pos_[i] = snap_[i].fb.position;
		state_vel_[i] = snap_[i].fb.speed;
		state_eff_[i] = snap_[i].fb.tau;
		anchor_ok_[i] = true;
		// A批 R1: 首份有效快照播种命令锚点 = 实测位——控制器接管前, write() 发的
		// 是"保持当前位"而非默认零目标 (非零初始姿态/腰高不回零; 重 configure 后重播)
		if (!seeded_[i])
		{
			cmd_pos_[i] = state_pos_[i];
			seeded_[i] = true;
		}
	}
	return hardware_interface::return_type::OK;
}

hardware_interface::return_type RobotSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
	if (!master_)
	{
		return hardware_interface::return_type::ERROR;
	}
	for (std::size_t i = 0; i < cmd_tx_.size(); ++i)
	{
		// 门控 (§4 "禁止对所有节点无条件 kRun"): 权限轴转发命令; 禁用轴按类分策——
		// arm 类 = 实测位锚定保持 (禁用≠断电, 首帧反馈前 kStop 防"未知零值当目标"),
		// 其余 (轮/转向, bus4 未确认) = kStop 零占位。总线层再叠模式确认/锁存/新鲜度门。
		if (motion_[i])
		{
			cmd_tx_[i].mode = unistackbot_protocol::NodeMode::kRun;
			cmd_tx_[i].position = cmd_pos_[i];
			cmd_tx_[i].speed = cruise_[i];   // PCL tar_vel 候选 (max_velocity; 语义待实机确认)
		}
		else if (arm_kind_[i] && anchor_ok_[i])
		{
			cmd_tx_[i].mode = unistackbot_protocol::NodeMode::kRun;
			cmd_tx_[i].position = state_pos_[i];   // 锚定实测位
			cmd_tx_[i].speed = 0.0;
		}
		else
		{
			cmd_tx_[i].mode = unistackbot_protocol::NodeMode::kStop;
			cmd_tx_[i].position = 0.0;
			cmd_tx_[i].speed = 0.0;
		}
	}
	master_->publish_cmd(cmd_tx_);
	return hardware_interface::return_type::OK;
}

}  // namespace unistackbot_robot_system

PLUGINLIB_EXPORT_CLASS(unistackbot_robot_system::RobotSystem, hardware_interface::SystemInterface)
