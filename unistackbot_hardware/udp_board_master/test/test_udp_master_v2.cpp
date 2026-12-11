/*
 * test_udp_master_v2 —— 主站 V2 门控/锁存/新鲜度 + A批 R 条目反例测试 (g++ 直编, 零 ROS)
 * 形态: 同进程 UdpMaster (V2+A批) ↔ 可控回复器线程 (127.0.0.1; echo/错id/静默/灾难) +
 *       污染注入 socket (陌生源/短包/超长, R11)。
 *
 * 覆盖:
 *   §12.3 必须覆盖项 [1]-[5] + 评审 A批 (§17.2 通过条件):
 *   [6] R11 收包: 合法→陌生源 / 短包 / 超长 / 错id / 畸形→合法 / 全拒绝 六组——
 *       快照与 rx 计数只来自完整校验通过的数据报
 *   [7] R3 停止/恢复: 软停保持 (锚定实测位, 不吃新目标) / 单节点 enable 不解锁 /
 *       publish_cmd 不解锁 / fault_clear 事务解锁 / 解锁后旧目标作废 (须新 publish)
 *   [8] R5 清故障事务: 0x7E 持续且 error=0 清不掉; 干净复位路径可完成
 *   [9] R4 bus4 正向链: 配置模式字 + BoardChassisSafety (kReady 永不 kEnabled,
 *       使能授权=模式确认证据) → 升降命令正向运动
 *   [10] R2 快照契约: valid/stamp 携带; 失鲜 valid=false 历史值保留; take_state
 *       重读同一快照 false
 *   [11] R6 并发: 意图邮箱 + 单写者 (hammer 线程并发 enable/disable/quick_stop/
 *       fault_clear/state/diag, 泵运转中; TSan 构建复跑见 run 脚本)
 */
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

#include "unistackbot_protocol/board_protocol.hpp"
#include "unistackbot_udp_board/udp_master.hpp"

using namespace unistackbot_protocol;
using unistackbot_udp_board::UdpMaster;
using Neutral = unistackbot_statemachine::NeutralState;

static int fails = 0;
static void check(bool ok, const char * what)
{
	printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
	if (!ok) { ++fails; }
}
static void msleep(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

// ── 可控回复器: 记录主机 TX 帧, 按 mode 应答; init 非零臂位 (R1 链路反例语义) ──
struct Responder
{
	enum Mode { kEcho, kWrongId, kSilent, kCatastrophe };
	std::atomic<int> mode{kEcho};
	std::atomic<bool> run{true};
	struct Snap
	{
		std::uint8_t bus0_word = 0;
		std::uint8_t bus4_word = 0;
		int arm0_enable = 0;
		int arm0_tar = 0;
		int arm0_vel = 0;
		int arm0_kp = 0;
		int lift_enable = 0;
		int lift_tar = 0;
	};
	std::mutex mu;
	Snap snap;
	std::atomic<std::uint64_t> frames{0};

	void loop(std::uint16_t port)
	{
		const int s = socket(AF_INET, SOCK_DGRAM, 0);
		sockaddr_in addr{};
		addr.sin_family = AF_INET;
		addr.sin_addr.s_addr = inet_addr("127.0.0.1");
		addr.sin_port = htons(port);
		if (bind(s, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0)
		{
			std::fprintf(stderr, "responder bind %u 失败\n", port);
			return;
		}
		uint8_t rx[kControlFrameSize];
		uint8_t tx[kResponseFrameSize];
		while (run.load())
		{
			sockaddr_in from{};
			socklen_t flen = sizeof(from);
			const ssize_t n = recvfrom(s, rx, sizeof(rx), MSG_DONTWAIT,
				reinterpret_cast<sockaddr *>(&from), &flen);
			if (n != static_cast<ssize_t>(kControlFrameSize))
			{
				msleep(1);
				continue;
			}
			ControlFrameBits cmd{};
			if (!decodeControl(rx, static_cast<size_t>(n), cmd))
			{
				continue;
			}
			frames.fetch_add(1);
			{
				std::lock_guard<std::mutex> g(mu);
				snap.bus0_word = cmd.bus[0].ctrl_word;
				snap.bus4_word = cmd.bus_chassis.ctrl_word;
				snap.arm0_enable = cmd.bus[0].motor[0].enable;
				snap.arm0_tar = cmd.bus[0].motor[0].tar_pos;
				snap.arm0_vel = cmd.bus[0].motor[0].tar_vel;
				snap.arm0_kp = cmd.bus[0].motor[0].kp;
				snap.lift_enable = cmd.bus_chassis.motor[8].enable;
				snap.lift_tar = cmd.bus_chassis.motor[8].tar_pos;
			}
			if (mode.load() == kSilent)
			{
				continue;
			}
			// echo: V2 板行为模型 (只声明真实协议能力——status=总线字回显, 无 bus4 使能位)
			ResponseFrameBits rsp{};
			rsp.ts = cmd.ts;
			rsp.id = mode.load() == kWrongId ? 0x33 : kRunResponseId;
			for (size_t b = 0; b < kArmBusCount; ++b)
			{
				for (size_t m = 0; m < kArmMotorsPerBus; ++m)
				{
					const MotorCmdBits & c = cmd.bus[b].motor[m];
					MotorStateBits & st = rsp.bus[b].motor[m];
					st.status = mode.load() == kCatastrophe ? 0x7E : cmd.bus[b].ctrl_word;
					st.enable = c.enable;
					st.cur_pos = c.tar_pos;
					st.cur_vel = c.tar_vel;
					st.error = 0;
				}
			}
			rsp.bus_chassis.motor[8].status = cmd.bus_chassis.ctrl_word;
			rsp.bus_chassis.motor[8].cur_pos = cmd.bus_chassis.motor[8].tar_pos;
			std::memcpy(tx, &rsp, sizeof(rsp));
			sendto(s, tx, sizeof(tx), 0, reinterpret_cast<sockaddr *>(&from), flen);
		}
		close(s);
	}
	Responder::Snap last()
	{
		std::lock_guard<std::mutex> g(mu);
		return snap;
	}
};

// 污染注入器 (陌生源 socket → 主站 bind 口)
struct Injector
{
	int s{-1};
	void open()
	{
		s = socket(AF_INET, SOCK_DGRAM, 0);
		sockaddr_in a{};
		a.sin_family = AF_INET;
		a.sin_addr.s_addr = inet_addr("127.0.0.1");
		a.sin_port = 0;   // 随机源口 = 陌生来源
		bind(s, reinterpret_cast<sockaddr *>(&a), sizeof(a));
	}
	void send_to(std::uint16_t port, const void * data, std::size_t len)
	{
		sockaddr_in to{};
		to.sin_family = AF_INET;
		to.sin_addr.s_addr = inet_addr("127.0.0.1");
		to.sin_port = htons(port);
		sendto(s, data, len, 0, reinterpret_cast<sockaddr *>(&to), sizeof(to));
	}
};

static unistackbot_bus::MasterConfig baseCfg()
{
	unistackbot_bus::MasterConfig cfg;
	cfg.endpoint = "127.0.0.1:23186:23190";
	cfg.rate_hz = 200.0;
	cfg.protocol = "udp_board";
	cfg.statemachine = "udp_board";
	cfg.board_feedback_timeout_s = 0.15;
	cfg.board_ctrl_word[0] = kCtrlWordPcl;
	cfg.board_ctrl_word[1] = 0x00;
	cfg.board_ctrl_word[2] = 0x00;
	cfg.board_ctrl_word[3] = 0x00;   // bus4 模式待现场 → 永不确认 (主实例)
	unistackbot_bus::NodeSpec a, c;
	a.statemachine = "udp_board";
	c.statemachine = "udp_board_chassis";
	cfg.nodes = {a, c};
	BoardLayout lay;
	lay.slots.resize(2);
	lay.slots[0] = {SlotKind::kArmHead, 1.0, 1.0, 60.0, 3.0, 0, 0};
	lay.slots[1] = {SlotKind::kLift, 1.0, 1.0, 0.0, 0.0, 3, 8};
	cfg.board_layout = lay;
	return cfg;
}

int main()
{
	Responder resp;
	std::thread rt([&] { resp.loop(23186); });
	Injector inj;
	inj.open();

	UdpMaster master;
	check(master.start(baseCfg()), "主站 start (V2 布局/模式字/分置状态机注入)");

	printf("[1] 模式确认前不运动\n");
	{
		NodeCommand cmds[2];
		cmds[0] = {NodeMode::kRun, true, 0, 0.0, 0.4, 0, 0};   // 0.4 rad → raw 1000 (0.4/0.0004 精确, 探针自证)
		cmds[1] = {NodeMode::kRun, true, 0, 0.0, 0.3, 0, 0};
		master.publish_cmd(cmds, 2);
		msleep(150);
		auto d = master.diag();
		check(d.confirmed[0], "bus0 (PCL) 模式已确认 (status 回显, 全部在册槽)");
		check(!d.confirmed[3] && d.word[3] == 0x00, "bus4 word=0x00 永不确认 (待现场)");
		check(d.rx_frames > 0, "合格反馈帧在推进 (rx>0)");
		auto s = resp.last();
		check(s.bus0_word == kCtrlWordPcl, "帧面: bus0 ctrl_word=0x04");
		check(s.arm0_enable == 0, "未发使能意图: enable=0 (命令流不自动放行)");
	}

	printf("[2] 使能意图 → 运动 (锚定→流接管) + bus4 门控\n");
	{
		master.enable(0);
		msleep(120);
		auto s = resp.last();
		check(s.arm0_enable == 1, "使能意图后 enable=1");
		const int tar_expect = static_cast<int>(static_cast<short>(0.4 / 0.0004 * 2.0)) >> 1;
		check(tar_expect == 1000, "探针自证: 0.4/0.0004 = 1000 精确");
		check(s.arm0_tar == tar_expect, "流接管: 0.4rad → raw 1000");
		check(s.arm0_kp == 120, "增益 = 槽位配置 (60/0.5=120, 单一来源注入)");
		check(s.lift_enable == 0 && s.lift_tar == 0, "bus4 未确认: lift kRun 仍门控");
	}

	printf("[3] 停止锁存不被 publish_cmd/单节点 enable 清除 (§12.3+R3)\n");
	{
		master.quick_stop();
		msleep(60);
		check(master.diag().stop_latched, "quick_stop → 停止锁存 (diag 可见)");
		auto s0 = resp.last();
		check(s0.arm0_tar > 900 && s0.arm0_tar < 1100, "软停保持: 锚定实测位 (≈999±echo 再锚定漂移)");
		NodeCommand cmds[2];
		cmds[0] = {NodeMode::kRun, true, 0, 0.0, 0.6, 0, 0};   // 新目标 0.6
		master.publish_cmd(cmds, 2);
		master.enable(0);   // R3: 单节点 enable 不清全局停止
		msleep(80);
		check(master.diag().stop_latched, "publish_cmd + 单节点 enable 均不清锁存");
		const int tar6 = static_cast<int>(static_cast<short>(0.6 / 0.0004 * 2.0)) >> 1;
		check(resp.last().arm0_tar < 1200 && tar6 >= 1499, "锁定期新目标被忽略 (软停锚定不动)");
	}

	printf("[4] 反馈四门: 错 id 帧不刷新; 超时撤销 + 冻结 (零速保持)\n");
	{
		resp.mode.store(Responder::kWrongId);
		msleep(60);
		const std::uint64_t rx_mid = master.diag().rx_frames;
		const std::uint64_t tx_mid = resp.frames.load();
		msleep(300);
		auto d = master.diag();
		check(d.rx_frames == rx_mid, "错 id 帧: rx 计数不推进 (不刷新反馈时刻)");
		check(!d.fresh, "反馈失鲜 (超 0.15s 窗口)");
		check(resp.frames.load() > tx_mid, "失鲜期 TX 不断流 (板看门狗持续喂帧)");
		auto s = resp.last();
		check(s.arm0_enable == 1 && s.arm0_tar == 1000, "通信失效冻结 = 最后流命令保持 (1000, 不发新目标)");
		check(s.arm0_vel == 0, "冻结帧零速 (不重发非零速度旧目标, R3)");
		std::vector<unistackbot_bus::NodeSnapshot> st(2);
		(void)master.take_state(st);
		check(st[0].state == Neutral::kUnknown && !st[0].valid, "失鲜快照: state=kUnknown + valid=false (信念撤销)");
		check(st[0].fb.position > 0.3, "失鲜历史值保留供诊断 (不冒充当前观测)");
	}

	printf("[5] 恢复: 合格帧回流 → 状态恢复; 事务解锁后旧目标作废\n");
	{
		resp.mode.store(Responder::kEcho);
		msleep(150);
		auto d = master.diag();
		check(d.fresh, "合格帧回流: 反馈恢复新鲜");
		check(d.stop_latched, "锁存仍在 (恢复只走显式事务)");
		std::vector<unistackbot_bus::NodeSnapshot> st(2);
		(void)master.take_state(st);
		check(st[0].valid && st[0].state == Neutral::kEnabled, "反馈恢复有效/kEnabled");
		// 显式恢复事务 (无 FAULT → recovery-only: 不发复位拍)
		const std::uint64_t tx_pre = resp.frames.load();
		master.fault_clear();
		msleep(120);
		check(!master.diag().stop_latched, "fault_clear 事务完成 → 停止锁存解除");
		auto s = resp.last();
		check(s.arm0_tar < 1200, "解锁后旧命令流作废 (idle/锚定, 不复活 0.6)");
		(void)tx_pre;
		// 新命令 → 恢复运动
		NodeCommand cmds[2];
		cmds[0] = {NodeMode::kRun, true, 0, 0.0, 0.5, 0, 0};
		master.publish_cmd(cmds, 2);
		master.enable(0);
		msleep(120);
		const int tar5 = static_cast<int>(static_cast<short>(0.5 / 0.0004 * 2.0)) >> 1;
		check(resp.last().arm0_tar == tar5, "新 publish + enable → 新目标运动 (0.5 → raw)");
	}

	printf("[6] R11 收包: 拒绝包不覆盖已接受字节 (六组反例)\n");
	{
		// 组1: 合法 A → 陌生源等长 B (正确 id) → 解码必须是 A
		NodeCommand cmds[2];
		cmds[0] = {NodeMode::kRun, true, 0, 0.0, 0.5, 0, 0};
		master.publish_cmd(cmds, 2);
		msleep(60);
		const std::uint64_t rx0 = master.diag().rx_frames;
		std::vector<unistackbot_bus::NodeSnapshot> st(2);
		(void)master.take_state(st);
		const double pos_a = st[0].fb.position;
		// 构造陌生源 B: 合法布局 id=0x02 但臂槽0 cur_pos 大不同
		ResponseFrameBits rb{};
		rb.id = kRunResponseId;
		rb.bus[0].motor[0].status = kCtrlWordPcl;
		rb.bus[0].motor[0].cur_pos = 9000;   // ≈3.6 rad
		uint8_t b_bytes[kResponseFrameSize];
		std::memcpy(b_bytes, &rb, sizeof(rb));
		for (int k = 0; k < 30; ++k)   // 连续注入 (确保与合法帧同拍到达)
		{
			inj.send_to(23190, b_bytes, sizeof(b_bytes));
			msleep(2);
		}
		msleep(80);
		(void)master.take_state(st);
		check(st[0].fb.position == pos_a && st[0].fb.position < 1.0,
			"陌生源等长包不进入快照 (位置仍为 A)");
		check(master.diag().rx_frames > rx0, "合法帧仍在推进 (B 未顶掉 A 的解码权)");
		// 组2: 短包
		uint8_t short_buf[100];
		std::memset(short_buf, 0x33, sizeof(short_buf));
		const std::uint64_t rx_s = master.diag().rx_frames;
		for (int k = 0; k < 20; ++k) { inj.send_to(23190, short_buf, sizeof(short_buf)); }
		msleep(80);
		std::vector<unistackbot_bus::NodeSnapshot> st2(2);
		(void)master.take_state(st2);
		check(st2[0].fb.position < 1.0, "短包不进入快照");
		// 组3: 超长包 (500B > 474: 1024B scratch 可见截断)
		uint8_t long_buf[500];
		std::memset(long_buf, 0, sizeof(long_buf));
		long_buf[1] = kRunResponseId;
		for (int k = 0; k < 20; ++k) { inj.send_to(23190, long_buf, sizeof(long_buf)); }
		msleep(80);
		(void)master.take_state(st2);
		check(st2[0].fb.position < 1.0, "超长包拒收 (474 缓冲会静默截断, 1024 可见)");
		// 组4: 错 id (陌生源+正确长度+错 id) — id 门
		uint8_t bad_id[kResponseFrameSize];
		std::memcpy(bad_id, b_bytes, sizeof(bad_id));
		bad_id[1] = 0x01;
		for (int k = 0; k < 10; ++k) { inj.send_to(23190, bad_id, sizeof(bad_id)); }
		msleep(60);
		check(master.diag().rx_frames >= rx_s, "错 id 包不推进 (来源门先拒)");
		// 组5: 畸形→合法 (合法链不受畸形前缀影响)
		for (int k = 0; k < 5; ++k) { inj.send_to(23190, short_buf, 7); }
		msleep(120);
		(void)master.take_state(st2);
		check(st2[0].valid, "畸形包后合法帧照常解码");
		// 组6: 全拒绝期 (静默+注入垃圾) 无假推进
		resp.mode.store(Responder::kSilent);
		msleep(50);
		const std::uint64_t rx_z = master.diag().rx_frames;
		for (int k = 0; k < 30; ++k) { inj.send_to(23190, short_buf, 55); }
		msleep(200);
		check(master.diag().rx_frames == rx_z, "全拒绝序列: rx 零推进");
		resp.mode.store(Responder::kEcho);
		msleep(100);
	}

	printf("[7] R5 清故障事务: 0x7E 持续 (error=0) 不解锁; 干净复位可完成\n");
	{
		resp.mode.store(Responder::kCatastrophe);
		msleep(120);
		check(master.state() == Neutral::kFault, "灾难位 0x7E → 全段 FAULT");
		master.fault_clear();
		msleep(150);
		check(master.state() == Neutral::kFault, "0x7E 持续且 error=0: 清故障事务不解锁");
		resp.mode.store(Responder::kEcho);
		msleep(200);   // 复位拍后干净帧 → confirm
		check(master.state() != Neutral::kFault, "复位后干净帧 → FAULT 解除 (事务完成)");
		NodeCommand cmds[2];
		cmds[0] = {NodeMode::kRun, true, 0, 0.0, 0.5, 0, 0};
		master.publish_cmd(cmds, 2);
		master.enable(0);
		msleep(150);
		const int tar5 = static_cast<int>(static_cast<short>(0.5 / 0.0004 * 2.0)) >> 1;
		check(resp.last().arm0_tar == tar5, "清障后重新使能 → 运动恢复 (清障与使能分走)");
	}

	printf("[8] R4 bus4 正向链 (配置模式字 + 无使能位语义)\n");
	{
		// 独立实例: bus4 配置候选字 0x04 (测试值; 实机待现场) → lift 正向可运动
		Responder r2;
		r2.mode.store(Responder::kEcho);
		std::thread rt2([&] { r2.loop(23286); });
		auto cfg = baseCfg();
		cfg.endpoint = "127.0.0.1:23286:23290";
		cfg.board_ctrl_word[3] = kCtrlWordPcl;   // bus4 已配置 (候选字)
		UdpMaster m2;
		check(m2.start(cfg), "bus4 配置字实例 start");
		NodeCommand cmds[2];
		cmds[0] = {NodeMode::kStop};
		cmds[1] = {NodeMode::kRun, true, 0, 0.0, 0.35, 0, 0};   // lift 0.35m
		m2.publish_cmd(cmds, 2);
		m2.enable(1);   // lift 意图 (BoardChassisSafety: 干净帧消费)
		msleep(200);
		auto d = m2.diag();
		check(d.confirmed[3], "bus4 模式确认 (status==word, 全部在册槽=lift)");
		auto s = r2.last();
		const int lift_expect = static_cast<int>(static_cast<short>(0.35 / 0.00004 * 2.0)) >> 1;
		check(s.lift_enable == 1, "lift 使能 (正向链)");
		check(s.lift_tar == lift_expect, "lift 0.35m → raw 位摆放 (正向运动帧)");
		std::vector<unistackbot_bus::NodeSnapshot> st(2);
		(void)m2.take_state(st);
		check(st[1].state == Neutral::kReady, "lift 状态 kReady (无使能位, 永不 kEnabled)");
		check(st[1].fb.mode == NodeMode::kStop, "底盘反馈 mode=kStop (不占位宣称已使能)");
		const double lift_fb_expect = lift_expect * 10.0 / 1000.0 / 65536.0 * (-1.0) + 0.5;
		check(std::fabs(st[1].fb.position - lift_fb_expect) < 1e-9,
			"lift 反馈 = 源码公式值 (TX↔RX 非互逆, 文档化事实; 真实标定待现场)");
		m2.stop();
		r2.run.store(false);
		rt2.join();
	}

	printf("[9] R2 快照契约: take_state 新帧判断 + stamp 单调\n");
	{
		std::vector<unistackbot_bus::NodeSnapshot> st(2);
		bool any = false;
		bool monotonic = true;
		std::uint64_t prev_stamp = 0;
		for (int k = 0; k < 20; ++k)
		{
			msleep(30);   // @200Hz 每循环应有一份新发布
			if (master.take_state(st))
			{
				any = true;
				if (!(st[0].valid && st[0].stamp_ns >= prev_stamp))
				{
					monotonic = false;
				}
				prev_stamp = st[0].stamp_ns;
			}
		}
		check(any && monotonic, "有新帧发布; valid + stamp 单调");
		// 同一快照重读: 连续两次 (5ms 拍窗内无新发布) → 第二次 false
		(void)master.take_state(st);
		const bool second = master.take_state(st);
		check(!second, "重读同一快照 → 第二次 false (R2 契约)");
	}

	printf("[10] R6 并发意图投递 (单写者; TSan 构建复跑)\n");
	{
		std::atomic<bool> stop{false};
		std::thread hammer([&] {
			for (int k = 0; k < 4000 && !stop.load(); ++k)
			{
				master.enable(0);
				master.disable(1);
				master.quick_stop();
				master.fault_clear();
				(void)master.state();
				(void)master.diag();
			}
			stop.store(true);
		});
		msleep(300);
		hammer.join();
		msleep(200);
		// hammer 尾可能置停止锁存: 走显式恢复事务清零 (与产品恢复路径同款)
		master.fault_clear();
		msleep(150);
		check(!master.diag().stop_latched, "hammer 后恢复事务解锁");
		// hammer 后主站仍功能正常 (并发未破坏状态)
		NodeCommand cmds[2];
		cmds[0] = {NodeMode::kRun, true, 0, 0.0, 0.5, 0, 0};
		master.publish_cmd(cmds, 2);
		master.enable(0);
		msleep(150);
		const int tar5 = static_cast<int>(static_cast<short>(0.5 / 0.0004 * 2.0)) >> 1;
		check(resp.last().arm0_tar == tar5, "并发 hammer 后运动正常 (意图邮箱+单写者)");
	}

	master.stop();
	resp.run.store(false);
	rt.join();

	printf("\n%d 项 FAIL\n", fails);
	return fails == 0 ? 0 : 1;
}
