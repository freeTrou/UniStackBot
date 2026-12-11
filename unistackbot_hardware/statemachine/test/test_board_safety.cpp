/*
 * test_board_safety —— UDP 电控板安全状态机测试 (g++ 直编, 零 ROS)
 *
 * 编译运行:
 *   g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic test/test_board_safety.cpp \
 *       ../src/board_safety.cpp -I../include -I../../protocol/include -o /tmp/test_board_safety \
 *       && /tmp/test_board_safety
 *
 * 覆盖 (2026-11-04 V2 批新增——主站门控依赖的意图语义):
 *   - enable 位→kEnabled / 无位→kReady 映射
 *   - 意图确认自清 (unitree/dm 先例): enable 位回显消费 enable_req_, 位清零消费 disable_req_
 *     —— 不自清则 enable_command 永久覆写命令流 (UdpMaster V2 门控前提)
 *   - error≠0 / status=0x7E → kFault 粘性; 干净帧不离 FAULT; 清故障握手离开
 *   - timeout_triggered → kUnknown 信念撤销
 */
#include <cstdint>
#include <cstdio>

#include "unistackbot_protocol/protocol_core.hpp"
#include "unistackbot_statemachine/board_safety.hpp"
#include "unistackbot_statemachine/neutral_state.hpp"
#include "unistackbot_statemachine/node_safety_factory.hpp"

using namespace unistackbot_statemachine;
using unistackbot_protocol::NodeFeedback;
using Neutral = NeutralState;

static int fails = 0;
static void check(bool ok, const char * what)
{
	printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
	if (!ok) { ++fails; }
}

// 反馈构造: state_raw = (enable<<8)|status (decodeBoardResponseV2 打包口径)
static NodeFeedback fb(bool enable, std::uint8_t status, std::uint32_t error = 0)
{
	NodeFeedback f{};
	f.state_raw = (static_cast<std::uint32_t>(enable ? 1 : 0) << 8) | status;
	f.error_raw = error;
	return f;
}

int main()
{
	// 经工厂创建 (key 与协议同一把)
	auto ns = createNodeSafety("udp_board");
	check(ns != nullptr, "工厂 'udp_board' 创建");
	if (!ns)
	{
		printf("\n%d 项 FAIL\n", fails);
		return 1;
	}
	auto * s = dynamic_cast<BoardSafety *>(ns.get());

	printf("[1] 粗态映射\n");
	check(s->state() == Neutral::kUnknown, "初始 kUnknown (kNeverSeen 由无 update 承载)");
	s->update(fb(false, 0x04));
	check(s->state() == Neutral::kReady, "无 enable 位 → kReady");
	s->update(fb(true, 0x04));
	check(s->state() == Neutral::kEnabled, "enable 位 (bit8) → kEnabled");

	printf("[2] 意图确认自清 (主站门控前提)\n");
	// 使能意图在 READY 受理 → enable_command 覆写 → 板回显 enable 位 → 意图消费
	s->update(fb(false, 0x04));   // 回 READY
	s->request_enable();
	check(s->enable_requested(), "使能意图受理 (READY)");
	check(s->enable_command().mode == unistackbot_protocol::NodeMode::kRun, "enable_command = kRun 锚定实测位");
	s->update(fb(true, 0x04));
	check(!s->enable_requested(), "enable 位回显 → 意图自清 (命令流可接管)");
	// 断使能意图 → 位清零 → 消费
	s->request_disable();
	check(s->disable_requested(), "断使能意图受理");
	s->update(fb(false, 0x04));
	check(!s->disable_requested(), "enable 位清零 → 断使能意图自清");

	printf("[3] FAULT 粘性 + 灾难位 0x7E + 清故障握手\n");
	s->update(fb(true, 0x04, 0x02));   // 过压位
	check(s->state() == Neutral::kFault, "error≠0 → kFault");
	s->update(fb(true, 0x04, 0x0));    // 干净帧
	check(s->state() == Neutral::kFault, "FAULT 粘性 (干净帧不离)");
	auto fresh = createNodeSafety("udp_board");
	fresh->update(fb(false, 0x7E));   // 板灾难位
	check(fresh->state() == Neutral::kFault, "status=0x7E 灾难位 → kFault");
	s->request_fault_clear();
	check(s->fault_clear_requested(), "清故障请求受理");
	s->acknowledge_fault_clear();
	s->update(fb(true, 0x04, 0x0));
	s->confirm_fault_cleared();
	check(s->state() == Neutral::kReady || s->state() == Neutral::kEnabled, "握手后 FAULT 解除");

	printf("[4] 超时信念撤销\n");
	auto seeing = createNodeSafety("udp_board");
	seeing->update(fb(false, 0x04));
	NodeFeedback t{};
	t.timeout_triggered = true;
	seeing->update(t);
	check(seeing->state() == Neutral::kUnknown, "timeout_triggered → kUnknown");
	// FAULT 粘性优先于超时: 盲了≠故障消失 (超时撤销归主站快照层, 机器保持 FAULT 待握手)
	auto faulted = createNodeSafety("udp_board");
	faulted->update(fb(false, 0x04, 0x02));
	faulted->update(t);
	check(faulted->state() == Neutral::kFault, "FAULT 态吃超时帧仍粘性 (撤销归快照层)");

	printf("[5] BoardChassisSafety (A批 R4: bus4 无使能位语义)\n");
	{
		auto ch = createNodeSafety("udp_board_chassis");
		check(ch != nullptr, "工厂 'udp_board_chassis' 创建");
		if (ch)
		{
			// 底盘反馈: state_raw = 16 位 status 原样 (无 enable 位打包)
			unistackbot_protocol::NodeFeedback cf{};
			cf.state_raw = 0x04;   // 模式字回显
			ch->update(cf);
			check(ch->state() == Neutral::kReady, "干净帧 → kReady (设备活着无故障)");
			for (int k = 0; k < 5; ++k)
			{
				ch->update(cf);
			}
			check(ch->state() == Neutral::kReady && ch->state() != Neutral::kEnabled,
				"永不 kEnabled (无使能反馈位, 不捏造; 使能语义=总线层模式确认证据)");
			ch->request_enable();
			check(ch->enable_requested(), "使能意图受理 (kReady)");
			ch->update(cf);
			check(!ch->enable_requested(), "干净帧消费意图 (best-available 确认)");
			cf.state_raw = 0x7E;   // 灾难位 (低字节)
			ch->update(cf);
			check(ch->state() == Neutral::kFault, "status=0x7E → kFault");
			cf.state_raw = 0x04;
			ch->update(cf);
			check(ch->state() == Neutral::kFault, "FAULT 粘性 (复位事务住总线层)");
			check(ch->safety_stop_command().mode == unistackbot_protocol::NodeMode::kStop,
				"bus4 停止形态 = kStop 零占位 (无位置保持证据, 板侧行为待现场)");
		}
	}

	printf("\n%d 项 FAIL\n", fails);
	return fails == 0 ? 0 : 1;
}
