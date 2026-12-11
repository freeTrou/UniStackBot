/*
 * test_board_protocol_v2 —— 槽位换算族黄金测试 (g++ 直编, 零 ROS)
 *
 * 证据分级 (执行单 §11.7 纪律):
 *   [源码]   mos_hal2.0@67a0a0c socket_node.cpp 提交源码逐行 (TX :396-410 / RX :484-505 /
 *            PCL :292-293,451-457) —— 底盘/升降 RX 的唯一可信依据
 *   [golden] example_run_frames.md 帧实录 —— **仅臂侧/帧布局有效**; 其底盘解码表
 *            (9_joint 5800×0.00004=0.232) 与该文档提交时点的源码 (×10/1000/65536×(−1)+0.5)
 *            不符。冲突足以判该表不能直接作公式真值; **成因未确定** (文档算错或引用了
 *            其他版本, 不能唯一断言"未提交构建产物"), 冲突值与引用 SHA (git 8280bef 时
 *            源码已是 ×65536 族) 在案 (2026-11-04 评审 §12.2 修正)。
 *   [实录锚] tar_vel raw 540 @ 斜坡中段 (example_run_frames.md:61) = 底盘 TX /0.003 的外锚
 *   [待现场] 底盘/升降 RX 公式、bus4 模式字 —— 零真板证据 (capture.txt 底盘段全零)
 *
 * 数值口径 (评审 §12.2, C++17/g++ -O2 独立探针复核):
 *   0.5/0.0004 = 1250 (位摆放后 raw=1250); 0.3/0.00004 = 7499.999…9 → raw 7499;
 *   4.6/0.05 = 91.999…86 → 91。期望值一律同型浮点算式推导, 十进制心算不可靠。
 */
#include "unistackbot_protocol/board_protocol.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>

using namespace unistackbot_protocol;

static int fails = 0;
static void check(bool ok, const char * what)
{
	printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
	if (!ok) { ++fails; }
}
static bool near1(double a, double b, double tol = 1e-9)
{
	return std::fabs(a - b) <= tol;
}

// 复用布局: bus0/1 双臂 7 关节, bus3 槽8=lift, 其余 kUnused (34 槽全量, 不压缩)
static BoardLayout demoLayout()
{
	BoardLayout lay;
	lay.slots.resize(24 + 10, SlotConv{});
	for (int i = 0; i < 7; ++i) { lay.slots[i] = {SlotKind::kArmHead, (i == 1 || i == 3) ? -1.0 : 1.0, 1.0, 60.0, 3.0, 0, static_cast<uint8_t>(i)}; }
	for (int i = 0; i < 7; ++i) { lay.slots[7 + i] = {SlotKind::kArmHead, (i == 2 || i == 5) ? -1.0 : 1.0, 1.0, 60.0, 3.0, 1, static_cast<uint8_t>(i)}; }
	lay.slots[14] = {SlotKind::kLift, 1.0, 1.0, 0.0, 0.0, 3, 8};
	return lay;
}

int main()
{
	printf("[1] TX 公式族 (源码 :396-410)\n");
	{
		SlotConv arm{SlotKind::kArmHead, 1.0, 1.0, 0, 0, 0, 0};
		std::int16_t rp = 0, rv = 0;
		check(slotEncodeCommand(arm, 0.0, 0.0, rp, rv) && rp == 0 && rv == 0, "零位 → raw 0");
		check(slotEncodeCommand(arm, 1.0, 0.0, rp, rv) && rp == 2500, "kArmHead pos 1.0 rad → raw 2500 (1/0.0004)");
		check(slotEncodeCommand(arm, 0.5, 0.0, rp, rv) && rp == 1250, "kArmHead pos 0.5 → raw 1250 (0.5/0.0004=1250, IEEE 精确)");
		check(slotEncodeCommand(arm, 0.0, 1.0, rp, rv) && rv == 1000, "kArmHead vel 1.0 → raw 1000 (1/0.001)");
		SlotConv armm{SlotKind::kArmHead, -1.0, 1.0, 0, 0, 0, 0};
		check(slotEncodeCommand(armm, 1.0, 1.0, rp, rv) && rp == -2500 && rv == -1000, "direction=-1 全反号");
		SlotConv wheel{SlotKind::kWheelDrive, 1.0, 1.0, 0, 0, 3, 0};
		check(slotEncodeCommand(wheel, 1.62, 0.0, rp, rv) && rp == 8100, "kWheelDrive pos 1.62 → raw 8100 (/0.0002)");
		// [实录锚] 斜坡中段 tar_vel raw 540
		check(slotEncodeCommand(wheel, 0.0, 1.62, rp, rv) && rv == 540, "kWheelDrive vel 1.62 → raw 540 (golden:61 外锚, /0.003)");
		SlotConv lift{SlotKind::kLift, 1.0, 1.0, 0, 0, 3, 8};
		// 截断语义: 0.3/0.00004 = 7499.999… (IEEE), ×2 截断 >>1 = 7499 —— 十进制心算 7500 是错的;
		// 期望值一律用同型浮点算式推导 (HAL 同样吃这个截断)
		const int lift_expect = static_cast<int>(static_cast<short>(0.3 / 0.00004 * 2.0)) >> 1;
		check(lift_expect == 7499, "探针自证: 0.3/0.00004 → 7499 非 7500");
		check(slotEncodeCommand(lift, 0.3, 0.0, rp, rv) && rp == lift_expect, "kLift pos 0.3m → IEEE 截断 raw 7499 (/0.00004)");
		check(slotEncodeCommand(lift, 0.0, 0.01, rp, rv) && rv == 100, "kLift vel 0.01m/s → raw 100 (/0.0001)");
		// 越界/非有限拒收 (§11.2 位宽校验)
		check(!slotEncodeCommand(arm, 7.0, 0.0, rp, rv), "kArmHead pos 7.0 rad 越位宽 (16383×0.0004≈6.55) 拒收");
		check(!slotEncodeCommand(lift, 0.7, 0.0, rp, rv), "kLift 0.7m 越行程位宽拒收");
		check(!slotEncodeCommand(arm, NAN, 0.0, rp, rv), "NaN 拒收");
	}

	printf("[2] RX 公式族 (源码 :484-505; 底盘零真板证据→按提交源码, 待现场)\n");
	{
		double p = 0, v = 0, t = 0;
		SlotConv arm{SlotKind::kArmHead, 1.0, 1.0, 0, 0, 0, 0};
		check(slotDecodeFeedback(arm, 2500, 1000, 5, p, v, t) && near1(p, 1.0) && near1(v, 1.0) && near1(t, 1.0), "kArmHead raw 2500/1000/5 → 1.0/1.0/1.0Nm (tor ×0.2)");
		// lift: 固定公式 ×10/1000/65536×(−1)+0.5, **无 direction** (§11.2 TX/RX 非逆); 力矩吃 direction
		SlotConv lift{SlotKind::kLift, 1.0, 1.0, 0, 0, 3, 8};
		check(slotDecodeFeedback(lift, 0, 0, 0, p, v, t) && near1(p, 0.5, 1e-6), "kLift raw 0 → 0.5m (零偏)");
		const double expect = 5800.0 * 10.0 / 1000.0 / 65536.0 * (-1.0) + 0.5;
		check(slotDecodeFeedback(lift, 5800, 0, 0, p, v, t) && near1(p, expect, 1e-6), "kLift raw 5800 → 源码公式值 (≠golden 表 0.232, 冲突判记)");
		SlotConv liftd{SlotKind::kLift, -1.0, 1.0, 0, 0, 3, 8};
		double p2 = 0;
		check(slotDecodeFeedback(liftd, 5800, 0, 7, p2, v, t) && near1(p2, expect, 1e-6) && near1(t, -7.0), "kLift RX pos 不吃 direction / tau 吃 (源码字面)");
		// TX/RX 非逆的显式证明: TX 0.3m→raw 7499; RX(7499)=0.5−0.000114≠0.3
		check(slotDecodeFeedback(lift, 7499, 0, 0, p, v, t) && !near1(p, 0.3, 1e-3), "kLift TX↔RX 非互逆 (0.3m 发, 0.4999m 读 —— 分置公式的文档化事实)");
		// 轮驱动: 2π/(65536×10), 槽0/3 rx_extra_sign=−1
		SlotConv w3{SlotKind::kWheelDrive, 1.0, -1.0, 0, 0, 3, 3};
		const double expect3 = 10000.0 * 6.283185307179586 / (65536.0 * 10.0) * (-1.0);
		check(slotDecodeFeedback(w3, 10000, 0, 9, p, v, t) && near1(p, expect3, 1e-12) && near1(t, -9.0), "kWheelDrive 槽3 RX pos/tor 反号 (rx_extra_sign)");
		// 转向: /65536×9
		SlotConv st{SlotKind::kSteer, 1.0, 1.0, 0, 0, 3, 4};
		const double expect9 = 10000.0 * 6.283185307179586 / (65536.0 * 9.0);
		check(slotDecodeFeedback(st, 10000, 0, 0, p, v, t) && near1(p, expect9, 1e-12), "kSteer RX 减速比 9");
	}

	printf("[3] 布局校验 (评审 §12.1-3: 装配期防重复槽/通道错配/非法方向)\n");
	{
		std::string why;
		check(validateBoardLayout(demoLayout(), &why), "双臂+lift 布局受理");
		BoardLayout bad = demoLayout();
		bad.slots[14].bus = 5;
		check(!validateBoardLayout(bad, &why), "非法 bus=5 拒");
		bad = demoLayout();
		bad.slots[3].motor = 8;
		check(!validateBoardLayout(bad, &why), "臂总线 motor=8 越界拒 (每总线 8 电机)");
		bad = demoLayout();
		bad.slots[14].motor = 10;
		check(!validateBoardLayout(bad, &why), "bus4 motor=10 越界拒 (10 槽)");
		bad = demoLayout();
		bad.slots[5] = {SlotKind::kArmHead, 1.0, 1.0, 0, 0, 0, 3};   // 与槽3同 (bus0,motor3)
		check(!validateBoardLayout(bad, &why), "重复物理槽拒 (两逻辑节点同 bus/motor)");
		bad = demoLayout();
		bad.slots[14] = {SlotKind::kLift, 1.0, 1.0, 0, 0, 3, 3};
		check(!validateBoardLayout(bad, &why), "kind 与通道不匹配拒 (lift 在槽3)");
		bad = demoLayout();
		bad.slots[2] = {SlotKind::kWheelDrive, 1.0, 1.0, 0, 0, 0, 2};
		check(!validateBoardLayout(bad, &why), "kind 与通道不匹配拒 (轮槽在臂总线)");
		bad = demoLayout();
		bad.slots[0].direction = 0.5;
		check(!validateBoardLayout(bad, &why), "direction=0.5 拒 (词表 ±1)");
		bad = demoLayout();
		bad.slots[0].rx_extra_sign = 0.0;
		check(!validateBoardLayout(bad, &why), "rx_extra_sign=0 拒 (词表 ±1)");
		bad = demoLayout();
		bad.slots[0].direction = NAN;
		check(!validateBoardLayout(bad, &why), "direction NaN 拒");
		bad = demoLayout();
		bad.slots[0].pcl_kp = -1.0;
		check(!validateBoardLayout(bad, &why), "pcl_kp 负值拒");
	}

	printf("[4] 运行帧 V2: 按通道模式 + 查询字防线 + 禁用门控帧面\n");
	{
		const BoardLayout lay = demoLayout();
		NodeCommand cmds[24 + 10];
		for (int i = 0; i < 14; ++i) { cmds[i] = {NodeMode::kRun, true, 0, 0.0, 0.5, 80.0, 4.6}; }
		cmds[14] = {NodeMode::kRun, true, 0, 0.01, 0.5, 0, 0};   // lift: {mode,wd,tau,speed,position} = vel 0.01, pos 0.5m
		uint8_t frame[kControlFrameSize];
		// §12.1-5: bus4=0x00 (查询形态, 模式待现场) 不得携升降运动使能 —— 帧面拒绝
		const uint8_t cw_query[4] = {kCtrlWordPcl, kCtrlWordPcl, kCtrlWordPcl, 0x00};
		check(!encodeBoardControlV2(cmds, 24 + 10, lay, cw_query, frame, sizeof(frame)), "bus4=0x00 + lift kRun 拒收 (查询字不放运动使能)");
		NodeCommand lift_off[24 + 10];
		for (int i = 0; i < 14; ++i) { lift_off[i] = cmds[i]; }
		lift_off[14].mode = NodeMode::kStop;
		check(encodeBoardControlV2(lift_off, 24 + 10, lay, cw_query, frame, sizeof(frame)), "bus4=0x00 + lift kStop 受理 (禁用槽零载荷)");
		ControlFrameBits fq;
		std::memcpy(&fq, frame, sizeof(fq));
		check(fq.bus_chassis.ctrl_word == 0x00 && fq.bus_chassis.motor[8].enable == 0 && fq.bus_chassis.motor[8].tar_pos == 0, "查询字帧: lift enable=0 零载荷");
		// 模式已配置 (候选字): lift 可编码 (运动放行归主站模式确认门控)
		const uint8_t cw[4] = {kCtrlWordPcl, kCtrlWordPcl, kCtrlWordPcl, kCtrlWordAdrc};
		check(encodeBoardControlV2(cmds, 24 + 10, lay, cw, frame, sizeof(frame)), "编码受理 (bus4 候选字)");
		ControlFrameBits f;
		std::memcpy(&f, frame, sizeof(f));
		check(f.bus[0].ctrl_word == kCtrlWordPcl && f.bus_chassis.ctrl_word == kCtrlWordAdrc, "每总线独立 ctrl_word");
		const int arm_expect = static_cast<int>(static_cast<short>(0.5 / 0.0004 * 2.0)) >> 1;
		const int lift_expect2 = static_cast<int>(static_cast<short>(0.5 / 0.00004 * 2.0)) >> 1;
		const int kd_expect = static_cast<int>(4.6 / 0.05);
		check(f.bus[0].motor[0].enable == 1 && f.bus[0].motor[0].tar_pos == arm_expect, "左臂槽0: 0.5rad→raw 1250, enable");
		check(f.bus[0].motor[0].kp == 160 && f.bus[0].motor[0].kd_ki == kd_expect, "PCL 增益定标 kp 80/0.5=160 精确, kd IEEE 截断 91 (源码 :451-457 同型)");
		check(f.bus[0].motor[0].tar_tor == 0, "PCL tar_tor: tau=0 → 0 (12 位位摆放通路在案)");
		check(f.bus_chassis.motor[8].enable == 1 && f.bus_chassis.motor[8].tar_pos == lift_expect2, "lift 槽8: 0.5m→IEEE 截断 raw");
		check(f.bus[0].motor[7].enable == 0 && f.bus[0].motor[7].tar_pos == 0, "禁用槽(夹爪/头/轮): enable=0+零载荷");
		check(f.bus_chassis.motor[0].enable == 0 && f.bus_chassis.motor[9].enable == 0, "bus4 轮端全禁用, 槽9 备用零占位");
		// tar_tor 位摆放 (源码 :453: /0.2 ×16 >>4)
		NodeCommand tor_cmd[24 + 10];
		for (int i = 0; i < 14; ++i) { tor_cmd[i] = {NodeMode::kRun, true, 3.0, 0.0, 0.0, 80.0, 4.6}; }
		check(encodeBoardControlV2(tor_cmd, 24 + 10, lay, cw, frame, sizeof(frame)), "tar_tor 编码受理");
		std::memcpy(&f, frame, sizeof(f));
		const int tor_expect = static_cast<int>(static_cast<short>(3.0 / 0.2 * 16.0)) >> 4;
		check(f.bus[0].motor[0].tar_tor == tor_expect, "PCL tar_tor 3.0Nm → /0.2 位摆放 12 位 (HAL 同型)");
		tor_cmd[0].tau = 500.0;   // 500/0.2=2500 > 2047 位宽
		check(!encodeBoardControlV2(tor_cmd, 24 + 10, lay, cw, frame, sizeof(frame)), "tar_tor 越位宽拒收 (HAL int16 越界是 UB, 预校验拒)");
		// 未知控制字
		const uint8_t cw_bad[4] = {kCtrlWordPcl, 0x33, kCtrlWordPcl, 0x00};
		check(!encodeBoardControlV2(cmds, 24 + 10, lay, cw_bad, frame, sizeof(frame)), "未知 ctrl_word 0x33 拒收");
	}

	printf("[5] 运行反馈 V2: 空槽不镜像 + 事务性 + id 参数化\n");
	{
		const BoardLayout lay = demoLayout();
		uint8_t rx[kResponseFrameSize];
		ResponseFrameBits rf{};
		rf.id = kRunResponseId;
		rf.bus[0].motor[0].status = kCtrlWordPcl;
		rf.bus[0].motor[0].temp = 80;
		rf.bus[0].motor[0].cur_tor = 25;
		rf.bus[0].motor[0].cur_vel = 1000;
		rf.bus[0].motor[0].cur_pos = 1250;
		rf.bus[0].motor[0].enable = 1;
		rf.bus[0].motor[0].error = 0;
		rf.bus_chassis.motor[8].cur_pos = 0;   // lift 槽: 0 → 0.5m
		NodeFeedback fbs[24 + 10];
		std::memcpy(rx, &rf, sizeof(rf));
		check(decodeBoardResponseV2(rx, sizeof(rx), lay, kRunResponseId, fbs, 24 + 10), "运行反馈 id=0x02 受理 (capture 实录值)");
		check(fbs[0].state_raw == 0x104 && near1(fbs[0].position, 0.5) && near1(fbs[0].tau, 5.0), "槽0: enable 位+status 打包, pos/tor 换算");
		check(near1(fbs[14].position, 0.5, 1e-6), "lift 槽: raw 0 → 0.5m 零偏");
		// §12.1-2: kUnused 空槽 (默认 bus=0/motor=0) 不得镜像槽0 的 status/error/enable/pos
		const NodeFeedback & unused = fbs[15];
		check(unused.state_raw == 0 && unused.error_raw == 0 && unused.mode == NodeMode::kStop &&
			unused.position == 0.0 && unused.speed == 0.0 && unused.tau == 0.0, "RX kUnused 空槽 = 确定未配置态 (不镜像 slot0)");
		// 事务性 (§12.1-4): 失败 (错 id) 不改调用方输出
		NodeFeedback keep[24 + 10];
		for (int i = 0; i < 24 + 10; ++i) { keep[i].node_id = 0xEE; keep[i].position = -12345.0; }
		rf.id = 0x33;
		std::memcpy(rx, &rf, sizeof(rf));
		check(!decodeBoardResponseV2(rx, sizeof(rx), lay, kRunResponseId, keep, 24 + 10), "未知 id 拒收");
		check(!decodeBoardResponseV2(rx, sizeof(rx), lay, kResponseFrameId, keep, 24 + 10), "期望 id=0x01 时拒 (帧种类各自声明)");
		check(keep[0].node_id == 0xEE && keep[0].position == -12345.0, "失败不改调用方输出 (无部分快照)");
		// 非法布局 (不受信输入): 解码入口内部同源校验拒收, 不解引用
		BoardLayout bad = demoLayout();
		bad.slots[20].kind = SlotKind::kArmHead;   // bus0/motor0 默认 → 与槽0 重复 + 输出不受信
		rf.id = kRunResponseId;
		std::memcpy(rx, &rf, sizeof(rf));
		check(!decodeBoardResponseV2(rx, sizeof(rx), bad, kRunResponseId, keep, 24 + 10), "非法布局 (重复槽) 解码拒收");
		BoardLayout bad2 = demoLayout();
		bad2.slots[20] = {SlotKind::kArmHead, 1.0, 1.0, 0, 0, 3, 0};   // 臂 kind 挂 bus4 → 走底盘分支读 8 电机外的位? 校验先拒
		check(!decodeBoardResponseV2(rx, sizeof(rx), bad2, kRunResponseId, keep, 24 + 10), "非法布局 (kind 通道错配) 解码拒收");
	}

	printf("[6] PCL 补充字帧 (源码 :292-293: ×10 定标)\n");
	{
		PclParam pm[kArmMotorsPerBus]{};
		for (int i = 0; i < 8; ++i) { pm[i] = {true, 20.0, 23.0}; }
		uint8_t frame[kControlFrameSize];
		check(encodePclConfigFrame(1, pm, frame, sizeof(frame)), "PCL 帧编码受理");
		ControlFrameBits f;
		std::memcpy(&f, frame, sizeof(f));
		BusPclBits pcl;
		std::memcpy(&pcl, &f.bus[1], sizeof(pcl));
		check(pcl.ctrl_word == 0x72, "目标总线 ctrl_word=0x72");
		check(f.bus[0].ctrl_word == 0x00 && f.bus_chassis.ctrl_word == 0x00, "其余总线零化 (查询形态)");
		check(pcl.motor[3].enable == 1 && pcl.motor[3].limit_tor == 200 && pcl.motor[3].ki == 230, "limit_tor 20→200, ki 23→230 (×10)");
		pm[0].limit_tor = 500.0;   // 12 位上限 4095/10=409.5
		check(!encodePclConfigFrame(1, pm, frame, sizeof(frame)), "limit_tor 越位宽拒收");
	}

	printf("\n%d 项 FAIL\n", fails);
	return fails == 0 ? 0 : 1;
}
