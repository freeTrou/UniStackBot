/*
 * test_hal_crosscheck —— 新 codec V2 × 冻结原 HAL 独立对拍 (g++ 直编, 零 ROS)
 *
 * 执行单 §11.6/§12.2: 参考实现 = hal_reference_67a0a0c.hpp (冻结 SHA 逐字提取),
 * **不与新 codec 共用 FakeBoard/同源代码互证**。覆盖:
 *   正负方向 / 零点 / 半量化步 / 位宽边界 / 增益 (PCL kp/kd) / PCL tar_tor /
 *   完整物理槽布局整帧对拍 (启用升降 + 禁用轮端共帧) / 升降 TX↔RX 非互逆路径 /
 *   HAL 越界 UB 输入 → 新实现明确拒绝 (不复刻未定义行为)。
 *
 * 编译: 见 unistackbot_hardware/udp_board_master/test/run_udp_board_test.sh [1d]
 */
#include <cmath>
#include <cstdio>
#include <cstring>

#include "unistackbot_protocol/board_protocol.hpp"
#include "hal_reference_67a0a0c.hpp"

using namespace unistackbot_protocol;
using hal_ref::TxCmd;

static int fails = 0;
static void check(bool ok, const char * what)
{
	printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
	if (!ok) { ++fails; }
}
// 位级相等 (raw)
static bool same16(std::int16_t a, std::int16_t b) { return a == b; }
// 双精度位级相等 (同序表达式应逐位一致)
static bool sameF(double a, double b) { return std::memcmp(&a, &b, sizeof(double)) == 0; }

int main()
{
	printf("[1] TX 臂 PCL: 正负方向/零点/半量化步/边界/增益 (HAL :451-457)\n");
	{
		const double dirs[2] = {1.0, -1.0};
		const double pos_cases[] = {0.0, 0.0002, -0.0002, 0.0004, -0.0004, 0.5, -0.5, 1.0, -1.0,
			6.5532, -6.5532};   // 含半量化步 (×2500=0.5 截断) 与位宽内边界 (16383×0.0004)
		const double vel_cases[] = {0.0, 1.0, -1.0, 0.0005, -0.0005, 16.383};
		const double tor_cases[] = {0.0, 3.0, -3.0, 409.4, -409.4};   // /0.2 ≤ 2047
		bool all_ok = true;
		for (double d : dirs)
		{
			for (double p : pos_cases)
			{
				const TxCmd ref = hal_ref::tx_arm_pcl(p, 0.0, 0.0, d, 0.0f, 0.0f);
				std::int16_t rp = 0, rv = 0;
				const SlotConv sc{SlotKind::kArmHead, d, 1.0, 0, 0, 0, 0};
				if (!slotEncodeCommand(sc, p, 0.0, rp, rv) || !same16(rp, ref.tar_pos))
				{
					all_ok = false;
				}
			}
			for (double v : vel_cases)
			{
				const TxCmd ref = hal_ref::tx_arm_pcl(0.0, v, 0.0, d, 0.0f, 0.0f);
				std::int16_t rp = 0, rv = 0;
				const SlotConv sc{SlotKind::kArmHead, d, 1.0, 0, 0, 0, 0};
				if (!slotEncodeCommand(sc, 0.0, v, rp, rv) || !same16(rv, ref.tar_vel))
				{
					all_ok = false;
				}
			}
			for (double t : tor_cases)
			{
				const TxCmd ref = hal_ref::tx_arm_pcl(0.0, 0.0, t, d, 0.0f, 0.0f);
				// tar_tor 走 encodeBoardControlV2 (slotEncode 不含 tor 通路)
				BoardLayout lay;
				lay.slots.resize(1);
				lay.slots[0] = {SlotKind::kArmHead, d, 1.0, 80.0, 4.6f, 0, 0};
				NodeCommand cmd{NodeMode::kRun, true, t, 0.0, 0.0, 0.0, 0.0};
				const std::uint8_t cw[4] = {kCtrlWordPcl, 0x00, 0x00, 0x00};
				std::uint8_t frame[kControlFrameSize];
				if (!encodeBoardControlV2(&cmd, 1, lay, cw, frame, sizeof(frame)))
				{
					all_ok = false;
					break;
				}
				ControlFrameBits f;
				std::memcpy(&f, frame, sizeof(f));
				if (!same16(f.bus[0].motor[0].tar_tor, ref.tar_tor))
				{
					all_ok = false;
				}
			}
		}
		check(all_ok, "pos/vel/tor 全 case 矩阵 (±方向/半步/边界) 与 HAL 位级一致");
		// 增益: kp/kd yaml 值 → /0.5 与 /0.05 (位宽内)
		{
			const float kp_y = 80.0f, kd_y = 4.6f;
			const TxCmd ref = hal_ref::tx_arm_pcl(0.0, 0.0, 0.0, 1.0, kp_y, kd_y);
			BoardLayout lay;
			lay.slots.resize(1);
			lay.slots[0] = {SlotKind::kArmHead, 1.0, 1.0, 80.0, 4.6, 0, 0};
			NodeCommand cmd{NodeMode::kRun, true, 0, 0.0, 0.0, 80.0, 4.6};
			const std::uint8_t cw[4] = {kCtrlWordPcl, 0x00, 0x00, 0x00};
			std::uint8_t frame[kControlFrameSize];
			check(encodeBoardControlV2(&cmd, 1, lay, cw, frame, sizeof(frame)), "增益用例编码受理");
			ControlFrameBits f;
			std::memcpy(&f, frame, sizeof(f));
			check(f.bus[0].motor[0].kp == ref.kp && f.bus[0].motor[0].kd_ki == ref.kd_ki,
				"PCL 增益 kp/0.5, kd/0.05 与 HAL 位级一致 (kd=4.6→91 IEEE 截断)");
			// PCL 速度限制 (tar_vel 通路, 位宽顶邻域): 16.383/0.001 = 16382.999…9 (IEEE)
			// → ×2 截断 >>1 = 16382 —— 心算 16383 又是十进制陷阱, 期望用同型算式
			std::int16_t rp = 0, rv = 0;
			const SlotConv sc{SlotKind::kArmHead, 1.0, 1.0, 0, 0, 0, 0};
			const int vel_expect = static_cast<int>(static_cast<short>(16.383 / 0.001 * 2.0)) >> 1;
			check(vel_expect == 16382, "探针自证: 16.383/0.001 → 16382 非 16383");
			check(slotEncodeCommand(sc, 0.0, 16.383, rp, rv) && rv == vel_expect, "PCL vel 位宽顶邻域与 HAL 同型截断");
		}
	}

	printf("[2] TX bus4: 轮/升降/槽9 (HAL :396-410)\n");
	{
		const double dirs[2] = {1.0, -1.0};
		const double cases[] = {0.0, 0.3, -0.3, 0.5, -0.5, 1.62, -1.62, 3.2766, -3.2766};   // 轮位宽顶 6.5532/2
		bool wheel_ok = true, lift_ok = true;
		for (double d : dirs)
		{
			for (double p : cases)
			{
				const TxCmd ref = hal_ref::tx_chassis(2, p, 0.0, d);   // 轮 (motor<8)
				std::int16_t rp = 0, rv = 0;
				const SlotConv sc{SlotKind::kWheelDrive, d, 1.0, 0, 0, 3, 2};
				if (std::fabs(p) <= 3.2766)   // 位宽内才比 (越界 HAL 是 UB, 见 [5])
				{
					if (!slotEncodeCommand(sc, p, 0.0, rp, rv) || !same16(rp, ref.tar_pos))
					{
						wheel_ok = false;
					}
				}
				else if (slotEncodeCommand(sc, p, 0.0, rp, rv))
				{
					wheel_ok = false;   // 越位宽必须拒
				}
				const TxCmd lif = hal_ref::tx_chassis(8, p, 0.0, d);
				const SlotConv sl{SlotKind::kLift, d, 1.0, 0, 0, 3, 8};
				if (std::fabs(p) <= 0.65532)
				{
					if (!slotEncodeCommand(sl, p, 0.0, rp, rv) || !same16(rp, lif.tar_pos))
					{
						lift_ok = false;
					}
				}
				else if (slotEncodeCommand(sl, p, 0.0, rp, rv))
				{
					lift_ok = false;
				}
			}
		}
		check(wheel_ok, "轮槽 pos 全 case (±方向/边界) 与 HAL 位级一致; 越界拒");
		check(lift_ok, "lift pos 全 case 与 HAL 位级一致 (0.3→7499 IEEE 截断); 越界拒");
		// 速度: golden 外锚 1.62 → 540
		std::int16_t rp = 0, rv = 0;
		const SlotConv w{SlotKind::kWheelDrive, 1.0, 1.0, 0, 0, 3, 0};
		check(slotEncodeCommand(w, 0.0, 1.62, rp, rv) && rv == hal_ref::tx_chassis(0, 0.0, 1.62, 1.0).tar_vel,
			"轮速 1.62 → 540 与 HAL 一致 (golden:61 外锚)");
	}

	printf("[3] RX 臂/bus4: 换算全族位级对拍 (HAL :484-505, :522-525)\n");
	{
		const double dirs[2] = {1.0, -1.0};
		const std::int32_t raws[] = {0, 1, -1, 1000, -1000, 1250, 5800, 16383, -16384, 65535, -65536};
		bool arm_ok = true, wheel_ok = true, steer_ok = true, lift_ok = true;
		for (double d : dirs)
		{
			for (std::int32_t r : raws)
			{
				// 臂槽: 15 位字段值 (<<1/2 恢复原值——参考用 int16 入参, 被测用位域字段值)
				const std::int16_t in15 = static_cast<std::int16_t>(static_cast<std::uint16_t>(r & 0x7FFF));
				double rp = 0, rv = 0, rt = 0;
				hal_ref::rx_arm(in15, in15, in15, d, rp, rv, rt);
				double p = 0, v = 0, t = 0;
				const SlotConv sc{SlotKind::kArmHead, d, 1.0, 0, 0, 0, 0};
				if (!slotDecodeFeedback(sc, in15, in15, in15, p, v, t) ||
					!sameF(p, rp) || !sameF(v, rv) || !sameF(t, rt))
				{
					arm_ok = false;
				}
				// 轮 0/3 (rx_extra_sign=−1) 与 1/2, 转向 4-7, lift 8
				double wp = 0, wv = 0, wt = 0;
				hal_ref::rx_chassis(0, r, r, static_cast<std::int16_t>(r), d, wp, wv, wt);
				double p2 = 0, v2 = 0, t2 = 0;
				const SlotConv w0{SlotKind::kWheelDrive, d, -1.0, 0, 0, 3, 0};
				if (!slotDecodeFeedback(w0, r, r, static_cast<std::int16_t>(r), p2, v2, t2) ||
					!sameF(p2, wp) || !sameF(v2, wv) || !sameF(t2, wt))
				{
					wheel_ok = false;
				}
				double w1p = 0, w1v = 0, w1t = 0;
				hal_ref::rx_chassis(1, r, r, static_cast<std::int16_t>(r), d, w1p, w1v, w1t);
				const SlotConv w1{SlotKind::kWheelDrive, d, 1.0, 0, 0, 3, 1};
				if (!slotDecodeFeedback(w1, r, r, static_cast<std::int16_t>(r), p2, v2, t2) ||
					!sameF(p2, w1p) || !sameF(v2, w1v) || !sameF(t2, w1t))
				{
					wheel_ok = false;
				}
				double sp = 0, sv = 0, st = 0;
				hal_ref::rx_chassis(5, r, r, static_cast<std::int16_t>(r), d, sp, sv, st);
				const SlotConv s5{SlotKind::kSteer, d, 1.0, 0, 0, 3, 5};
				if (!slotDecodeFeedback(s5, r, r, static_cast<std::int16_t>(r), p2, v2, t2) ||
					!sameF(p2, sp) || !sameF(v2, sv) || !sameF(t2, st))
				{
					steer_ok = false;
				}
				double lp = 0, lv = 0, lt = 0;
				hal_ref::rx_chassis(8, r, r, static_cast<std::int16_t>(r), d, lp, lv, lt);
				const SlotConv l8{SlotKind::kLift, d, 1.0, 0, 0, 3, 8};
				if (!slotDecodeFeedback(l8, r, r, static_cast<std::int16_t>(r), p2, v2, t2) ||
					!sameF(p2, lp) || !sameF(v2, lv) || !sameF(t2, lt))
				{
					lift_ok = false;
				}
			}
		}
		check(arm_ok, "臂 RX pos/vel/tor 全 case 位级一致 (含 16383/-16384 边界)");
		check(wheel_ok, "轮槽0 RX (槽0/3 反号) 全 case 位级一致");
		check(steer_ok, "转向 RX (减速比 9) 全 case 位级一致");
		check(lift_ok, "lift RX (×10/1000/65536×(−1)+0.5f) 全 case 位级一致");
	}

	printf("[4] 整帧对拍: 完整 34 槽布局, 启用升降 + 禁用轮端共帧\n");
	{
		// 物理布局: bus0/1 双臂7+夹爪, bus3 头2, bus4 = 4轮+4转向+lift+槽9; 轮/头/夹爪禁用
		BoardLayout lay;
		lay.slots.resize(34, SlotConv{});
		const double ldir[8] = {1, 1, -1, -1, -1, -1, -1, 1};
		const double rdir[8] = {-1, 1, -1, 1, -1, -1, 1, 1};   // main yaml direction 候选 (S0B)
		for (int i = 0; i < 8; ++i) { lay.slots[i] = {SlotKind::kArmHead, ldir[i], 1.0, 60.0, 3.0, 0, static_cast<std::uint8_t>(i)}; }
		for (int i = 0; i < 8; ++i) { lay.slots[8 + i] = {SlotKind::kArmHead, rdir[i], 1.0, 60.0, 3.0, 1, static_cast<std::uint8_t>(i)}; }
		lay.slots[16] = {SlotKind::kArmHead, 1.0, 1.0, 0, 0, 2, 0};   // head_yaw
		lay.slots[17] = {SlotKind::kArmHead, 1.0, 1.0, 0, 0, 2, 1};   // head_pitch
		for (int i = 0; i < 4; ++i) { lay.slots[18 + i] = {SlotKind::kWheelDrive, 1.0, (i == 0 || i == 3) ? -1.0 : 1.0, 0, 0, 3, static_cast<std::uint8_t>(i)}; }
		for (int i = 0; i < 4; ++i) { lay.slots[22 + i] = {SlotKind::kSteer, 1.0, 1.0, 0, 0, 3, static_cast<std::uint8_t>(4 + i)}; }
		lay.slots[26] = {SlotKind::kLift, 1.0, 1.0, 0, 0, 3, 8};
		// 槽 27-33 = kUnused (34 槽物理布局不压缩)
		NodeCommand cmds[34];
		for (int j = 0; j < 14; ++j)
		{
			const std::size_t slot = j < 7 ? j : j + 1;   // 槽 7/15 = 夹爪
			cmds[slot] = {NodeMode::kRun, true, 0.5, 0.2, 0.3 + 0.01 * j, 80.0, 4.6};   // 双臂运动
		}
		cmds[7] = {NodeMode::kStop};    // 夹爪禁用
		cmds[15] = {NodeMode::kStop};
		cmds[16] = {NodeMode::kStop};   // 头禁用
		cmds[17] = {NodeMode::kStop};
		for (int i = 18; i < 26; ++i) { cmds[i] = {NodeMode::kStop}; }   // 轮/转向禁用
		cmds[26] = {NodeMode::kRun, true, 0, 0.01, 0.35, 0, 0};   // lift 启用 (bus4 候选字)
		const std::uint8_t cw[4] = {kCtrlWordPcl, kCtrlWordPcl, kCtrlWordPcl, kCtrlWordAdrc};
		std::uint8_t frame[kControlFrameSize];
		check(encodeBoardControlV2(cmds, 34, lay, cw, frame, sizeof(frame)), "34 槽整帧编码受理");
		ControlFrameBits ours;
		std::memcpy(&ours, frame, sizeof(ours));
		// HAL 侧逐槽生成参考帧 (同一输入)
		ControlFrameBits ref{};
		ref.id = kControlFrameId;
		ref.bus[0].ctrl_word = cw[0];
		ref.bus[1].ctrl_word = cw[1];
		ref.bus[2].ctrl_word = cw[2];
		ref.bus_chassis.ctrl_word = cw[3];
		for (int i = 0; i < 14; ++i)
		{
			const std::size_t bus = i / 7, m = i % 7;
			const double d = (bus == 0 ? ldir[m] : rdir[m]);
			const TxCmd c = hal_ref::tx_arm_pcl(0.3 + 0.01 * i, 0.2, 0.5, d, 80.0f, 4.6f);
			ref.bus[bus].motor[m].enable = 1;
			ref.bus[bus].motor[m].tar_pos = c.tar_pos;
			ref.bus[bus].motor[m].tar_vel = c.tar_vel;
			ref.bus[bus].motor[m].tar_tor = c.tar_tor;
			ref.bus[bus].motor[m].kp = c.kp;
			ref.bus[bus].motor[m].kd_ki = c.kd_ki;
		}
		const TxCmd lift = hal_ref::tx_chassis(8, 0.35, 0.01, 1.0);
		ref.bus_chassis.motor[8].enable = 1;
		ref.bus_chassis.motor[8].tar_pos = lift.tar_pos;
		ref.bus_chassis.motor[8].tar_vel = lift.tar_vel;
		// 其余槽零化 (HAL 禁用语义: enable=0 + 零载荷, 帧 memset(0) 基底)
		std::uint8_t refb[kControlFrameSize];
		std::memcpy(refb, &ref, sizeof(ref));
		check(std::memcmp(frame, refb, kControlFrameSize) == 0, "整帧 278B 与 HAL 逐槽生成位级一致 (升降启用+轮端禁用共帧)");
	}

	printf("[5] 升降非互逆路径 + HAL 越界 UB → 新实现明确拒绝\n");
	{
		std::int16_t rp = 0, rv = 0;
		const SlotConv sl{SlotKind::kLift, 1.0, 1.0, 0, 0, 3, 8};
		check(slotEncodeCommand(sl, 0.3, 0.0, rp, rv) && rp == 7499, "lift TX 0.3m → raw 7499");
		double p = 0, v = 0, t = 0;
		check(slotDecodeFeedback(sl, 7499, 0, 0, p, v, t) && !sameF(p, 0.3), "lift RX(7499) ≠ 0.3 (分置公式非互逆, 文档化事实)");
		const SlotConv sa{SlotKind::kArmHead, 1.0, 1.0, 0, 0, 0, 0};
		check(!slotEncodeCommand(sa, 7.0, 0.0, rp, rv), "臂 pos 7.0 rad: HAL int16 越界=UB, 新实现预校验拒 (不复刻)");
		check(!slotEncodeCommand(sl, 0.7, 0.0, rp, rv), "lift 0.7m 越位宽: 新实现拒");
		check(!slotEncodeCommand(sa, 0.0, 20.0, rp, rv), "臂 vel 20 越位宽: 新实现拒");
	}

	printf("\n%d 项 FAIL\n", fails);
	return fails == 0 ? 0 : 1;
}
