#include "unistackbot_protocol/board_protocol.hpp"

#include <cmath>

namespace unistackbot_protocol
{

bool encodeControl(const ControlFrameBits & in, uint8_t * out, size_t len)
{
	if (out == nullptr || len != kControlFrameSize)
	{
		return false;
	}
	ControlFrameBits f = in;
	f.id = kControlFrameId;   // 帧头 id 由编码器统一落章, 调用方不负责
	std::memcpy(out, &f, sizeof(f));
	return true;
}

bool decodeControl(const uint8_t * buf, size_t len, ControlFrameBits & out)
{
	if (buf == nullptr || len != kControlFrameSize || buf[1] != kControlFrameId)
	{
		return false;
	}
	std::memcpy(&out, buf, sizeof(out));
	return true;
}

bool encodeResponse(const ResponseFrameBits & in, uint8_t * out, size_t len)
{
	if (out == nullptr || len != kResponseFrameSize)
	{
		return false;
	}
	ResponseFrameBits f = in;
	f.id = kResponseFrameId;
	std::memcpy(out, &f, sizeof(f));
	return true;
}

bool decodeResponse(const uint8_t * buf, size_t len, ResponseFrameBits & out)
{
	if (buf == nullptr || len != kResponseFrameSize || buf[1] != kResponseFrameId)
	{
		return false;
	}
	std::memcpy(&out, buf, sizeof(out));
	return true;
}

const MotorCmdBits * chassisCmdMotor(const ControlFrameBits & f, size_t i)
{
	return i < kChassisMotorCount ? &f.bus_chassis.motor[i] : nullptr;
}

const MotorStateChassisBits * chassisStateMotor(const ResponseFrameBits & f, size_t i)
{
	return i < kChassisMotorCount ? &f.bus_chassis.motor[i] : nullptr;
}

bool encodeBoardControl(const NodeCommand * cmds, std::size_t n, uint8_t * out, std::size_t cap, uint8_t ctrl_word)
{
	constexpr std::size_t kMaxSlots = kArmBusCount * kArmMotorsPerBus + kChassisMotorCount;
	if (cmds == nullptr || out == nullptr || cap < kControlFrameSize || n > kMaxSlots)
	{
		return false;
	}
	for (std::size_t i = 0; i < n; ++i)
	{
		if (!std::isfinite(cmds[i].position) || !std::isfinite(cmds[i].speed))
		{
			return false;   // 非有限值一票拒收 (与 unitree encode 同纪律)
		}
	}
	constexpr std::size_t kArmSlots = kArmBusCount * kArmMotorsPerBus;
	ControlFrameBits f{};
	f.ts = 0;                  // 时戳由主站发送侧填 (板按帧到达节拍工作)
	f.id = kControlFrameId;
	f.bus_chassis.ctrl_word = ctrl_word;   // 底盘槽 ctrl_word 同臂总线 (语义 M4)
	for (std::size_t i = 0; i < n; ++i)
	{
		MotorCmdBits & m = i < kArmSlots
			? f.bus[i / kArmMotorsPerBus].motor[i % kArmMotorsPerBus]
			: f.bus_chassis.motor[i - kArmSlots];
		const bool enable = cmds[i].mode == NodeMode::kRun || cmds[i].mode == NodeMode::kEnable;
		m.enable = enable ? 1 : 0;
		m.tar_pos = static_cast<std::int16_t>(cmds[i].position * kBoardScale);
		m.tar_vel = static_cast<std::int16_t>(cmds[i].speed * kBoardScale);
		m.tar_tor = 0;   // tau 定标无实录证据 (M4 HAL yaml 对齐后开)
		m.kp = 0;
		m.kd_ki = 0;
	}
	for (std::size_t b = 0; b < kArmBusCount; ++b)
	{
		f.bus[b].ctrl_word = ctrl_word;
	}
	std::memcpy(out, &f, sizeof(f));
	return true;
}

bool decodeBoardResponse(const uint8_t * buf, std::size_t len, NodeFeedback * fbs, std::size_t n)
{
	constexpr std::size_t kMaxSlots = kArmBusCount * kArmMotorsPerBus + kChassisMotorCount;
	ResponseFrameBits f{};
	if (!decodeResponse(buf, len, f) || fbs == nullptr || n > kMaxSlots)
	{
		return false;
	}
	constexpr std::size_t kArmSlots = kArmBusCount * kArmMotorsPerBus;
	for (std::size_t i = 0; i < n; ++i)
	{
		NodeFeedback & fb = fbs[i];
		fb.node_id = static_cast<std::uint8_t>(i);
		if (i >= kArmSlots)
		{
			// 底盘槽 (MotorStateChassisBits): 定标/语义 M4 真板批次, 暂同臂槽 ×1000 口径
			const MotorStateChassisBits & m = f.bus_chassis.motor[i - kArmSlots];
			fb.position = static_cast<double>(m.cur_pos) / kBoardScale;
			fb.speed = static_cast<double>(m.cur_vel) / kBoardScale;
			fb.error_raw = m.error;
			fb.state_raw = m.status;
			continue;
		}
		const MotorStateBits & m = f.bus[i / kArmMotorsPerBus].motor[i % kArmMotorsPerBus];
		fb.position = static_cast<double>(m.cur_pos) / kBoardScale;
		fb.speed = static_cast<double>(m.cur_vel) / kBoardScale;
		fb.tau = 0.0;                                   // 定标未开 (编码侧对称)
		fb.error_raw = m.error;
		fb.state_raw = (static_cast<std::uint32_t>(m.enable ? 1 : 0) << 8) | m.status;
		fb.mode = m.enable ? NodeMode::kRun : NodeMode::kStop;
	}
	return true;
}


// ---- V2 槽位换算族 (2026-11-04; 公式逐行复刻 mos_hal2.0@67a0a0c socket_node.cpp) ----
namespace
{
// 位摆放逐位复刻: raw = int16(v/scale × 2 × dir) >> 1 (HAL :398-399/:403-404 同形);
// 产物位宽 15 位 → 预校验 |v/scale| ≤ 16383 (执行单 §11.2: 越界拒收, 不靠截断)
[[nodiscard]] bool place15(double scaled, std::int16_t & out)
{
	if (!std::isfinite(scaled) || std::fabs(scaled) > 16383.0)
	{
		return false;
	}
	out = static_cast<std::int16_t>(static_cast<std::int16_t>(scaled * 2.0)) >> 1;
	return true;
}
}  // namespace

bool validateBoardLayout(const BoardLayout & layout, std::string * why)
{
	constexpr std::size_t kMaxSlots = kArmBusCount * kArmMotorsPerBus + kChassisMotorCount;
	const auto fail = [why](const char * msg) {
		if (why != nullptr)
		{
			*why = msg;
		}
		return false;
	};
	if (layout.slots.empty() || layout.slots.size() > kMaxSlots)
	{
		return fail("布局槽数 0 或 >34 (帧容量)");
	}
	std::uint64_t used = 0;   // 槽位占用位图 (bus×10+motor ≤ 39)
	for (std::size_t i = 0; i < layout.slots.size(); ++i)
	{
		const SlotConv & sc = layout.slots[i];
		if (sc.kind == SlotKind::kUnused)
		{
			continue;   // 空槽不占物理地址 (bus/motor 忽略)
		}
		if (!std::isfinite(sc.direction) || (sc.direction != 1.0 && sc.direction != -1.0) ||
			!std::isfinite(sc.rx_extra_sign) || (sc.rx_extra_sign != 1.0 && sc.rx_extra_sign != -1.0))
		{
			return fail("direction/rx_extra_sign 非有限或非 ±1 (HAL yaml 词表)");
		}
		if (!std::isfinite(sc.pcl_kp) || sc.pcl_kp < 0.0 || !std::isfinite(sc.pcl_kd) || sc.pcl_kd < 0.0)
		{
			return fail("pcl_kp/pcl_kd 非有限或为负");
		}
		// kind ↔ 物理通道组合 (换算公式按 kind 选, 错配 = 用错公式)
		bool legal = false;
		switch (sc.kind)
		{
		case SlotKind::kArmHead:
			legal = sc.bus < kArmBusCount && sc.motor < kArmMotorsPerBus;
			break;
		case SlotKind::kWheelDrive:
			legal = sc.bus == 3 && sc.motor < 4;             // bus4 槽 0-3 (HAL :488 分支)
			break;
		case SlotKind::kSteer:
			legal = sc.bus == 3 && sc.motor >= 4 && sc.motor < 8;   // bus4 槽 4-7 (HAL :499 分支)
			break;
		case SlotKind::kLift:
			legal = sc.bus == 3 && sc.motor == 8;            // bus4 槽 8 (HAL :485 分支)
			break;
		case SlotKind::kUnused:
			break;
		}
		if (!legal)
		{
			return fail("kind 与 bus/motor 物理通道不匹配 (换算公式将用错)");
		}
		const std::uint64_t bit = 1ull << (sc.bus * 10 + sc.motor);
		if ((used & bit) != 0u)
		{
			return fail("物理槽重复映射 (两逻辑节点指向同一 bus/motor)");
		}
		used |= bit;
	}
	return true;
}

bool slotEncodeCommand(const SlotConv & slot, double position, double speed,
	std::int16_t & raw_pos, std::int16_t & raw_vel)
{
	raw_pos = 0;
	raw_vel = 0;
	if (!std::isfinite(position) || !std::isfinite(speed))
	{
		return false;
	}
	double pos_scale = 0.0, vel_scale = 0.0;
	switch (slot.kind)
	{
	case SlotKind::kArmHead: pos_scale = 0.0004; vel_scale = 0.001; break;
	case SlotKind::kWheelDrive:
	case SlotKind::kSteer: pos_scale = 0.0002; vel_scale = 0.003; break;
	case SlotKind::kLift: pos_scale = 0.00004; vel_scale = 0.0001; break;
	case SlotKind::kUnused: return true;   // 空槽: 零载荷占位 (调用方不传值)
	default: return false;
	}
	const double d = slot.direction;
	return place15(position / pos_scale * d, raw_pos) && place15(speed / vel_scale * d, raw_vel);
}

bool slotDecodeFeedback(const SlotConv & slot, std::int32_t cur_pos, std::int32_t cur_vel,
	std::int16_t cur_tor, double & position, double & speed, double & tau)
{
	position = 0.0;
	speed = 0.0;
	tau = 0.0;
	constexpr double kTwoPi = 6.283185307179586476925286766559;
	switch (slot.kind)
	{
	case SlotKind::kArmHead:
		// HAL :522-525: (cur_pos<<1)/2×0.0004×dir (15 位字段 <<1/2 为原值恢复, int 提升后安全)
		position = static_cast<double>(cur_pos) * 0.0004 * slot.direction;
		speed = static_cast<double>(cur_vel) * 0.001 * slot.direction;
		tau = static_cast<double>(cur_tor) * 0.2 * slot.direction;   // (cur_tor<<4)/16×0.2×dir
		return true;
	case SlotKind::kLift:
		// HAL :485-486: 固定公式, 无 direction —— ×10/1000/65536×(−1)+0.5m 零偏; 力矩吃 direction
		position = static_cast<double>(cur_pos) * 10.0 / 1000.0 / 65536.0 * (-1.0) + 0.5;
		speed = static_cast<double>(cur_vel) * 10.0 / 1000.0 / (4096.0 * 256.0);
		tau = static_cast<double>(cur_tor) * slot.direction;
		return true;
	case SlotKind::kWheelDrive:
		// HAL :488-494: ×2π/(65536×10) (槽 0/3 额外 −1 → rx_extra_sign); 速度含电机额定换算 1875/60
	{
		const double s = slot.direction * slot.rx_extra_sign;
		position = static_cast<double>(cur_pos) * kTwoPi * s / (65536.0 * 10.0);
		speed = static_cast<double>(cur_vel) * kTwoPi / 65536.0 / 10.0 / 512.0 * 1875.0 / 60.0 * s;
		tau = static_cast<double>(cur_tor) * s;
		return true;
	}
	case SlotKind::kSteer:
		// HAL :499-501: 转向减速比 9; 速度同样含 1875/60 换算
		position = static_cast<double>(cur_pos) * kTwoPi * slot.direction / (65536.0 * 9.0);
		speed = static_cast<double>(cur_vel) * kTwoPi / 65536.0 / 9.0 / 512.0 * 1875.0 / 60.0 * slot.direction;
		tau = static_cast<double>(cur_tor) * slot.direction;
		return true;
	case SlotKind::kUnused:
		return true;
	}
	return false;
}

bool encodeBoardControlV2(const NodeCommand * cmds, std::size_t n, const BoardLayout & layout,
	const std::uint8_t ctrl_word[4], std::uint8_t * out, std::size_t cap)
{
	if (cmds == nullptr || out == nullptr || ctrl_word == nullptr || cap < kControlFrameSize ||
		n != layout.slots.size() || n == 0 || n > kArmBusCount * kArmMotorsPerBus + kChassisMotorCount)
	{
		return false;
	}
	if (!validateBoardLayout(layout, nullptr))
	{
		return false;   // 只接受已验证布局 (§12.1-3: 不受信输入路径封闭)
	}
	for (std::size_t i = 0; i < n; ++i)
	{
		if (!std::isfinite(cmds[i].position) || !std::isfinite(cmds[i].speed) ||
			!std::isfinite(cmds[i].kp) || !std::isfinite(cmds[i].kd) || !std::isfinite(cmds[i].tau))
		{
			return false;
		}
	}
	for (std::size_t b = 0; b < 4; ++b)
	{
		switch (ctrl_word[b])
		{
		case kCtrlWordQuery:
		case kCtrlWordReset:
		case kCtrlWordPdMit:
		case kCtrlWordPcl:
		case kCtrlWordAdrc:
		case kCtrlWordSpeedPi:
		case kCtrlWordCatastrophe:
			break;
		default:
			return false;   // 未知控制字 = 未知事务, 帧面拒收 (§11.4 词表纪律)
		}
	}
	ControlFrameBits f{};
	f.ts = 0;   // 主站发送侧落章
	f.id = kControlFrameId;
	f.bus[0].ctrl_word = ctrl_word[0];
	f.bus[1].ctrl_word = ctrl_word[1];
	f.bus[2].ctrl_word = ctrl_word[2];
	f.bus_chassis.ctrl_word = ctrl_word[3];
	for (std::size_t i = 0; i < n; ++i)
	{
		const SlotConv & sc = layout.slots[i];
		if (sc.kind == SlotKind::kUnused)
		{
			continue;   // 空槽不占址 (帧零初始化即零载荷占位; 防 bus/motor 缺省值 (0,0) 别名覆盖实槽 —— 2026-11-04 实锤)
		}
		const std::uint8_t word = ctrl_word[sc.bus < kArmBusCount ? sc.bus : 3];
		const bool enabled = cmds[i].mode == NodeMode::kRun || cmds[i].mode == NodeMode::kEnable;
		if (enabled && word == kCtrlWordQuery)
		{
			return false;   // §12.1-5: 查询形态总线不得携运动使能 (bus4=0x00 占位不放升降)
		}
		MotorCmdBits & m = sc.bus < kArmBusCount
			? f.bus[sc.bus].motor[sc.motor]
			: f.bus_chassis.motor[sc.motor];   // 布局已验证, 地址合法
		m.enable = enabled ? 1 : 0;
		if (!enabled)
		{
			continue;   // 最终门控帧面: 禁用槽零载荷 (帧零初始化; 锁存/使能语义住总线层)
		}
		std::int16_t rp = 0, rv = 0;
		if (!slotEncodeCommand(sc, cmds[i].position, cmds[i].speed, rp, rv))
		{
			return false;
		}
		m.tar_pos = rp;
		m.tar_vel = rv;
		// PCL 总线的增益/力矩定标 (源码 :451-457): kp=vendor/0.5 (11 位), kd_ki=vendor/0.05 (10 位),
		// tar_tor=tau/0.2 (12 位, 位摆放 int16(x×16)>>4); 非 PCL 总线增益零 (模式换算待证据, 今日范围 PCL)
		if (word == kCtrlWordPcl)
		{
			const double kp_raw = cmds[i].kp / 0.5;
			const double kd_raw = cmds[i].kd / 0.05;
			if (kp_raw < 0.0 || kp_raw > 2047.0 || kd_raw < 0.0 || kd_raw > 1023.0)
			{
				return false;   // 位宽拒收 (11/10 位)
			}
			const double tor_scaled = cmds[i].tau / 0.2;
			if (!std::isfinite(tor_scaled) || std::fabs(tor_scaled) > 2047.0)
			{
				return false;   // 12 位拒收 (HAL int16(x*16)>>4 的越界半程是 UB, 预校验拒)
			}
			m.kp = static_cast<std::uint16_t>(kp_raw);
			m.kd_ki = static_cast<std::uint16_t>(kd_raw);
			// 源码 :453: /0.2 * 16 * direction >> 4 (×16/×dir 精确, 与 HAL 同序同舍入)
			m.tar_tor = static_cast<std::int16_t>(
				static_cast<std::int16_t>(cmds[i].tau / 0.2 * 16.0 * sc.direction)) >> 4;
		}
	}
	std::memcpy(out, &f, sizeof(f));
	return true;
}

bool decodeBoardResponseV2(const std::uint8_t * buf, std::size_t len, const BoardLayout & layout,
	std::uint8_t expected_id, NodeFeedback * fbs, std::size_t n)
{
	constexpr std::size_t kMaxSlots = kArmBusCount * kArmMotorsPerBus + kChassisMotorCount;
	if (buf == nullptr || len != kResponseFrameSize || fbs == nullptr ||
		n != layout.slots.size() || n == 0 || n > kMaxSlots)
	{
		return false;
	}
	if (!validateBoardLayout(layout, nullptr))
	{
		return false;   // 只接受已验证布局 (§12.1-3)
	}
	ResponseFrameBits f{};
	std::memcpy(&f, buf, sizeof(f));
	if (f.id != expected_id)
	{
		return false;   // 帧种类 id 各自声明 (执行单 §11.4), 不放行未知 id
	}
	// 暂存解码, 成功才发布 (§12.1-4: 失败不改调用方输出, 不留部分快照)
	NodeFeedback staging[kMaxSlots];
	for (std::size_t i = 0; i < n; ++i)
	{
		const SlotConv & sc = layout.slots[i];
		NodeFeedback & fb = staging[i];
		fb = NodeFeedback{};   // 确定的初值: 全零 + kStop
		fb.node_id = static_cast<std::uint8_t>(i);
		if (sc.kind == SlotKind::kUnused)
		{
			continue;   // §12.1-2: 空槽不读帧内任何字节 (不镜像默认地址 (0,0) 的实电机状态)
		}
		if (sc.bus < kArmBusCount)
		{
			if (sc.motor >= kArmMotorsPerBus)
			{
				return false;   // 解引用前地址校验 (§12.1-1)
			}
			const MotorStateBits & m = f.bus[sc.bus].motor[sc.motor];
			if (!slotDecodeFeedback(sc, m.cur_pos, m.cur_vel, m.cur_tor, fb.position, fb.speed, fb.tau))
			{
				return false;
			}
			fb.error_raw = m.error;
			fb.state_raw = (static_cast<std::uint32_t>(m.enable ? 1 : 0) << 8) | m.status;
			fb.mode = m.enable ? NodeMode::kRun : NodeMode::kStop;
		}
		else
		{
			if (sc.bus != 3 || sc.motor >= kChassisMotorCount)
			{
				return false;   // 明确允许 bus=3, 拒其余 (§12.1-1)
			}
			const MotorStateChassisBits & m = f.bus_chassis.motor[sc.motor];
			if (!slotDecodeFeedback(sc, m.cur_pos, m.cur_vel, m.cur_tor, fb.position, fb.speed, fb.tau))
			{
				return false;
			}
			fb.error_raw = m.error;
			fb.state_raw = m.status;   // 底盘 16 位 status 原样 (位语义待电控, S0B 挂账)
			fb.mode = NodeMode::kStop;   // 底盘无使能位: 不占位 kRun 宣称已使能 (A批 R4;
			                             // 使能语义 = 总线层模式确认证据, BoardChassisSafety)
		}
	}
	std::memcpy(fbs, staging, n * sizeof(NodeFeedback));
	return true;
}

bool encodePclConfigFrame(std::uint8_t target_bus, const PclParam per_motor[kArmMotorsPerBus],
	std::uint8_t * out, std::size_t cap)
{
	if (out == nullptr || cap < kControlFrameSize || per_motor == nullptr || target_bus >= kArmBusCount)
	{
		return false;
	}
	ControlFrameBits f{};
	f.ts = 0;
	f.id = kControlFrameId;
	for (std::size_t b = 0; b < kArmBusCount; ++b)
	{
		f.bus[b].ctrl_word = 0x00;
	}
	f.bus_chassis.ctrl_word = 0x00;
	// 目标总线整段改写为 _BusPCL 布局 (同 65B, ctrl_word=0x72; 其余总线零化查询形态)
	BusPclBits pcl{};
	pcl.ctrl_word = 0x72;
	for (std::size_t m = 0; m < kArmMotorsPerBus; ++m)
	{
		if (!std::isfinite(per_motor[m].limit_tor) || !std::isfinite(per_motor[m].ki))
		{
			return false;
		}
		// 定标 ×10 (源码 :292-293); 位宽 12/16 位校验后落位
		const double lt = per_motor[m].enable ? per_motor[m].limit_tor * 10.0 : 0.0;
		const double ki = per_motor[m].enable ? per_motor[m].ki * 10.0 : 0.0;
		if (lt < 0.0 || lt > 4095.0 || ki < 0.0 || ki > 65535.0)
		{
			return false;
		}
		pcl.motor[m].enable = per_motor[m].enable ? 1 : 0;
		pcl.motor[m].limit_tor = static_cast<std::uint16_t>(lt);
		pcl.motor[m].ki = static_cast<std::uint16_t>(ki);
	}
	std::memcpy(&f.bus[target_bus], &pcl, sizeof(pcl));
	std::memcpy(out, &f, sizeof(f));
	return true;
}

}  // namespace unistackbot_protocol
