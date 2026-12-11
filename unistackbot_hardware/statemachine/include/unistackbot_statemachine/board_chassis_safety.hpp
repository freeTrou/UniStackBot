#ifndef UNISTACKBOT_STATEMACHINE__BOARD_CHASSIS_SAFETY_HPP_
#define UNISTACKBOT_STATEMACHINE__BOARD_CHASSIS_SAFETY_HPP_

#include "unistackbot_protocol/protocol_core.hpp"
#include "unistackbot_statemachine/node_safety.hpp"

// BoardChassisSafety —— UDP 电控板 bus4 (底盘/升降) 节点安全机 (2026-11-04 A批 R4)。
//
// 能力事实 (MotorStateChassisBits, S0B): bus4 反馈**无使能位** (16 位 status 原样;
// 使能只在主机→板 Control 帧内, 板不回显)——与臂总线 (MotorStateBits.enable 打包
// state_raw bit8) 是两种反馈能力, 不得共用一个状态解释。
//
// 映射规则 (诚实语义, 不捏造使能位):
//   error_raw != 0          → kFault (父类粘性, 清故障走复位事务握手)
//   status 低字节 == 0x7E   → kFault (板灾难位, 同 BoardSafety)
//   timeout_triggered       → kUnknown (信念撤销)
//   其余                     → kReady (设备活着无故障; **永不 kEnabled**——无使能反馈)
//
// 使能语义归**模式确认证据** (总线层): bus4 节点的运动授权 = 该总线模式字已确认
// (回包 status==word 握手) + 本机非 FAULT/kUnknown。本机 enable_command 仍提供
// 锚定形态 (kRun + 实测位), enable 意图在干净帧到达时消费 (best-available 确认)。
//
// 停止形态: bus4 无臂侧 PCL 位置保持证据 (丝杆自锁/板侧行为待现场) ——
// disable/safety_stop/idle 统一 kStop 零占位 (通信看门狗由帧节拍维持)。
//
// 工厂注册 key "udp_board_chassis" (与协议工厂分立; RobotSystem 按 slot kind 选用)。
namespace unistackbot_statemachine
{

class BoardChassisSafety final : public NodeSafety
{
public:
	void update(const unistackbot_protocol::NodeFeedback & fb) override;
	[[nodiscard]] unistackbot_protocol::NodeCommand enable_command() const override;
	[[nodiscard]] unistackbot_protocol::NodeCommand disable_command() const override;
	[[nodiscard]] unistackbot_protocol::NodeCommand safety_stop_command() const override;
	[[nodiscard]] unistackbot_protocol::NodeCommand idle_command() const override;
};

}  // namespace unistackbot_statemachine
#endif  // UNISTACKBOT_STATEMACHINE__BOARD_CHASSIS_SAFETY_HPP_
