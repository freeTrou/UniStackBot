#include "unistackbot_statemachine/board_safety.hpp"

#include "unistackbot_protocol/board_protocol.hpp"

namespace unistackbot_statemachine
{

void BoardSafety::update(const unistackbot_protocol::NodeFeedback & fb)
{
	last_fb_ = fb;
	// 板侧灾难性故障 (mos 实码吸收, 2026-11-02): status=0x7E 是板声明灾难的一等信号
	// (mos_sdk 用位置哨兵检测同源事件; 我们的解码口径下哨兵与真零位不可分, 不引入)。
	// → kFault 粘性 + 清故障握手 (Reset 拍) 离开, 上层经 state()/snapshot 可见。
	if ((fb.state_raw & 0xFFu) == unistackbot_protocol::kCtrlWordCatastrophe || fb.error_raw != 0u)
	{
		state_ = NeutralState::kFault;
		return;
	}
	// FAULT 粘性: 干净帧不离 FAULT, 唯一出口 = confirm_fault_cleared 握手 (request →
	// Reset 拍 → error 持续 0 → confirm)。此前实现每帧重算令粘性形同虚设 (单测盲区)。
	if (state_ == NeutralState::kFault)
	{
		return;
	}
	if (fb.timeout_triggered)
	{
		state_ = NeutralState::kUnknown;
		return;
	}
	state_ = (fb.state_raw & 0x100u) != 0u ? NeutralState::kEnabled : NeutralState::kReady;
}

unistackbot_protocol::NodeCommand BoardSafety::enable_command() const
{
	unistackbot_protocol::NodeCommand cmd;
	cmd.mode = unistackbot_protocol::NodeMode::kRun;
	cmd.watchdog_enable = true;
	cmd.position = last_fb_.position;   // 锚定实测位 (先例: 使能不产生运动)
	return cmd;
}

unistackbot_protocol::NodeCommand BoardSafety::disable_command() const
{
	unistackbot_protocol::NodeCommand cmd;
	cmd.mode = unistackbot_protocol::NodeMode::kStop;
	return cmd;
}

unistackbot_protocol::NodeCommand BoardSafety::safety_stop_command() const
{
	return disable_command();
}

unistackbot_protocol::NodeCommand BoardSafety::idle_command() const
{
	return disable_command();
}

}  // namespace unistackbot_statemachine
