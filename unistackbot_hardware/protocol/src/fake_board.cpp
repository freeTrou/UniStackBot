#include "unistackbot_protocol/fake_board.hpp"

namespace unistackbot_protocol
{

ResponseFrameBits FakeBoard::process(const ControlFrameBits & cmd)
{
	ResponseFrameBits rsp{};
	rsp.ts = cmd.ts;   // ts 回显 (HAL 侧按序号对账)
	rsp.id = response_id_;   // V2: 运行回包 id = 0x02 (capture 真板实录; encodeResponse 的 0x01 落章会被覆写, V1 测试无感)

	// 臂/头 (bus[0..2]): 命令回声 —— tar→cur, 模式/使能/心跳如实回;
	// status = 总线 ctrl_word 回显 (0x72 补充字帧/模式字帧/运行帧 → 主站模式确认扫描消费)
	for (size_t b = 0; b < kArmBusCount; ++b)
	{
		rsp.bus[b] = {};
		for (size_t m = 0; m < kArmMotorsPerBus; ++m)
		{
			const MotorCmdBits & c = cmd.bus[b].motor[m];
			MotorStateBits & s = rsp.bus[b].motor[m];
			s.status = catastrophe_ ? kCtrlWordCatastrophe : cmd.bus[b].ctrl_word;
			s.enable = c.enable;
			s.heart_beat = 1;
			s.error = 0;
			s.temp = 25;
			s.cur_tor = c.tar_tor;
			s.cur_vel = c.tar_vel;
			s.cur_pos = c.tar_pos;
		}
	}

	// 底盘: 实录 golden 假数据规则 (与 fake_motor.py 逐字段一致; Response 底盘段无 ctrl_word);
	// status: 配置了总线字则回显 (V2 模式确认路径), 零化/查询帧保持 golden 的 3 (V1 兼容)
	rsp.bus_chassis = {};
	for (size_t i = 0; i < kChassisMotorCount; ++i)
	{
		MotorStateChassisBits & s = rsp.bus_chassis.motor[i];
		s.cur_vel = static_cast<int32_t>(1000 + i);
		s.cur_pos = static_cast<int32_t>(5000 + static_cast<int>(i) * 100);
		s.cur_tor = static_cast<int16_t>(i);
		s.status = catastrophe_
			? kCtrlWordCatastrophe
			: (cmd.bus_chassis.ctrl_word != 0x00 ? cmd.bus_chassis.ctrl_word : kCtrlWordPdMit);
		s.error = 0;
	}

	++frames_;
	return rsp;
}

}  // namespace unistackbot_protocol
