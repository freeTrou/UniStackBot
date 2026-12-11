/*
 * hal_reference_67a0a0c —— 原 HAL 转换参考 (冻结 SHA 逐字提取; 对拍单一事实源)
 *
 * 来源: mos_hal2.0 @ 67a0a0cd01693a5802efb99504bc71e88b19a66c src/socket_node.cpp
 *   TX :396-410 (bus4 分支) / :451-457 (PCL 分支)
 *   RX :484-505 (bus4 分支) / :522-525 (臂分支)
 *
 * 纪律 (执行单 §11.6 / §12.2):
 *   - 表达式**逐字照抄** (变量名可改, 运算序/字面量/类型不动)——这是"冻结原HAL实现
 *     取得逐字节输出"的载体, 任何"顺手修正"都会让对拍退化为同源互证;
 *   - 不引入 FakeBoard / 本仓 codec 任何代码;
 *   - HAL 越界转换 (int16 超范围) 在 C++ 是 UB——参考函数只在输入范围内调用,
 *     超范围用例由被测方断言"明确拒绝", 不复刻 UB。
 */
#ifndef HAL_REFERENCE_67A0A0C_HPP_
#define HAL_REFERENCE_67A0A0C_HPP_

#include <cstdint>
#define _USE_MATH_DEFINES
#include <cmath>

namespace hal_ref
{

// ── TX: 臂总线 PCL 分支 (源码 :451-457; kp/kd 为 yaml 原值) ──
struct TxCmd
{
	std::int16_t tar_pos;
	std::int16_t tar_vel;
	std::int16_t tar_tor;
	std::uint16_t kp;
	std::uint16_t kd_ki;
};

inline TxCmd tx_arm_pcl(double pos, double vel, double tor, double direction, float kp_yaml, float kd_yaml)
{
	TxCmd c;
	c.tar_pos = int16_t(pos / 0.0004 * 2 * direction) >> 1;
	c.tar_vel = int16_t(vel / 0.001 * 2 * direction) >> 1;
	c.tar_tor = int16_t(tor / 0.2 * 16 * direction) >> 4;
	c.kp = static_cast<std::uint16_t>(kp_yaml / 0.5);
	c.kd_ki = static_cast<std::uint16_t>(kd_yaml / 0.05);
	return c;
}

// ── TX: bus4 分支 (源码 :396-410; motor<8 轮系 / motor 8 升降 / motor 9 零占位) ──
inline TxCmd tx_chassis(int motor_index, double pos, double vel, double direction)
{
	TxCmd c{};
	if (motor_index == 8)
	{
		c.tar_pos = int16_t(pos / 0.00004 * 2 * direction) >> 1;
		c.tar_vel = int16_t(vel / 0.0001 * 2 * direction) >> 1;
	}
	else if (motor_index < 8)
	{
		c.tar_pos = int16_t(pos / 0.0002 * 2 * direction) >> 1;
		c.tar_vel = int16_t(vel / 0.003 * 2 * direction) >> 1;
	}
	else
	{
		c.tar_pos = int16_t(0) >> 1;
		c.tar_vel = int16_t(0) >> 1;
	}
	return c;
}

// ── RX: 臂总线分支 (源码 :522-525; <<1/2 与 <<4/16 为 15/12 位字段原值恢复) ──
inline void rx_arm(std::int16_t cur_pos, std::int16_t cur_vel, std::int16_t cur_tor, double direction,
	double & pos, double & vel, double & tor)
{
	pos = (cur_pos << 1) / 2 * 0.0004 * direction;
	vel = (cur_vel << 1) / 2 * 0.001 * direction;
	tor = (cur_tor << 4) / 16 * 0.2 * direction;
}

// ── RX: bus4 分支 (源码 :484-505) ──
inline void rx_chassis(int motor_index, std::int32_t cur_pos, std::int32_t cur_vel, std::int16_t cur_tor,
	double direction, double & pos, double & vel, double & tor)
{
	if (motor_index == 8)
	{
		pos = (cur_pos * 10.0 / 1000.0 / 65536.0) * (-1.0) + 0.5f;
		vel = cur_vel * 10.0 / 1000.0 / (4096 * 256);
		tor = cur_tor * direction;
	}
	else if (motor_index < 4)   // 0-3 速度电机
	{
		if (motor_index == 0 || motor_index == 3)
		{
			pos = cur_pos * 2.0 * M_PI * direction / (65536.0 * 10.0) * (-1);
			vel = (cur_vel) * (2.0 * M_PI) / 65536.0 / 10.0 / 512.0 * 1875.0 / 60.0 * direction * (-1);
			tor = cur_tor * direction * (-1);
		}
		else
		{
			pos = cur_pos * 2.0 * M_PI * direction / (65536.0 * 10.0);
			vel = (cur_vel) * (2.0 * M_PI) / 65536.0 / 10.0 / 512.0 * 1875.0 / 60.0 * direction;
			tor = cur_tor * direction;
		}
	}
	else if (3 < motor_index && motor_index < 8)   // 4-7 位置电机 (转向)
	{
		pos = cur_pos * 2.0 * M_PI * direction / (65536.0 * 9.0);
		vel = (cur_vel) * (2.0 * M_PI) / 65536.0 / 9.0 / 512.0 * 1875.0 / 60.0 * direction;
		tor = cur_tor * direction;
	}
	else
	{
		pos = 0.0;
		vel = 0.0;
		tor = 0.0;
	}
}

}   // namespace hal_ref
#endif   // HAL_REFERENCE_67A0A0C_HPP_
