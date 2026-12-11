#ifndef UNISTACKBOT_ALGORITHM__CHASSIS__CHASSIS_SOLVER_HPP_
#define UNISTACKBOT_ALGORITHM__CHASSIS__CHASSIS_SOLVER_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "base_kinematics/base_kinematics.hpp"   // BodyTwist / BaseActuatorSpec / BaseActuatorType

namespace unistackbot_algorithm
{
/*
 * ChassisSolver —— 底盘解算器契约 v0.1 (2026-11-03, 接缝 A 用户裁决)
 *
 * 与 BaseKinematics 的分工 (为什么是第二张契约而不是扩展第一张):
 *   BaseKinematics = **无状态映射** (twist↔轮端, 配置期工厂装配, 控制器自带整形);
 *   ChassisSolver = **有状态周期控制器** (pluginlib 装载, 整件重宿主真机验证过的
 *   底盘行为: 速度规划/状态机/选支迟滞/减速锁存/防滑)。控制器内建 VelocityStream
 *   在本路径**旁路**——插件自带速度规划, 两套规划器会打架 (2026-11-03 裁决 A)。
 *
 * 调用域 = **RT 控制环** (与 BaseKinematics 同域, WB 的 worker 域不同): 实现须
 * RT 合规——cycle/estimateTwist 零分配零锁 (mos 参考实现唯一注记: 反馈滤波通道
 * 有同线程无竞争 mutex, ~20ns 无系统调用, 可接受)。
 *
 * 契约条款:
 * 1. 失败不改 out (init 失败 = 拒启; cycle 返回 false = out 不动, 调用方保持最后命令);
 * 2. 数组序 = 声明序——steering_joints/drive_joints 的 yaml 声明序是一切数组序
 *    (**轮位序约定: [FR, FL, RL, RR]**, 车头朝 x、y 朝左、右手系; 与 ros2_control
 *    接口认领序一致——适配层负责实现内部序与轮位序的排列);
 * 3. 形态选拒不代选: 轮数/几何与实现假设不符 = init 拒;
 * 4. 断流语义归壳 (调用方喂零速命令, 插件的速度规划自然减速停车——与臂域保持、
 *    底盘零速的安全语义不对称是既定裁决);
 * 5. 急停面 (fault/soft_estop/clear_estop) 是直通线——语义归实现的状态机, 壳只翻译。
 */

// 装配配置 (yaml → 控制器 → 此处)
struct ChassisConfig
{
	std::string vendor_config_path;             // 部署资产路径 (实现私有: 几何/限幅/参数组)。必需而空 = init 拒
	std::vector<std::string> steering_joints;   // 转向关节名 ×N, 轮位序 (见条款 2)
	std::vector<std::string> drive_joints;      // 驱动轮关节名 ×N, 轮位序
};

// 每周期命令 (壳翻译 /cmd_vel + 急停通道而来)
struct ChassisCommand
{
	double vx{0.0};             // m/s, 前进为正 (REP-103 车体系)
	double vy{0.0};             // m/s, 向左为正
	double wz{0.0};             // rad/s, 逆时针为正
	bool fault{false};          // 外部故障请求 (锁存, 实现语义)
	bool soft_estop{false};     // 外部软急停请求 (锁存)
	bool clear_estop{false};    // 请求清除软急停 (无故障锁存时生效)
};

// 每周期输出 (诊断遥测 = 诚实拒绝面)
struct ChassisCycleOutput
{
	std::vector<double> steering_targets;   // rad (steering_joints 序)
	std::vector<double> drive_targets;      // rad/s (drive_joints 序)
	bool stopped{true};                     // 状态机自认已停
	bool steer_aligned{true};               // 舵角已对齐 (可驱动)
	bool command_active{false};             // 有有效运动命令
	double smoothed_vx{0.0};                // 规划器平滑后的车体速度 (遥测)
	double smoothed_vy{0.0};
	double smoothed_wz{0.0};
};

class ChassisSolver
{
public:
	virtual ~ChassisSolver() = default;

	// 配置期装配: 校验轮数/vendor 资产/几何合法性; 失败给人话原因 (throw 在适配层翻译)
	[[nodiscard]] virtual bool init(const ChassisConfig & config, std::string & why) = 0;

	// 接口认领清单 (init 成功后有效; 序 = steering_joints ++ drive_joints:
	// 转向 = position, 驱动 = velocity —— 与控制器 command/state 接口声明序一致)
	[[nodiscard]] virtual const std::vector<BaseActuatorSpec> & specs() const = 0;

	// 全向能力声明 (4WS = true; 壳据此决定 vy 钳零与否 —— 形态知识归插件)
	[[nodiscard]] virtual bool holonomic() const = 0;

	// 周期解算 (RT 环): cmd + 实测舵角(steering_joints 序) + dt → 轮端目标。
	// steering_meas 预尺寸化 = steering_joints.size(); out 向量实现内写 (复用容量零分配)。
	[[nodiscard]] virtual bool cycle(const ChassisCommand & cmd, const std::vector<double> & steering_meas,
		double dt_s, ChassisCycleOutput & out) = 0;

	// odom 真值: 反馈正解 + 滤波 (RT 环, 每反馈周期调用; 与 cycle 独立互不干扰)。
	// 返回 false = 本拍无有效估计 (out 保持零), 调用方积分跳过本拍。
	[[nodiscard]] virtual bool estimateTwist(const std::vector<double> & steering_meas,
		const std::vector<double> & drive_meas, double dt_s, BodyTwist & out) = 0;
};

}  // namespace unistackbot_algorithm

#endif  // UNISTACKBOT_ALGORITHM__CHASSIS__CHASSIS_SOLVER_HPP_
