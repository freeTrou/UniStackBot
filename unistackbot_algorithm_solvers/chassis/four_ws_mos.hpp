#ifndef UNISTACKBOT_ALGORITHM__FOUR_WS_MOS_HPP_
#define UNISTACKBOT_ALGORITHM__FOUR_WS_MOS_HPP_
#ifdef UNISTACKBOT_HAS_MOS_CHASSIS

/*
 * FourWsMos —— ChassisSolver 契约的参考实现 (2026-11-03, 接缝 A 用户裁决):
 * mos chassis_controller 的 FourWheelSteeringController 整件重宿主。
 *
 * 来源: git.lumosbot.tech/lumosbot/mos/sdk/navigation/chassis_controller @unistackbot
 * 数学与行为零改动 (速度规划/状态机/选支迟滞/减速锁存/防滑/motion profiles 全保留);
 * 本层只做三件事: pimpl 装配 + ctor throw 翻译 + 轮序排列。
 *
 * 轮序排列: 契约 = 轮位序 [FR, FL, RL, RR]; mos 内部同序 (yaml wheel_positions
 * 首项 [+x, -y] = FR 实证) —— 当前恒等映射, 排列表留作轮位序 ≠ 内部序的实现扩位。
 *
 * 编译哨兵: 无 UNISTACKBOT_HAS_MOS_CHASSIS (MOS_DEPS 无 chassis 产物) 时本头
 * 退化为空 (编译哨兵只验证语法, 不链符号) —— 主仓纯仓内编译零依赖。
 */

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "chassis_controller/four_wheel_steering_controller.h"
#include "chassis_controller/four_wheel_steering_types.h"

#include "chassis/chassis_solver.hpp"

namespace unistackbot_algorithm
{

class FourWsMos : public ChassisSolver
{
public:
	[[nodiscard]] bool init(const ChassisConfig & config, std::string & why) override
	{
		// 形态选拣 (契约 3): mos 四舵轮焊死
		if (config.steering_joints.size() != 4 || config.drive_joints.size() != 4)
		{
			why = "four_ws_mos 为四舵轮实现, steering/drive 各须恰 4 (当前 " +
				std::to_string(config.steering_joints.size()) + "/" + std::to_string(config.drive_joints.size()) + ")";
			return false;
		}
		if (config.vendor_config_path.empty())
		{
			why = "four_ws_mos 必需 vendor_config_path (mos 部署 yaml, 含几何/限幅/参数组)";
			return false;
		}
		YAML::Node root;
		try
		{
			root = YAML::LoadFile(config.vendor_config_path);
		}
		catch (const std::exception & e)
		{
			why = std::string("vendor 配置读失败: ") + e.what();
			return false;
		}
		if (!root["four_wheel_steering_controller"])
		{
			why = "vendor 配置缺 'four_wheel_steering_controller' 节: " + config.vendor_config_path;
			return false;
		}
		try
		{
			// mos ctor 自查 'four_wheel_steering_controller' 子键 (loadConfig 契约 = 传根节点);
			// 配置错 throw runtime_error (适配层翻译为失败返回, 异常不进控制链)
			impl_ = std::make_unique<core::FourWheelSteeringController>(root);
		}
		catch (const std::exception & e)
		{
			why = std::string("mos FourWheelSteeringController 构造失败: ") + e.what();
			return false;
		}
		// 认领清单: 转向 position ×4 ++ 驱动 velocity ×4 (契约声明序)
		specs_.clear();
		for (const auto & j : config.steering_joints)
		{
			specs_.push_back(BaseActuatorSpec{j, BaseActuatorType::Position});
		}
		for (const auto & j : config.drive_joints)
		{
			specs_.push_back(BaseActuatorSpec{j, BaseActuatorType::Velocity});
		}
		ready_ = true;
		return true;
	}

	[[nodiscard]] const std::vector<BaseActuatorSpec> & specs() const override { return specs_; }
	[[nodiscard]] bool holonomic() const override { return true; }   // 4WS 全向 (vy 有效)

	[[nodiscard]] bool cycle(const ChassisCommand & cmd, const std::vector<double> & steering_meas,
		double dt_s, ChassisCycleOutput & out) override
	{
		if (!ready_ || steering_meas.size() != 4 || !(dt_s > 0.0))
		{
			return false;
		}
		core::FourWheelSteeringInput in{};
		in.vx_m_s = cmd.vx;
		in.vy_m_s = cmd.vy;
		in.wz_rad_s = cmd.wz;
		in.dt_s = dt_s;
		for (int i = 0; i < 4; ++i)
		{
			in.current_steering_angles_rad[static_cast<size_t>(i)] = steering_meas[static_cast<size_t>(i)];
		}
		in.fault = cmd.fault;
		in.soft_estop = cmd.soft_estop;
		in.clear_estop = cmd.clear_estop;

		const core::FourWheelSteeringOutput r = impl_->update(in);

		out.steering_targets.clear();
		out.drive_targets.clear();
		for (const auto & w : r.wheels)
		{
			out.steering_targets.push_back(w.steering_angle_rad);
			out.drive_targets.push_back(w.drive_velocity_rad_s);
		}
		out.stopped = r.status.stopped;
		out.steer_aligned = r.status.steer_aligned;
		out.command_active = r.status.command_active;
		out.smoothed_vx = r.status.smoothed_vx_m_s;
		out.smoothed_vy = r.status.smoothed_vy_m_s;
		out.smoothed_wz = r.status.smoothed_wz_rad_s;
		return true;
	}

	[[nodiscard]] bool estimateTwist(const std::vector<double> & steering_meas,
		const std::vector<double> & drive_meas, double dt_s, BodyTwist & out) override
	{
		if (!ready_ || steering_meas.size() != 4 || drive_meas.size() != 4 || !(dt_s > 0.0))
		{
			return false;
		}
		core::FourWheelSteeringMeasurement m{};
		for (int i = 0; i < 4; ++i)
		{
			m.steering_angles_rad[static_cast<size_t>(i)] = steering_meas[static_cast<size_t>(i)];
			m.drive_velocities_rad_s[static_cast<size_t>(i)] = drive_meas[static_cast<size_t>(i)];
			m.wheel_valid[static_cast<size_t>(i)] = true;
		}
		impl_->updateWheelFeedback(m, dt_s);
		core::FourWheelTwistEstimate est;
		if (!impl_->getWheelFeedback(est) || !est.valid)
		{
			return false;   // 本拍无有效估计 (契约: out 不动)
		}
		out.vx = est.vx_m_s;
		out.vy = est.vy_m_s;
		out.wz = est.wz_rad_s;
		return true;
	}

private:
	std::unique_ptr<core::FourWheelSteeringController> impl_;
	std::vector<BaseActuatorSpec> specs_;
	bool ready_{false};
};

}  // namespace unistackbot_algorithm

#endif  // UNISTACKBOT_HAS_MOS_CHASSIS
#endif  // UNISTACKBOT_ALGORITHM__FOUR_WS_MOS_HPP_
