#ifndef UNISTACKBOT_BRINGUP__SUPERVISOR_NODE_HPP_
#define UNISTACKBOT_BRINGUP__SUPERVISOR_NODE_HPP_
/*
 * SupervisorRunner —— 编排层诊断观察窗 (2026-11-02 类化: machine_main 单进程组合消费;
 * 语义零变化, 原 supervisor_node.cpp main 体平移, lambda 捕获 → 成员)。
 * 完整档案见 src/supervisor_node.cpp 头注 (三错误域/worst-of/操作态挂起)。
 */
#include <algorithm>
#include <chrono>
#include <memory>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "ulog/ulog.hpp"

#include "unistackbot_interface/error_codes.hpp"
#include "unistackbot_interface/msg/cartesian_motion_status.hpp"
#include "unistackbot_interface/msg/system_alert.hpp"
#include "unistackbot_sim_control/sim_control_contract.hpp"

namespace unistackbot_bringup
{
using unistackbot_interface::ErrCode;
using unistackbot_interface::msg::CartesianMotionStatus;
using unistackbot_interface::msg::SystemAlert;

inline constexpr std::chrono::milliseconds kPublishPeriod{20};   // 50Hz 心跳
inline constexpr double kCmSilentS = 2.0;    // cm status 静默阈值 (active 后)
inline constexpr double kJsDropS = 1.0;      // /joint_states 断流阈值 (核心反馈)
inline constexpr double kEeDropS = 1.0;      // /ee_state 断流阈值
inline constexpr double kPausedStaleS = 1.0;   // 暂停心跳静默阈值 (@10Hz 流, 10 拍余量)

class SupervisorRunner
{
public:
	SupervisorRunner() : node_(rclcpp::Node::make_shared("supervisor"))
	{
		unistackbot_common::ulog_init_console();   // 幂等 + 引用计数, 首配生效
		cm_last_stamp_ = node_->now();
		js_last_time_ = node_->now();
		ee_last_time_ = node_->now();
		paused_last_time_ = node_->now();

		sub_cm_ = node_->create_subscription<CartesianMotionStatus>(
			"/cartesian_motion_controller/status", 10,
			[this](const CartesianMotionStatus::SharedPtr m)
			{
				cm_last_ = *m;
				cm_seen_ = true;
				// "当前 active" 闩锁随帧翻转 (CM on_deactivate 末帧 INACTIVE 即清, 见 cpp 档案)
				cm_was_active_ = m->mode != CartesianMotionStatus::INACTIVE;
				cm_last_stamp_ = node_->now();
			});
		sub_js_ = node_->create_subscription<sensor_msgs::msg::JointState>(
			"/joint_states", 10, [this](const sensor_msgs::msg::JointState::SharedPtr)
			{
				js_last_time_ = node_->now();
				js_seen_ = true;
			});
		sub_ee_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
			"/ee_state", 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr)
			{
				ee_last_time_ = node_->now();
				ee_seen_ = true;
			});
		alerts_ = node_->create_publisher<SystemAlert>("/supervisor/alerts", 10);
		// 操作态输入: 暂停心跳 (契约住 sim_control; mock 缺席=默认运行)
		paused_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
			unistackbot_sim_control::kPausedTopic, 10,
			[this](const std_msgs::msg::Bool::SharedPtr m)
			{
				paused_value_ = m->data;
				paused_seen_ = true;
				paused_last_time_ = node_->now();
			});
		timer_ = node_->create_wall_timer(kPublishPeriod, [this]() { publish(); });
		ULOG_INFO("supervisor 就绪: 监控 cm/joint_states/ee_state → /supervisor/alerts "
			"@50Hz (SystemAlert 单板: DEVICE/BUS 真机批次接入, SYSTEM=cm/js/ee)");
	}

	[[nodiscard]] rclcpp::Node::SharedPtr node() const { return node_; }

private:
	void publish()
	{
		const auto now = node_->now();
		SystemAlert msg;
		msg.header.stamp = now;

		// 操作态挂起: 暂停心跳有效 = 故意停 —— 静默类裁决整体挂起, state=PAUSED
		const bool paused = paused_seen_ && paused_value_ &&
			(now - paused_last_time_).seconds() <= kPausedStaleS;
		if (paused)
		{
			was_paused_ = true;
			const uint64_t frozen[3] = {cm_count_, js_count_, ee_count_};
			const char * const loc[3] = {"cm", "joint_states", "ee_state"};
			for (int i = 0; i < 3; ++i)
			{
				msg.system_locations.emplace_back(loc[i]);
				msg.system_codes.push_back(static_cast<uint16_t>(ErrCode::NONE));
				msg.system_counts.push_back(frozen[i]);
			}
			msg.state = SystemAlert::STATE_PAUSED;
			alerts_->publish(msg);
			return;
		}

		// 暂停→运行沿: 三源时基重锚 (恢复瞬间首帧未到时不闪假断流)
		if (was_paused_)
		{
			was_paused_ = false;
			cm_last_stamp_ = now;
			js_last_time_ = now;
			ee_last_time_ = now;
		}

		uint8_t worst = 0;   // worst-of severity: 0=无 1=DEGRADED 3=FAULT
		const auto pushSystem = [&](const char * loc, ErrCode code, uint64_t & count)
		{
			msg.system_locations.emplace_back(loc);
			msg.system_codes.push_back(static_cast<uint16_t>(code));
			if (code != ErrCode::NONE) {++count;}
			msg.system_counts.push_back(count);
			worst = std::max(worst, unistackbot_interface::err_code_severity(code));
		};

		ErrCode cm_code = ErrCode::NONE;
		if (cm_seen_ && cm_was_active_ && (now - cm_last_stamp_).seconds() > kCmSilentS)
		{
			cm_code = ErrCode::CM_SILENT;
		}
		else if (cm_last_.mode == CartesianMotionStatus::DEGRADED)
		{
			cm_code = ErrCode::CM_DEGRADED;
		}
		pushSystem("cm", cm_code, cm_count_);

		ErrCode js_code = ErrCode::NONE;
		if (js_seen_ && (now - js_last_time_).seconds() > kJsDropS)
		{
			js_code = ErrCode::JS_DROPOUT;
		}
		pushSystem("joint_states", js_code, js_count_);

		ErrCode ee_code = ErrCode::NONE;
		if (ee_seen_ && (now - ee_last_time_).seconds() > kEeDropS)
		{
			ee_code = ErrCode::EE_DROPOUT;
		}
		pushSystem("ee_state", ee_code, ee_count_);

		if (!js_seen_)
		{
			msg.state = SystemAlert::STATE_UNKNOWN;
		}
		else if (worst >= 3)
		{
			msg.state = SystemAlert::STATE_FAULT;
		}
		else if (worst >= 1)
		{
			msg.state = SystemAlert::STATE_DEGRADED;
		}
		else
		{
			msg.state = SystemAlert::STATE_OK;
		}

		alerts_->publish(msg);
	}

	rclcpp::Node::SharedPtr node_;
	CartesianMotionStatus cm_last_;
	bool cm_seen_{false};
	bool cm_was_active_{false};
	rclcpp::Time cm_last_stamp_;
	rclcpp::Time js_last_time_;
	bool js_seen_{false};
	rclcpp::Time ee_last_time_;
	bool ee_seen_{false};
	uint64_t cm_count_{0}, js_count_{0}, ee_count_{0};
	bool paused_value_{false};
	bool paused_seen_{false};
	rclcpp::Time paused_last_time_;
	bool was_paused_{false};
	rclcpp::Subscription<CartesianMotionStatus>::SharedPtr sub_cm_;
	rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js_;
	rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_ee_;
	rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr paused_sub_;
	rclcpp::Publisher<SystemAlert>::SharedPtr alerts_;
	rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace unistackbot_bringup

#endif  // UNISTACKBOT_BRINGUP__SUPERVISOR_NODE_HPP_
