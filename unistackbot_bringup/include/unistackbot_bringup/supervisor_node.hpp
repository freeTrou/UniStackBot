#ifndef UNISTACKBOT_BRINGUP__SUPERVISOR_NODE_HPP_
#define UNISTACKBOT_BRINGUP__SUPERVISOR_NODE_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "ulog/ulog.hpp"
#include "unistackbot_interface/error_codes.hpp"
#include "unistackbot_interface/msg/cartesian_motion_status.hpp"
#include "unistackbot_interface/msg/control_state.hpp"
#include "unistackbot_interface/msg/system_alert.hpp"
#include "unistackbot_sim_control/sim_control_contract.hpp"
#include "unistackbot_statemachine/neutral_state.hpp"

namespace unistackbot_bringup
{
using unistackbot_interface::ErrCode;
using unistackbot_interface::msg::CartesianMotionStatus;
using unistackbot_interface::msg::ControlState;
using unistackbot_interface::msg::SystemAlert;

class SupervisorRunner
{
	using Dynamic = control_msgs::msg::DynamicJointState;
	// Wall timer and monotonic receipt times keep silence detectable if /clock stalls.
	using Clock = std::chrono::steady_clock;
	struct Source
	{
		Clock::time_point last{};
		bool seen{false};
		void touch() { last = Clock::now(); seen = true; }
		bool silent(Clock::time_point now, double seconds) const
		{
			return seen && std::chrono::duration<double>(now - last).count() > seconds;
		}
	};
	struct Host
	{
		Source source;
		ControlState::ConstSharedPtr frame;
		rclcpp::Subscription<ControlState>::SharedPtr subscription;
	};

public:
	SupervisorRunner() : node_(rclcpp::Node::make_shared("supervisor"))
	{
		unistackbot_common::ulog_init_console();
		host_timeout_ = positive("host_silent_timeout_s", 1.0);
		js_timeout_ = positive("js_dropout_timeout_s", 1.0);
		const double hz = positive("publish_hz", 50.0);
		const double period_ns = 1e9 / hz;
		if (period_ns < 1 || period_ns >= 9.22e18) throw std::invalid_argument("invalid publish_hz");

		names_ = node_->declare_parameter<std::vector<std::string>>("hosts", std::vector<std::string>{});
		const auto qos = rclcpp::QoS(1).reliable();
		for (const auto & name : names_) {
			if (name.empty() || !hosts_.try_emplace(name).second)
				throw std::invalid_argument("hosts must contain unique non-empty names");
			auto & host = hosts_.at(name);
			host.subscription = node_->create_subscription<ControlState>("/" + name + "/state", qos,
				[&host](ControlState::ConstSharedPtr frame) {
					host.frame = frame;
					host.source.touch();
				});
		}
		if (!names_.empty()) {
			sub_dynamic_ = node_->create_subscription<Dynamic>("/dynamic_joint_states", qos,
				[this](Dynamic::ConstSharedPtr frame) { updateBuses(*frame); });
		}
		sub_cm_ = node_->create_subscription<CartesianMotionStatus>(
			"/cartesian_motion_controller/status", 10, [this](CartesianMotionStatus::ConstSharedPtr m) {
				cm_mode_ = m->mode;
				cm_.touch();
			});
		sub_js_ = node_->create_subscription<sensor_msgs::msg::JointState>(
			"/joint_states", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr) { js_.touch(); });
		sub_ee_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
			"/ee_state", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr) { ee_.touch(); });
		paused_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
			unistackbot_sim_control::kPausedTopic, 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
				paused_value_ = m->data;
				pause_.touch();
			});
		alerts_ = node_->create_publisher<SystemAlert>("/supervisor/alerts", 10);
		timer_ = node_->create_wall_timer(std::chrono::nanoseconds(static_cast<int64_t>(period_ns)),
			[this]() { publish(); });
		ULOG_INFO("supervisor: %zu hosts, /supervisor/alerts @ %.2f Hz", names_.size(), hz);
	}

	[[nodiscard]] rclcpp::Node::SharedPtr node() const { return node_; }

private:
	double positive(const char * name, double fallback)
	{
		const double value = node_->declare_parameter<double>(name, fallback);
		if (!std::isfinite(value) || value <= 0) throw std::invalid_argument(name);
		return value;
	}

	void updateBuses(const Dynamic & frame)
	{
		using unistackbot_statemachine::NeutralState;
		buses_.clear();
		for (std::size_t i = 0; i < std::min(frame.joint_names.size(), frame.interface_values.size()); ++i) {
			const auto & row = frame.interface_values[i];
			for (std::size_t j = 0; j < std::min(row.interface_names.size(), row.values.size()); ++j) {
				if (row.interface_names[j] != "bus_state") continue;
				const auto & name = frame.joint_names[i];
				const double value = row.values[j];
				if (value == static_cast<double>(NeutralState::kReady) ||
					value == static_cast<double>(NeutralState::kEnabled)) ready_.insert(name);
				ErrCode code = ErrCode::NONE;
				if (value == static_cast<double>(NeutralState::kFault)) code = ErrCode::BUS_LINK_DOWN;
				else if (value == static_cast<double>(NeutralState::kUnknown) && ready_.count(name))
					code = ErrCode::BUS_TIMEOUT;
				buses_[name] = code;
			}
		}
	}

	ErrCode hostCode(const Host & host, Clock::time_point now) const
	{
		// Standby also receives broadcast stops. Its latch applies as soon as it takes ownership.
		if (!host.frame || !host.frame->anchored) return ErrCode::NONE;
		const auto & s = *host.frame;
		if (host.source.silent(now, host_timeout_)) return ErrCode::HOST_SILENT;
		if (s.protection_reason == "emergency_stop_active" || s.protection_reason == "emergency_stop_latched")
			return ErrCode::HOST_ESTOP;
		if (s.controller_state == 4) return ErrCode::HOST_FAULT;
		return s.protection_latched ? ErrCode::HOST_PROTECTION : ErrCode::NONE;
	}

	void publish()
	{
		const auto now = Clock::now();
		SystemAlert msg;
		msg.header.stamp = node_->now();
		const bool paused = paused_value_ && !pause_.silent(now, 1.0);
		if (was_paused_ && !paused) {
			cm_.last = js_.last = ee_.last = now;
			for (auto & entry : hosts_) entry.second.source.last = now;
		}
		was_paused_ = paused;

		uint8_t worst = 0;
		const auto append = [&](auto & locations, auto & codes, auto & counts,
			const std::string & name, ErrCode code, uint64_t & count) {
			if (paused) code = ErrCode::NONE;
			if (code != ErrCode::NONE) ++count;
			locations.push_back(name);
			codes.push_back(static_cast<uint16_t>(code));
			counts.push_back(count);
			worst = std::max(worst, unistackbot_interface::err_code_severity(code));
		};
		const auto system = [&](const std::string & name, ErrCode code) {
			append(msg.system_locations, msg.system_codes, msg.system_counts, name, code, system_counts_[name]);
		};
		if (names_.empty() || cm_.seen) {
			ErrCode code = ErrCode::NONE;
			if (cm_mode_ != CartesianMotionStatus::INACTIVE && cm_.silent(now, 2.0)) code = ErrCode::CM_SILENT;
			else if (cm_mode_ == CartesianMotionStatus::DEGRADED) code = ErrCode::CM_DEGRADED;
			system("cm", code);
		}
		system("joint_states", js_.silent(now, js_timeout_) ? ErrCode::JS_DROPOUT : ErrCode::NONE);
		if (names_.empty() || ee_.seen)
			system("ee_state", ee_.silent(now, 1.0) ? ErrCode::EE_DROPOUT : ErrCode::NONE);

		bool seen = js_.seen;
		std::map<std::string, bool> devices;
		auto buses = buses_;
		for (const auto & name : names_) {
			const auto & host = hosts_.at(name);
			system(name, hostCode(host, now));
			seen |= host.source.seen;
			if (!host.frame || !host.frame->anchored) continue;
			const auto & frame = *host.frame;
			bool all_invalid = !frame.observation_names.empty() &&
				frame.observation_names.size() == frame.observation_valid.size();
			for (std::size_t i = 0; i < frame.observation_names.size(); ++i) {
				const bool valid = i < frame.observation_valid.size() && frame.observation_valid[i];
				devices.try_emplace(frame.observation_names[i], true).first->second &= valid;
				all_invalid &= !valid;
			}
			if (buses_.empty() && all_invalid) buses[name + ":bus"] = ErrCode::BUS_TIMEOUT;
		}
		for (const auto & [name, valid] : devices)
			append(msg.device_locations, msg.device_codes, msg.device_counts, name,
				valid ? ErrCode::NONE : ErrCode::FEEDBACK_INVALID, device_counts_[name]);
		for (const auto & [name, code] : buses)
			append(msg.bus_locations, msg.bus_codes, msg.bus_counts, name, code, bus_counts_[name]);

		if (paused) msg.state = SystemAlert::STATE_PAUSED;
		else if (!seen) msg.state = SystemAlert::STATE_UNKNOWN;
		else if (worst >= 3) msg.state = SystemAlert::STATE_FAULT;
		else if (worst) msg.state = SystemAlert::STATE_DEGRADED;
		else msg.state = SystemAlert::STATE_OK;
		alerts_->publish(msg);
	}

	rclcpp::Node::SharedPtr node_;
	double host_timeout_, js_timeout_;
	std::vector<std::string> names_;
	std::map<std::string, Host> hosts_;
	std::map<std::string, ErrCode> buses_;
	std::set<std::string> ready_;
	std::map<std::string, uint64_t> system_counts_, device_counts_, bus_counts_;
	Source cm_, js_, ee_, pause_;
	uint8_t cm_mode_{CartesianMotionStatus::INACTIVE};
	bool paused_value_{false}, was_paused_{false};
	rclcpp::Subscription<Dynamic>::SharedPtr sub_dynamic_;
	rclcpp::Subscription<CartesianMotionStatus>::SharedPtr sub_cm_;
	rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js_;
	rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_ee_;
	rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr paused_sub_;
	rclcpp::Publisher<SystemAlert>::SharedPtr alerts_;
	rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace unistackbot_bringup
#endif  // UNISTACKBOT_BRINGUP__SUPERVISOR_NODE_HPP_
