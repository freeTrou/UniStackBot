#pragma once
#include "unistackbot_algorithm/control/algorithm.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace unistackbot_algorithm
{
class ExternalAlgorithmAdapter final : public ControlAlgorithm
{
	using Clock = std::chrono::steady_clock;
	struct Channel {
		double current{}, target{};
		bool used{}, feedforward{}, seen{};
	};
	struct Axis {
		std::string name;
		std::uint8_t mask{};
		std::size_t position_row{};
		double min_pos{}, max_pos{}, max_vel{}, max_effort{}, max_step{};
		std::array<Channel, 3> channels{};
	};
	std::vector<Axis> axes_;
	double timeout_{};
	Clock::time_point received_;
	AlgorithmState state_{AlgorithmState::kReady};
	bool stopped_{};
	std::uint64_t epoch_{}, sequence_{}, reference_ttl_ns_{};

	void hold() {
		for (auto & axis : axes_) {
			for (size_t c = 0; c < 3; ++c) {
				auto & slot = axis.channels[c];
				if (c) slot.current = 0;
				slot.target = slot.current;
				slot.feedforward = false;
			}
		}
		state_ = AlgorithmState::kHolding;
	}
	bool healthy(const ObservationView & obs) const {
		if (!obs.anchor_valid || !obs.fields.data) return false;
		for (const auto & axis : axes_) {
			if (axis.position_row >= obs.fields.count) return false;
			const auto & f = obs.fields[axis.position_row];
			if (!f.valid || !std::isfinite(f.value)) return false;
		}
		return true;
	}
public:
	ConfigureResult configure(const AlgorithmConfig & cfg) override {
		ConfigureResult r{};
		r.code = Status::kInvalid;
		if (cfg.abi_version != kAlgorithmAbiVersion || !cfg.command_resources.count ||
			!cfg.command_channel_masks.data || cfg.command_channel_masks.count != cfg.command_resources.count ||
			!cfg.command_resources.data || !cfg.observation_bindings.data) return r;
		if (!std::isfinite(cfg.dt_s) || cfg.dt_s <= 0 || cfg.dt_s * 2e9 >= static_cast<double>(UINT64_MAX)) return r;
		reference_ttl_ns_ = std::max<uint64_t>(1, static_cast<uint64_t>(cfg.dt_s * 2e9));
		try {
			auto doc = YAML::LoadFile(cfg.private_config_path);
			timeout_ = doc["cmd_timeout_s"].as<double>(.25);
			if (!std::isfinite(timeout_) || timeout_ <= 0) return r;
			axes_.assign(cfg.command_resources.count, {});
			for (size_t i = 0; i < axes_.size(); ++i) {
				auto & a = axes_[i];
				a.name = cfg.command_resources[i];
				a.mask = cfg.command_channel_masks[i];
				if (!a.mask || a.mask > 7) return r;
				auto limits = doc["joints"][a.name];
				a.min_pos = limits["min_pos"].as<double>();
				a.max_pos = limits["max_pos"].as<double>();
				a.max_vel = limits["max_vel"].as<double>();
				a.max_effort = limits["max_effort"].as<double>();
				a.max_step = limits["max_step_delta"].as<double>();
				for (double x : {a.min_pos,a.max_pos,a.max_vel,a.max_effort,a.max_step})
					if (!std::isfinite(x)) return r;
				if (a.min_pos > a.max_pos || a.max_vel < 0 || a.max_effort < 0 || a.max_step <= 0) return r;
				size_t j = 0;
				for (; j < cfg.observation_bindings.count; ++j) {
					const auto & b = cfg.observation_bindings[j];
					if (a.name == b.resource && b.kind == FieldKind::kPosition) break;
				}
				if (j == cfg.observation_bindings.count) return r;
				a.position_row = j;
			}
		} catch (const YAML::Exception & e) {
			std::snprintf(r.reason,sizeof(r.reason),"%s",e.what());
			return r;
		}
		for (auto cmd : {CommandType::kDirectReference, CommandType::kJointServo, CommandType::kStop, CommandType::kResume})
			r.capabilities.supports[static_cast<size_t>(cmd)] = true;
		r.capabilities.rt_safe = true;
		r.capabilities.semantic_version = kAlgorithmAbiVersion;
		r.capabilities.produces_reference_sequence = true;
		r.code = Status::kOk;
		return r;
	}
	ActivateResult activate(const ObservationView & obs) override {
		if (!healthy(obs)) return {Status::kNotReady, {}, false};
		for (auto & a : axes_) {
			const double pos = obs.fields[a.position_row].value;
			if (pos < a.min_pos || pos > a.max_pos) return {Status::kInvalid, {}, false};
			a.channels = {};
			a.channels[0].current = a.channels[0].target = pos;
		}
		state_ = AlgorithmState::kReady;
		stopped_ = false;
		return {Status::kOk, {}, true};
	}
	Admission submit(const AlgorithmCommand & cmd, const ObservationView & obs) override {
		const Admission invalid{AdmissionKind::kRejected, AdmissionReason::kInputInvalid, 0, false};
		const Admission accepted{AdmissionKind::kAccepted, AdmissionReason::kNone, 0, false};
		if (cmd.type == CommandType::kStop) { hold(); stopped_ = true; ++epoch_; return accepted; }
		if (!healthy(obs)) return {AdmissionKind::kRejected, AdmissionReason::kNotReady, 0, false};
		if (cmd.type == CommandType::kResume) { hold(); stopped_ = false; ++epoch_; return accepted; }
		if (stopped_) return {AdmissionKind::kRejected, AdmissionReason::kSoftStop, 0, false};
		bool direct = cmd.type == CommandType::kDirectReference;
		if (!direct && cmd.type != CommandType::kJointServo)
			return {AdmissionKind::kRejected, AdmissionReason::kUnsupportedCmd, 0, false};
		size_t n = direct ? cmd.direct_refs.count : cmd.values.count;
		if (!n || n > axes_.size()*3 || (direct && !cmd.direct_refs.data) ||
			(!direct && (!cmd.joint_targets.data || !cmd.values.data || n != cmd.joint_targets.count))) return invalid;
		auto reference = [&](size_t i) -> InterfaceReference {
			if (direct) return cmd.direct_refs[i];
			auto it = std::find_if(axes_.begin(), axes_.end(), [&](const Axis & a) { return a.name == cmd.joint_targets[i]; });
			return {static_cast<size_t>(it - axes_.begin()), 0, 0, cmd.values[i], false};
		};
		// Validate the entire frame before changing any target or refreshing its watchdog.
		for (auto & a : axes_) for (auto & slot : a.channels) slot.seen = false;
		for (size_t i = 0; i < n; ++i) {
			const auto r = reference(i);
			if (r.resource_index >= axes_.size() || r.channel >= 3 || r.element || !std::isfinite(r.value)) return invalid;
			auto & slot = axes_[r.resource_index].channels[r.channel];
			if (!(axes_[r.resource_index].mask & (1u << r.channel)) || slot.seen) return invalid;
			slot.seen = true;
		}
		for (size_t i = 0; i < n; ++i) {
			const auto r = reference(i);
			auto & a = axes_[r.resource_index];
			auto & slot = a.channels[r.channel];
			const double limit = r.channel == 1 ? a.max_vel : a.max_effort;
			slot.target = r.channel ? std::clamp(r.value,-limit,limit) : std::clamp(r.value,a.min_pos,a.max_pos);
			slot.used = true;
			slot.feedforward = r.feedforward;
		}
		received_ = Clock::now();
		state_ = AlgorithmState::kRunning;
		++epoch_;
		return accepted;
	}
	StepResult step(const CycleInput & in, CycleOutput & out) override {
		unsigned event = 0;
		if (!healthy(in.observation) && !stopped_) { hold(); stopped_ = true; event = 5; }
		else if (state_ == AlgorithmState::kRunning && std::chrono::duration<double>(Clock::now()-received_).count() >= timeout_) {
			hold();
			event = 6;
		}
		if (event && out.events.capacity && out.events.data) {
			auto & e = out.events[0];
			e = {};
			e.code = event;
			e.severity = 2;
			std::snprintf(e.detail,sizeof(e.detail),"%s",event == 5 ? "invalid observation" : "external command timeout");
			out.events.count = 1;
		}
		out.refs.count = 0;
		for (size_t i = 0; i < axes_.size(); ++i) {
			auto & a = axes_[i];
			for (uint8_t c = 0; c < 3; ++c) {
				auto & slot = a.channels[c];
				if (!slot.used) continue;
				if (!out.refs.data || out.refs.count >= out.refs.capacity) return StepResult::kFault;
				slot.current = std::clamp(slot.target,slot.current-a.max_step,slot.current+a.max_step);
				out.refs[out.refs.count++] = {i,c,0,slot.current,slot.feedforward};
			}
		}
		out.state = state_;
		out.output_epoch = epoch_;
		out.reference_sequence = ++sequence_;
		out.used_snapshot_id = in.observation.snapshot_id;
		out.used_freshest_sample_id = in.observation.freshest_sample_id;
		out.generated_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
		out.valid_for_ns = reference_ttl_ns_;
		out.output_class = state_ == AlgorithmState::kRunning ? OutputClass::kNormal : OutputClass::kHolding;
		out.stop_transaction_id_echo = in.stop_transaction_id;
		out.brake_complete = stopped_;
		return StepResult::kNewReference;
	}
	DeactivateResult deactivate(const DeactivateRequest &) override { hold(); return {Status::kOk, {}, true, true}; }
};
}
