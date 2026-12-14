#include <chrono>
#include <cstring>
#include "pluginlib/class_list_macros.hpp"
#include "unistackbot_algorithm/control/algorithm.hpp"

namespace host_test
{
using namespace unistackbot_algorithm;
class Probe final : public ControlAlgorithm
{
	bool no_budget_ = false, mixed_ = false, stopping_ = false, watchdog_ = false;
public:
	ConfigureResult configure(const AlgorithmConfig & config) override {
		ConfigureResult result{};
		mixed_ = config.command_resources.count == 4;
		no_budget_ = std::strcmp(config.private_config_path, "disabled") == 0;
		watchdog_ = std::strcmp(config.private_config_path, "watchdog") == 0;
		result.capabilities.rt_safe = std::strcmp(config.private_config_path, "unsafe") != 0;
		const auto masks = config.command_channel_masks;
		if (config.abi_version != kAlgorithmAbiVersion || !masks.data || masks.count != config.command_resources.count)
			result.code = Status::kInvalid;
		else if (mixed_) {
			if (masks[0] != 1 || masks[1] != 2 || masks[2] != 4 || masks[3] != 1)
				result.code = Status::kInvalid;
		} else if (masks.count != 1 || masks[0] != 7 || config.observation_bindings.count != 3 ||
			std::strcmp(config.observation_bindings[0].interface_name, "position") ||
			std::strcmp(config.observation_bindings[1].interface_name, "angular_velocity.z") ||
			std::strcmp(config.observation_bindings[2].interface_name, "angular_velocity.x")) result.code = Status::kInvalid;
		return result;
	}
	ActivateResult activate(const ObservationView & obs) override {
		ActivateResult result{};
		stopping_ = false;
		if (!obs.anchor_valid || (!mixed_ && (obs.fields[1].value != 7 || !obs.fields[1].stamp_ns)))
			result.code = Status::kInvalid;
		return result;
	}
	Admission submit(const AlgorithmCommand & cmd, const ObservationView &) override {
		stopping_ = cmd.type == CommandType::kStop;
		return {AdmissionKind::kAccepted, AdmissionReason::kNone, 0, false};
	}
	StepResult step(const CycleInput & in, CycleOutput & out) override {
		if (no_budget_ && in.step_deadline_ns) return StepResult::kFault;
		if (!(in.actual_dt_s > 0) || (watchdog_ && !in.step_deadline_ns)) return StepResult::kFault;
		if (watchdog_ && in.observation.fields[0].value == .5) {
			const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(3);
			while (std::chrono::steady_clock::now() < until) {}
		}
		if (mixed_) {
			out.refs[0] = {0,0,0,7,false};
			out.refs[1] = {1,1,0,8,false};
			out.refs[2] = {2,2,0,9,false};
			out.refs[3] = {3,0,0,stopping_ ? 0.6 : 0.9,false};
			out.refs.count = 4;
			if (stopping_) {
				out.state = AlgorithmState::kHolding;
				out.output_class = OutputClass::kHolding;
			}
			return StepResult::kNewReference;
		}
		const auto & imu = in.observation.fields[1];
		if (!imu.valid) {
			// Deliberately emit an unclaimed channel after a valid prefix.
			out.refs[out.refs.count++] = {0, 0, 0, 999, false};
			out.refs[out.refs.count++] = {0, 3, 0, 999, false};
		} else {
			for (std::uint8_t c = 0; c < 3; ++c)
				out.refs[out.refs.count++] = {0, c, 0, imu.value + c, false};
		}
		return StepResult::kNewReference;
	}
	DeactivateResult deactivate(const DeactivateRequest &) override { return {Status::kOk, {}, true, true}; }
};
}
PLUGINLIB_EXPORT_CLASS(host_test::Probe, unistackbot_algorithm::ControlAlgorithm)
