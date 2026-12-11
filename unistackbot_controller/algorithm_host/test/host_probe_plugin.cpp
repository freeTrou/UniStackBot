#include "pluginlib/class_list_macros.hpp"
#include "unistackbot_algorithm/control/algorithm.hpp"

namespace host_test
{
using namespace unistackbot_algorithm;
class Probe final : public ControlAlgorithm
{
public:
	ConfigureResult configure(const AlgorithmConfig & config) override {
		ConfigureResult result{};
		if (config.command_resources.count != 1 || config.observation_bindings.count != 2)
			result.code = Status::kInvalid;
		return result;
	}
	ActivateResult activate(const ObservationView & obs) override {
		ActivateResult result{};
		if (!obs.anchor_valid || obs.fields[1].value != 7 || !obs.fields[1].stamp_ns)
			result.code = Status::kInvalid;
		return result;
	}
	Admission submit(const AlgorithmCommand &, const ObservationView &) override { return {}; }
	StepResult step(const CycleInput & in, CycleOutput & out) override {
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
