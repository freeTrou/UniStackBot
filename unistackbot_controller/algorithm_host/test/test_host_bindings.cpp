#include "algorithm_host/algorithm_host_controller.hpp"

#include <cassert>
#include <cstdio>
#include <limits>

using controller_interface::CallbackReturn;
using controller_interface::return_type;
using namespace hardware_interface;
using Names = std::vector<std::string>;

void exercise(const std::string & mode, bool provide_health = false)
{
	std::array<double, 3> commands{};
	double position = .25, imu = 7;
	CommandInterface effort("axis", "effort", &commands[2]);
	CommandInterface pos("axis", "position", &commands[0]);
	CommandInterface velocity("axis", "velocity", &commands[1]);
	StateInterface spin("imu", "angular_velocity.z", &imu);
	StateInterface angle("axis", "position", &position);
	double valid = 1, stamp = 1.5;
	StateInterface axis_valid("axis", "feedback_valid", &valid), imu_valid("imu", "feedback_valid", &valid);
	StateInterface axis_stamp("axis", "feedback_stamp", &stamp), imu_stamp("imu", "feedback_stamp", &stamp);
	unistackbot_controller::AlgorithmHost host;
	rclcpp::NodeOptions options;
	options.automatically_declare_parameters_from_overrides(true);
	options.parameter_overrides({
		rclcpp::Parameter("algorithm", "host_probe"), rclcpp::Parameter("private_config_path", "probe"),
		rclcpp::Parameter("health_source_mode", mode),
		rclcpp::Parameter("command_bindings.resource", Names{"axis","axis","axis"}),
		rclcpp::Parameter("command_bindings.channel", Names{"position","velocity","effort"}),
		rclcpp::Parameter("observation_bindings.resource", Names{"axis","imu"}),
		rclcpp::Parameter("observation_bindings.kind", Names{"position","velocity"}),
		rclcpp::Parameter("observation_bindings.unit", Names{"rad","rad_per_s"}),
		rclcpp::Parameter("observation_bindings.interface", Names{"","angular_velocity.z"})});
	assert(host.init("binding_probe", "", options) == return_type::OK);
	rclcpp_lifecycle::State state;
	const auto configured = host.on_configure(state);
	if (mode == "unknown") { assert(configured == CallbackReturn::ERROR); return; }
	assert(configured == CallbackReturn::SUCCESS);
	assert((host.command_interface_configuration().names == Names{"axis/position","axis/velocity","axis/effort"}));
	auto states = host.state_interface_configuration().names;
	assert(std::count(states.begin(), states.end(), "imu/angular_velocity.z") == 1);
	std::vector<LoanedCommandInterface> outputs;
	for (auto * handle : {&effort, &pos, &velocity}) outputs.emplace_back(*handle);
	std::vector<LoanedStateInterface> inputs;
	inputs.emplace_back(spin);
	inputs.emplace_back(angle);
	if (provide_health)
		for (auto * handle : {&axis_stamp, &imu_valid, &axis_valid, &imu_stamp}) inputs.emplace_back(*handle);
	host.assign_interfaces(std::move(outputs), std::move(inputs));
	const auto activated = host.on_activate(state);
	if (mode == "strict" && !provide_health) {
		assert(states.size() == 6 && activated == CallbackReturn::ERROR);
		return;
	}
	assert(states.size() == (provide_health ? 6u : 2u) && activated == CallbackReturn::SUCCESS);
	const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
	auto update = [&] {
		assert(std::chrono::steady_clock::now() < deadline);
		std::this_thread::yield();
		return host.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.002));
	};
	while (commands[2] != 9) assert(update() == return_type::OK);
	assert(commands[0] == 7 && commands[1] == 8);
	if (provide_health) valid = 0;
	else imu = std::numeric_limits<double>::quiet_NaN();
	while (update() == return_type::OK) {}
	assert(commands[0] == 7 && commands[1] == 8 && commands[2] == 9);
	assert(host.on_deactivate(state) == CallbackReturn::SUCCESS);
}
void checkLegacyClaims()
{
	unistackbot_controller::AlgorithmHost host;
	rclcpp::NodeOptions options;
	options.automatically_declare_parameters_from_overrides(true);
	options.parameter_overrides({
		rclcpp::Parameter("algorithm", "host_probe"), rclcpp::Parameter("private_config_path", "probe"),
		rclcpp::Parameter("command_resources", Names{"axis_a","axis_b"}),
		rclcpp::Parameter("observation_bindings.resource", Names{"axis_a"}),
		rclcpp::Parameter("observation_bindings.kind", Names{"position"}),
		rclcpp::Parameter("observation_bindings.unit", Names{"rad"})});
	assert(host.init("legacy_claim_probe", "", options) == return_type::OK);
	assert((host.command_interface_configuration().names == Names{"axis_a/position","axis_b/position"}));
	const auto states = host.state_interface_configuration().names;
	assert(std::count(states.begin(), states.end(), "axis_a/feedback_valid") == 1);
}

int main(int argc, char ** argv)
{
	rclcpp::init(argc, argv);
	checkLegacyClaims();
	for (auto mode : {"unknown", "strict", "derived_from_host_clock"}) exercise(mode);
	exercise("strict", true);
	rclcpp::shutdown();
	std::puts("PASS AlgorithmHost pluginlib, shuffled pos/vel/eff loans, IMU, strict/derived health and invalid-channel rejection");
}
