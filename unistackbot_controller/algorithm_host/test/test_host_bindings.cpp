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
		rclcpp::Parameter("state_publish_rate_hz", 200.),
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
	// Observe the public state on a non-joint interface at the configured rate.
	auto observer = std::make_shared<rclcpp::Node>("binding_observer");
	std::size_t samples = 0;
	using State = unistackbot_interface::msg::ControlState;
	auto sub = observer->create_subscription<State>("/binding_probe/state", 1,
		[&](State::SharedPtr msg) {
			assert((msg->observation_values == std::vector<double>{position, imu}));
			assert(msg->observation_names == Names({"axis","imu"}) && msg->observation_valid[1]);
			++samples;
		});
	rclcpp::executors::SingleThreadedExecutor executor;
	executor.add_node(observer);
	executor.add_node(host.get_node()->get_node_base_interface());
	while (samples < 1) { update(); executor.spin_some(); }
	const auto start = std::chrono::steady_clock::now();
	while (samples < 11) { update(); executor.spin_some(); }
	assert(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(180));
	if (provide_health) valid = 0;
	else imu = std::numeric_limits<double>::quiet_NaN();
	while (update() == return_type::OK) {}
	assert(commands[0] == 7 && commands[1] == 8 && commands[2] == 9);
	assert(host.on_deactivate(state) == CallbackReturn::SUCCESS);
}
void checkPolicyAndRate(double hz, Names policies, bool valid)
{
	unistackbot_controller::AlgorithmHost host;
	rclcpp::NodeOptions options;
	options.automatically_declare_parameters_from_overrides(true);
	options.parameter_overrides({
		rclcpp::Parameter("algorithm", "host_probe"), rclcpp::Parameter("private_config_path", "probe"),
		rclcpp::Parameter("command_bindings.resource", Names{"arm", "wheel", "wrist", "hand"}),
		rclcpp::Parameter("command_bindings.channel", Names{"position", "velocity", "effort", "position"}),
		rclcpp::Parameter("health_source_mode", "derived_from_host_clock"),
		rclcpp::Parameter("observation_bindings.resource", Names{"arm","hand"}),
		rclcpp::Parameter("observation_bindings.kind", Names{"position","position"}),
		rclcpp::Parameter("observation_bindings.unit", Names{"rad","rad"}),
		rclcpp::Parameter("estop_policies", policies), rclcpp::Parameter("state_publish_rate_hz", hz)});
	assert((host.init("policy_probe", "", options) == return_type::OK) == valid);
	if (!valid) return;
	rclcpp_lifecycle::State state;
	assert(host.on_configure(state) == CallbackReturn::SUCCESS);
	double arm = .25, hand = .3;
	StateInterface a("arm","position",&arm), h("hand","position",&hand);
	std::array<double,4> refs{};
	CommandInterface c0("arm","position",&refs[0]), c1("wheel","velocity",&refs[1]),
		c2("wrist","effort",&refs[2]), c3("hand","position",&refs[3]);
	std::vector<LoanedCommandInterface> cmd;
	for (auto * item : {&c0,&c1,&c2,&c3}) cmd.emplace_back(*item);
	std::vector<LoanedStateInterface> input;
	input.emplace_back(a);
	input.emplace_back(h);
	host.assign_interfaces(std::move(cmd),std::move(input));
	assert(host.on_activate(state) == CallbackReturn::SUCCESS);
	auto node = std::make_shared<rclcpp::Node>("policy_client");
	rclcpp::executors::SingleThreadedExecutor executor;
	executor.add_node(node);
	executor.add_node(host.get_node()->get_node_base_interface());
	using namespace std::chrono_literals;
	using namespace unistackbot_interface::srv;
	auto stop = node->create_client<EmergencyStop>("/policy_probe/emergency_stop");
	auto recover = node->create_client<Recover>("/policy_probe/recover");
	auto submit = node->create_client<SubmitCommand>("/policy_probe/submit_command");
	auto call = [&](auto client, auto request) {
		assert(client->wait_for_service(2s));
		auto future = client->async_send_request(request);
		assert(executor.spin_until_future_complete(future,2s) == rclcpp::FutureReturnCode::SUCCESS);
		return future.get();
	};
	auto update = [&] {
		assert(host.update(rclcpp::Time(0),rclcpp::Duration::from_seconds(.002)) == return_type::OK);
	};
	auto until = std::chrono::steady_clock::now() + 2s;
	while (refs[0] != 7) { assert(std::chrono::steady_clock::now() < until); update(); }
	auto req = std::make_shared<EmergencyStop::Request>();
	req->enable = true;
	assert(call(stop,req)->success);
	update();
	assert(refs[0] == arm && refs[1] == 0 && refs[2] == 0);
	arm = .27;
	assert(call(stop,req)->success);
	until = std::chrono::steady_clock::now() + 2s;
	while (refs[3] != .6) { assert(std::chrono::steady_clock::now() < until); update(); }
	update();
	assert(refs[0] == .25 && refs[1] == 0 && refs[2] == 0);
	assert(call(submit,std::make_shared<SubmitCommand::Request>())->reason_code == 13);
	auto broadcast = node->create_publisher<std_msgs::msg::Bool>("/robot/emergency_stop",10);
	broadcast->publish(std_msgs::msg::Bool{});
	executor.spin_some();
	assert(!call(recover,std::make_shared<Recover::Request>())->accepted);
	req->enable = false;
	assert(call(stop,req)->success);
	assert(call(submit,std::make_shared<SubmitCommand::Request>())->reason_code == 13);
	assert(call(recover,std::make_shared<Recover::Request>())->accepted);
	until = std::chrono::steady_clock::now() + 2s;
	while (refs[0] != 7) { assert(std::chrono::steady_clock::now() < until); update(); }
	assert(host.on_deactivate(state) == CallbackReturn::SUCCESS);
	host.release_interfaces();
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
	checkPolicyAndRate(500, {"hold_position","zero_velocity","zero_effort","delegate_to_algorithm"}, true);
	checkPolicyAndRate(500, {"zero_velocity","zero_velocity","zero_effort","delegate_to_algorithm"}, false);
	checkPolicyAndRate(0, {}, false);
	checkPolicyAndRate(501, {}, false);
	checkPolicyAndRate(50, {"hold_position"}, false);
	checkPolicyAndRate(50, {"hold_position","zero_velocity","zero_effort","disable"}, false);
	for (auto mode : {"unknown", "strict", "derived_from_host_clock"}) exercise(mode);
	exercise("strict", true);
	rclcpp::shutdown();
	std::puts("PASS AlgorithmHost pluginlib, shuffled pos/vel/eff loans, IMU, strict/derived health and invalid-channel rejection");
}
