#include "unified_controller/unified_controller.hpp"

#include <cassert>
#include <cstdio>
#include <limits>
#include <filesystem>
#include <cstdlib>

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
	StateInterface roll("imu", "angular_velocity.x", &imu);
	StateInterface spin("imu", "angular_velocity.z", &imu);
	StateInterface angle("axis", "position", &position);
	double valid = 1, stamp = 1.5;
	StateInterface axis_valid("axis", "feedback_valid", &valid), imu_valid("imu", "feedback_valid", &valid);
	StateInterface axis_stamp("axis", "feedback_stamp", &stamp), imu_stamp("imu", "feedback_stamp", &stamp);
	unistackbot_controller::UnifiedController host;
	rclcpp::NodeOptions options;
	options.automatically_declare_parameters_from_overrides(true);
	options.parameter_overrides({
		rclcpp::Parameter("algorithm", "host_probe"), rclcpp::Parameter("private_config_path", "probe"),
		rclcpp::Parameter("health_source_mode", mode),
		rclcpp::Parameter("state_publish_rate_hz", 200.),
		rclcpp::Parameter("command_bindings.resource", Names{"axis","axis","axis"}),
		rclcpp::Parameter("command_bindings.channel", Names{"position","velocity","effort"}),
		rclcpp::Parameter("observation_bindings.resource", Names{"axis","imu","imu"}),
		rclcpp::Parameter("observation_bindings.kind", Names{"position","velocity","velocity"}),
		rclcpp::Parameter("observation_bindings.unit", Names{"rad","rad_per_s","rad_per_s"}),
		rclcpp::Parameter("observation_bindings.interface", Names{"","angular_velocity.z","angular_velocity.x"})});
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
	inputs.emplace_back(roll);
	inputs.emplace_back(angle);
	if (provide_health)
		for (auto * handle : {&axis_stamp, &imu_valid, &axis_valid, &imu_stamp}) inputs.emplace_back(*handle);
	host.assign_interfaces(std::move(outputs), std::move(inputs));
	const auto activated = host.on_activate(state);
	if (mode == "strict" && !provide_health) {
		assert(states.size() == 7 && activated == CallbackReturn::ERROR);
		return;
	}
	assert(states.size() == (provide_health ? 7u : 3u) && activated == CallbackReturn::SUCCESS);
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
			assert((msg->observation_values == std::vector<double>{position, imu, imu}));
			assert(msg->observation_names == Names({"axis","imu","imu"}) && msg->observation_valid[1]);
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
void checkPolicyAndRate(double hz, Names policies, bool valid,
	const std::string & profile = "probe", const std::string & policy = "latch_hold")
{
	const bool record = profile == "watchdog" && policy == "latch_hold";
	char folder[] = "/tmp/inline-hold-XXXXXX";
	if (record) assert(mkdtemp(folder));
	unistackbot_controller::UnifiedController host;
	rclcpp::NodeOptions options;
	options.automatically_declare_parameters_from_overrides(true);
	options.parameter_overrides({
		rclcpp::Parameter("algorithm", "host_probe"), rclcpp::Parameter("private_config_path", profile),
		rclcpp::Parameter("execution_mode", profile == "probe" ? "async_worker" : "inline_rt"),
		rclcpp::Parameter("flight_recorder.enabled", record),
		rclcpp::Parameter("flight_recorder.output_dir", std::string(folder)),
		rclcpp::Parameter("flight_recorder.capacity", 128),
		rclcpp::Parameter("flight_recorder.post_trigger_frames", 1),
		rclcpp::Parameter("inline_rt_max_consecutive_overruns", 3),
		rclcpp::Parameter("inline_rt_overrun_policy", policy),
		rclcpp::Parameter("command_bindings.resource", Names{"arm", "wheel", "wrist", "hand"}),
		rclcpp::Parameter("command_bindings.channel", Names{"position", "velocity", "effort", "position"}),
		rclcpp::Parameter("health_source_mode", "derived_from_host_clock"),
		rclcpp::Parameter("observation_bindings.resource", Names{"arm","hand"}),
		rclcpp::Parameter("observation_bindings.kind", Names{"position","position"}),
		rclcpp::Parameter("observation_bindings.unit", Names{"rad","rad"}),
		rclcpp::Parameter("estop_policies", policies), rclcpp::Parameter("state_publish_rate_hz", hz)});
	if (profile == "disabled") options.append_parameter_override("inline_rt_budget_us", 0);
	if (profile == "excess") options.append_parameter_override("inline_rt_budget_us", 2001);
	assert((host.init("policy_probe", "", options) == return_type::OK) == valid);
	if (!valid) return;
	rclcpp_lifecycle::State state;
	if (profile == "unsafe") {
		assert(host.on_configure(state) == CallbackReturn::ERROR);
		return;
	}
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
	if (profile == "disabled") {
		update();
		assert(refs[0] == 7);
		assert(host.on_deactivate(state) == CallbackReturn::SUCCESS);
		host.release_interfaces();
		return;
	}
	if (profile == "watchdog") {
		using State = unistackbot_interface::msg::ControlState;
		State::SharedPtr latest;
		auto sub = node->create_subscription<State>("/policy_probe/state", 1,
			[&](State::SharedPtr msg) { latest = msg; });
		update();
		assert(refs[0] == 7 && refs[1] == 8 && refs[2] == 9);
		arm = .5;
		update();  // isolated miss
		assert(refs[0] == 7);
		arm = .25;
		update();  // reset streak
		arm = .5;
		update();
		update();
		assert(refs[0] == 7);
		update();
		if (policy == "warn_only") {
			assert(refs[0] == 7 && refs[1] == 8 && refs[2] == 9);
		} else {
			assert(refs[0] == .5 && refs[1] == 0 && refs[2] == 0 && refs[3] == hand);
			arm = .27;
			update();
			assert(refs[0] == .5 && refs[1] == 0 && refs[2] == 0 && refs[3] == .6);
			const auto deadline = std::chrono::steady_clock::now() + 2s;
			while (!latest || latest->protection_reason != "inline_rt_overrun") {
				assert(std::chrono::steady_clock::now() < deadline);
				executor.spin_some();
			}
			assert(latest->protection_latched && latest->stop_phase_state == 2);
			bool dumped = false;
			while (!dumped) {
				assert(std::chrono::steady_clock::now() < deadline);
				for (const auto & f : std::filesystem::directory_iterator(folder)) {
					if (f.path().extension() == ".mcap" &&
						f.path().filename().string().find("policy_probe_protection_latched_") == 0) {
						dumped = true;
						std::printf("PASS overrun dump %s\n", f.path().c_str());
					}
				}
				std::this_thread::sleep_for(1ms);
			}
			assert(call(submit, std::make_shared<SubmitCommand::Request>())->reason_code == 13);
			// The service waits on a receipt; provide an independent control loop.
			std::atomic<bool> done{false};
			std::thread control([&] { while (!done.load()) { update(); std::this_thread::yield(); } });
			assert(call(recover, std::make_shared<Recover::Request>())->accepted);
			done = true;
			control.join();
			update();
			assert(refs[0] == 7 && refs[1] == 8 && refs[2] == 9);
		}
		assert(host.on_deactivate(state) == CallbackReturn::SUCCESS);
		host.release_interfaces();
		return;
	}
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
	unistackbot_controller::UnifiedController host;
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
	const Names mixed{"hold_position","zero_velocity","zero_effort","delegate_to_algorithm"};
	checkPolicyAndRate(200, mixed, false, "excess");
	checkPolicyAndRate(200, mixed, true, "disabled");
	checkPolicyAndRate(200, mixed, true, "unsafe");
	checkPolicyAndRate(200, mixed, true, "watchdog");
	checkPolicyAndRate(200, mixed, true, "watchdog", "warn_only");
	std::puts("PASS inline capability, deadline, streak reset, hold, delegate, reject, recover, warn_only");
	checkPolicyAndRate(500, {"hold_position","zero_velocity","zero_effort","delegate_to_algorithm"}, true);
	checkPolicyAndRate(500, {"zero_velocity","zero_velocity","zero_effort","delegate_to_algorithm"}, false);
	checkPolicyAndRate(0, {}, false);
	checkPolicyAndRate(501, {}, false);
	checkPolicyAndRate(50, {"hold_position"}, false);
	checkPolicyAndRate(50, {"hold_position","zero_velocity","zero_effort","disable"}, false);
	for (auto mode : {"unknown", "strict", "derived_from_host_clock"}) exercise(mode);
	exercise("strict", true);
	rclcpp::shutdown();
	std::puts("PASS UnifiedController pluginlib, shuffled pos/vel/eff loans, IMU, strict/derived health and invalid-channel rejection");
}
