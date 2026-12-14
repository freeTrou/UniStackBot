#include <cassert>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <unistd.h>

#include "hardware_interface/component_parser.hpp"
#include "capture_master.hpp"
#include "unistackbot_robot_system/robot_system.hpp"
#include "unistackbot_udp_board/board_assembly.hpp"

namespace
{
using namespace unistackbot_bus;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using unistackbot_robot_system::RobotSystem;
using unistackbot_udp_board::configureUdpBoard;

hardware_interface::HardwareInfo mixedRobot(const std::string & sensors = "")
{
	const auto robots = hardware_interface::parse_control_resources_from_urdf(std::string(R"(
<robot name="mixed"><ros2_control name="system" type="system">
  <hardware>
    <plugin>unistackbot_robot_system/RobotSystem</plugin>
    <param name="bus">capture</param><param name="endpoint">vcan0</param>
    <param name="allow_legacy_motion_params">true</param><param name="wait_ready_s">0.1</param>
    <param name="protocol">segment</param><param name="statemachine">default</param>
    <param name="baudrate">115200</param><param name="thread_priority">70</param>
    <param name="cpu_affinity">-1</param><param name="stale_cycles">25</param>
  </hardware>
  <joint name="arm"><command_interface name="position"/><param name="motion">true</param>
    <param name="max_velocity">3</param><param name="node_id">0x21</param>
    <param name="protocol">dm</param><param name="statemachine">dm_safety</param>
    <param name="ratio">1.5</param><param name="can_send_id">0x123</param>
    <param name="can_recv_id">456</param></joint>
  <joint name="wheel"><command_interface name="velocity"/><param name="motion">true</param></joint>
  <joint name="torque"><command_interface name="effort"/><param name="motion">true</param></joint>
  <joint name="mixed"><command_interface name="effort"/><command_interface name="position"/>
    <command_interface name="velocity"/><param name="motion">true</param>
    <param name="kp">12</param><param name="kd">0.5</param></joint>
  <joint name="hold"><command_interface name="position"/><param name="motion">false</param>
    <param name="disabled_policy">hold_position</param></joint>
  <joint name="stop"><command_interface name="velocity"/><param name="motion">false</param>
    <param name="disabled_policy">stop</param></joint>
  <joint name="passive"><state_interface name="position"/></joint>
)") + sensors + "</ros2_control></robot>");
	assert(robots.size() == 1);
	return robots.front();
}

void reject(const hardware_interface::HardwareInfo & info)
{
	RobotSystem robot;
	g_cap = nullptr;
	assert(robot.on_init(info) == CallbackReturn::ERROR);
	assert(!g_cap);  // refused before master creation
}

void checkChannels()
{
	auto info = mixedRobot();
	for (const auto & key : {"disabled_policy", "can_send_id", "node_id", "kp"}) {
		auto bad = info;
		bad.joints[0].parameters[key] = std::string(key) == "node_id" ? "256" : "bogus";
		reject(bad);
	}
	auto invalid = info;
	invalid.joints[0].command_interfaces.front().name = "bogus";
	reject(invalid);
	invalid = info;
	invalid.hardware_parameters.erase("allow_legacy_motion_params");
	reject(invalid);

	RobotSystem robot;
	assert(robot.on_init(info) == CallbackReturn::SUCCESS);
	const auto & cfg = g_cap->config;
	assert(cfg.nodes.size() == 7 && cfg.endpoint == "vcan0" && cfg.baudrate == 115200);
	assert(cfg.cpu_affinity == -1 && cfg.thread_priority == 70 && cfg.stale_cycles == 25);
	assert(cfg.protocol == "segment" && cfg.statemachine == "default");
	const auto & arm = cfg.nodes.front();
	assert(arm.name == "arm" && arm.id == 33 && cfg.nodes[1].id == 1);
	assert(arm.protocol == "dm" && arm.statemachine == "dm_safety" && arm.ratio == 1.5);
	assert(arm.can_send_id == 0x123 && arm.can_recv_id == 456);
	assert(cfg.bus_params == info.hardware_parameters && arm.params == info.joints[0].parameters);
	rclcpp_lifecycle::State state;
	assert(robot.on_configure(state) == CallbackReturn::SUCCESS);
	assert(robot.on_activate(state) == CallbackReturn::SUCCESS);
	assert(g_cap->enabled.size() == 7 && g_cap->enabled.front() == 33);
	auto cmd = robot.export_command_interfaces();
	const std::vector<std::string> names{"arm/position", "wheel/velocity", "torque/effort",
		"mixed/effort", "mixed/position", "mixed/velocity"};
	assert(cmd.size() == names.size());
	for (std::size_t i = 0; i < cmd.size(); ++i) {
		assert(cmd[i].get_name() == names[i]);
		cmd[i].set_value(9);
	}
	auto observations = robot.export_state_interfaces();
	assert(observations.size() == 35);
	const rclcpp::Time now(0);
	const auto dt = rclcpp::Duration::from_seconds(.002);
	assert(robot.write(now, dt) == return_type::OK);
	const auto & frame = g_cap->last_cmd_;
	assert(frame.size() == 7 && frame[4].mode == NM::kStop);
	assert(robot.read(now, dt) == return_type::OK);
	const auto pos = [](int i) { return .40 + .01 * i; };
	assert(cmd[0].get_value() == pos(0) && cmd[4].get_value() == pos(3));
	for (int i : {1, 2, 3, 5}) assert(cmd[i].get_value() == 0);
	for (std::size_t i = 0; i < cmd.size(); ++i) cmd[i].set_value(i + 1);
	assert(robot.write(now, dt) == return_type::OK);
	for (int i = 0; i < 5; ++i) assert(frame[i].mode == NM::kRun);
	assert(frame[0].position == 1 && frame[0].speed == 3 && frame[0].tau == 0);
	assert(frame[1].position == pos(1) && frame[1].speed == 2 && frame[1].tau == 0);
	assert(frame[2].position == pos(2) && frame[2].speed == 0 && frame[2].tau == 3);
	assert(frame[3].position == 5 && frame[3].speed == 6 && frame[3].tau == 4);
	assert(frame[3].kp == 12 && frame[3].kd == .5);
	assert(frame[4].position == pos(4) && frame[4].speed == 0 && frame[4].tau == 0);
	for (int i : {5, 6})
		assert(frame[i].mode == NM::kStop && frame[i].position == 0 && frame[i].speed == 0 && frame[i].tau == 0);
	assert(robot.on_deactivate(state) == CallbackReturn::SUCCESS);
	assert(g_cap->disabled == g_cap->enabled);
	assert(robot.on_configure(state) == CallbackReturn::SUCCESS);
	for (const auto & c : cmd) assert(c.get_value() == 0);
	for (const auto & s : observations) assert(s.get_value() == 0);
	std::cout << "PASS channels, first feedback, gates, generic CAN parameters and node IDs\n";
}

void checkBusState()
{
	using unistackbot_statemachine::NeutralState;
	auto info = mixedRobot();
	{
		auto large = info;
		for (int i = 7; i < 26; ++i) {
			large.joints.push_back(info.joints.back());
			large.joints.back().name = "passive" + std::to_string(i);
		}
		RobotSystem defaults;
		assert(defaults.on_init(large) == CallbackReturn::SUCCESS);
		assert(defaults.export_state_interfaces().size() == 26 * 5);
	}
	info.hardware_parameters["export_bus_state"] = "invalid";
	reject(info);
	info.hardware_parameters["export_bus_state"] = "true";
	RobotSystem robot;
	assert(robot.on_init(info) == CallbackReturn::SUCCESS);
	const auto observations = robot.export_state_interfaces();
	assert(observations.size() == 36 && observations.back().get_name() == "capture/bus_state");
	assert(observations.back().get_value() == 0);
	for (auto state : {NeutralState::kEnabled, NeutralState::kUnknown, NeutralState::kFault}) {
		g_cap->bus_state = state;
		assert(robot.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(.002)) == return_type::OK);
		assert(observations.back().get_value() == static_cast<double>(state));
	}
}

void checkSensors()
{
	auto info = mixedRobot(R"(
  <sensor name="imu_chassis">
    <param name="source">frame_1</param>
    <state_interface name="angular_velocity.x"/>
    <state_interface name="feedback_valid"/>
    <state_interface name="angular_velocity.y"/>
    <state_interface name="angular_velocity.z"/>
    <state_interface name="linear_acceleration.z"/>
    <state_interface name="feedback_stamp"/>
  </sensor>
  <sensor name="ft_wrist"><state_interface name="force.z"/></sensor>)");
	for (const auto & bad_name : {"arm", "imu_chassis", ""}) {
		auto bad = info;
		bad.sensors[1].name = bad_name;
		reject(bad);
	}
	auto bad = info;
	bad.sensors[0].state_interfaces[2].name = "angular_velocity.x";
	reject(bad);
	bad = info;
	bad.sensors[1].state_interfaces[0].name = "feedback_valid";
	reject(bad);

	info.hardware_parameters["export_bus_state"] = "true";
	RobotSystem robot;
	assert(robot.on_init(info) == CallbackReturn::SUCCESS);
	const auto & specs = g_cap->config.sensors;
	assert(specs.size() == 2 && specs[0].name == "imu_chassis" && specs[1].name == "ft_wrist");
	assert(specs[0].params.at("source") == "frame_1" && specs[0].state_interfaces.size() == 4);
	rclcpp_lifecycle::State state;
	assert(robot.on_configure(state) == CallbackReturn::SUCCESS);
	const auto obs = robot.export_state_interfaces();
	const std::vector<std::string> tail{"capture/bus_state", "imu_chassis/angular_velocity.x",
		"imu_chassis/angular_velocity.y", "imu_chassis/angular_velocity.z",
		"imu_chassis/linear_acceleration.z", "imu_chassis/feedback_valid", "imu_chassis/feedback_stamp",
		"ft_wrist/force.z", "ft_wrist/feedback_valid", "ft_wrist/feedback_stamp"};
	assert(obs.size() == 35 + tail.size());
	std::size_t index = 0;
	for (const auto & joint : info.joints)
		for (const auto * name : {"position", "velocity", "effort", "feedback_valid", "feedback_stamp"})
			assert(obs[index++].get_name() == joint.name + "/" + name);
	for (const auto & name : tail) assert(obs[index++].get_name() == name);
	auto read = [&] {
		assert(robot.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(.002)) == return_type::OK);
	};
	read();  // Consume the only joint update before any sensor frames arrive.
	for (std::size_t i = 36; i < obs.size(); ++i) assert(obs[i].get_value() == 0);
	g_cap->sensor_feed = {{{1,2,3,4}, true, 1000000000}, {{5}, true, 2000000000}};
	g_cap->sensor_pending = true;
	read();
	const double expected[] = {1,2,3,4,1,1,5,1,2};
	for (std::size_t i = 0; i < 9; ++i) assert(obs[36+i].get_value() == expected[i]);
	g_cap->sensor_feed = {{{9,9,9,9}, false, 4000000000}, {{6}, true, 4000000000}};
	g_cap->sensor_pending = true;
	read();
	read();  // no new frame
	assert(obs[40].get_value() == 0 && obs[41].get_value() == 1);
	for (std::size_t i = 0; i < 4; ++i) assert(obs[36+i].get_value() == expected[i]);
	assert(obs[42].get_value() == 6 && obs[43].get_value() == 1 && obs[44].get_value() == 4);
	g_cap->sensor_feed[0].valid = true;
	g_cap->sensor_pending = true;
	read();
	assert(obs[36].get_value() == 9 && obs[40].get_value() == 1 && obs[41].get_value() == 4);
	assert(robot.on_configure(state) == CallbackReturn::SUCCESS);
	for (std::size_t i = 36; i < obs.size(); ++i) assert(obs[i].get_value() == 0);
	std::cout << "PASS sensor order, independent IMU/FT frames, stale retention, recovery and reset\n";
}

void checkInventory()
{
	char dir[] = "/tmp/robot-system-XXXXXX";
	assert(mkdtemp(dir));
	const std::filesystem::path tmp(dir);
	const auto layout = tmp / "layout.yaml";
	std::ofstream file(layout);
	file << "joints:\n";
	for (int i = 0; i < 26; ++i)
		file << "  - {name: j" << i << ", kind: " << (i < 24 ? "arm_head" : "wheel_drive")
			<< ", bus: " << i / 8 << ", motor: " << i % 8 << "}\n";
	file.close();
	RawBusSpec raw;
	raw.bus = "udp";
	raw.bus_params = {{"board_layout_file", layout.string()}, {"board_ctrl_words", "0x04,4,0,0"},
		{"board_feedback_timeout_s", "0.25"}};
	for (int i = 14; i > 0; --i) raw.joints.push_back({"j" + std::to_string(i), {}});
	ResolvedBusTopology out;
	std::string error;
	assert(configureUdpBoard(raw, out, error));
	assert(out.config.nodes.size() == 26 && out.logical_to_physical.size() == 14);
	assert(out.config.board_ctrl_word[0] == 4 && out.config.board_feedback_timeout_s == .25);
	assert(out.disabled_policy[0] == DisabledHoldPolicy::kHoldPosition);
	assert(out.disabled_policy[25] == DisabledHoldPolicy::kStop);
	for (int i = 0; i < 14; ++i) assert(out.logical_to_physical[i] == 14u - i);
	raw.joints[0].params = {{"slot_motor", "6"}, {"disabled_policy", "stop"}};
	assert(configureUdpBoard(raw, out, error) && out.disabled_policy[14] == DisabledHoldPolicy::kStop);
	raw.joints[0].params["slot_motor"] = "5";
	assert(!configureUdpBoard(raw, out, error));
	raw.bus_params.clear();
	raw.joints = {{"axis", {{"slot_kind", "bogus"}}}};
	assert(!configureUdpBoard(raw, out, error));

	auto info = mixedRobot();
	info.joints.resize(1);
	info.joints[0].name = "j14";
	auto & params = info.hardware_parameters;
	params["bus"] = "capture_udp";
	params["board_layout_file"] = layout.string();
	params["motion_profile_file"] = (tmp / "profile.yaml").string();
	params["topology_file"] = (tmp / "topology.yaml").string();
	std::ofstream(params["motion_profile_file"]) << "motion_allow: {groups: [allowed]}\n";
	std::ofstream(params["topology_file"]) << "groups: {allowed: {joints: [j0]}}\n";
	reject(info);  // physical-only joint cannot be authorized
	std::ofstream(params["topology_file"]) << "groups: {allowed: {joints: [j14]}}\n";
	info.joints[0].parameters["motion"] = "false";
	RobotSystem robot;
	assert(robot.on_init(info) == CallbackReturn::SUCCESS);
	auto cmd = robot.export_command_interfaces();
	assert(cmd.size() == 1 && cmd.front().get_name() == "j14/position");
	const rclcpp::Time now(0);
	const auto dt = rclcpp::Duration::from_seconds(.002);
	assert(robot.read(now, dt) == return_type::OK);
	cmd.front().set_value(.75);
	assert(robot.write(now, dt) == return_type::OK);
	assert(g_cap->last_cmd_[14].position == .75 && g_cap->last_cmd_[0].position == .40);
	assert(g_cap->last_cmd_[25].mode == NM::kStop);
	std::filesystem::remove_all(tmp);
	std::cout << "PASS UDP 26/14, mapping, reconciliation, profile authority and hidden nodes\n";
}
}  // namespace

int main()
{
	RobotSystem::registerKnownBuses();
	assert(findBusConfigurator("udp") == &configureUdpBoard);
	assert(!findBusConfigurator("canfd") && !findBusConfigurator("serial"));
	assert(registerMaster("capture", &makeCapture));
	assert(registerMaster("capture_udp", &makeCapture));
	assert(registerBusConfigurator("capture_udp", &configureUdpBoard));
	checkChannels();
	checkBusState();
	checkSensors();
	checkInventory();
}
