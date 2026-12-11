#include "unistackbot_sim_control/sim_control_hardware.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>

using namespace hardware_interface;
int main()
{
	HardwareInfo info{};
	info.hardware_parameters = {{"cmd_delay_cycles", "2"}, {"state_delay_cycles", "1"}};
	for (const std::string name : {"arm", "wheel", "locked", "passive"}) {
		ComponentInfo joint{};
		joint.name = name;
		joint.parameters = {{"min", "-1"}, {"max", "1"}, {"max_velocity", "2"}};
		for (const std::string channel : {"position", "velocity", "effort"}) {
			InterfaceInfo iface{};
			iface.name = channel;
			if (channel == "position") iface.initial_value = "0.25";
			joint.state_interfaces.push_back(iface);
			if ((name == "arm" && channel != "velocity") ||
			    (name == "wheel" && channel == "velocity") || name == "locked")
				joint.command_interfaces.push_back(iface);
		}
		if (name == "locked") joint.parameters["motion"] = "false";
		info.joints.push_back(joint);
	}
	unistackbot_sim_control::SimControlHardware hw;
	assert(hw.on_init(info) == CallbackReturn::SUCCESS);
	auto commands = hw.export_command_interfaces();
	auto states = hw.export_state_interfaces();
	assert(commands.size() == 6 && states.size() == 20);
	assert(hw.on_activate({}) == CallbackReturn::SUCCESS);
	for (auto & cmd : commands)
		cmd.set_value(cmd.get_interface_name() == "position" ? .75 : 1.);
	auto value = [&](const char * key) {
		for (auto & state : states) if (state.get_name() == key) return state.get_value();
		std::abort();
	};
	auto tick = [&] {
		auto dt = rclcpp::Duration::from_seconds(.1);
		assert(hw.write(rclcpp::Time(0), dt) == return_type::OK);
		assert(hw.read(rclcpp::Time(0), dt) == return_type::OK);
	};
	for (int i = 0; i < 3; ++i) {
		tick();
		assert(value("arm/position") == .25 && value("arm/effort") == 0);
		assert(value("wheel/position") == .25);
	}
	tick();
	assert(std::abs(value("arm/position") - .45) < 1e-9 && value("arm/effort") == 1.);
	assert(std::abs(value("wheel/position") - .35) < 1e-9);
	for (int i = 0; i < 20; ++i) tick();
	assert(value("arm/position") == .75 && value("wheel/position") == 1.);
	assert(value("locked/position") == .25 && value("locked/effort") == 0.);
	assert(value("passive/position") == .25 && value("locked/feedback_valid") == 1.);
	assert(value("locked/feedback_stamp") > 0.);
	assert(hw.on_deactivate({}) == CallbackReturn::SUCCESS);
	std::puts("PASS two command cycles + one state cycle, position+effort, velocity integration/limits, motion gate and passive axis");
}
