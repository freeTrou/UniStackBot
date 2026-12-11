#include "unistackbot_udp_board/board_assembly.hpp"
#include <cstdlib>
namespace unistackbot_udp_board {
JointSlot parseJointSlot(const std::unordered_map<std::string, std::string> & params) {
	JointSlot js;
	js.slot.kind = unistackbot_protocol::SlotKind::kUnused;
	js.statemachine = "udp_board";
	auto kind = params.find("slot_kind");
	if (kind == params.end()) return js;
	if (kind->second == "arm_head") js.slot.kind = unistackbot_protocol::SlotKind::kArmHead;
	else if (kind->second == "wheel_drive") js.slot.kind = unistackbot_protocol::SlotKind::kWheelDrive;
	else if (kind->second == "steer") js.slot.kind = unistackbot_protocol::SlotKind::kSteer;
	else if (kind->second == "lift") js.slot.kind = unistackbot_protocol::SlotKind::kLift;
	else return js;
	js.statemachine = (js.slot.kind == unistackbot_protocol::SlotKind::kWheelDrive ||
		js.slot.kind == unistackbot_protocol::SlotKind::kSteer ||
		js.slot.kind == unistackbot_protocol::SlotKind::kLift)
		? "udp_board_chassis" : "udp_board";
	auto get = [&](const char * k, const char * d) {
		auto it = params.find(k);
		return it != params.end() ? it->second.c_str() : d;
	};
	js.slot.bus = static_cast<std::uint8_t>(std::atoi(get("slot_bus", "0")));
	js.slot.motor = static_cast<std::uint8_t>(std::atoi(get("slot_motor", "0")));
	js.slot.direction = std::atof(get("slot_direction", "1"));
	js.slot.rx_extra_sign = std::atof(get("slot_rx_extra_sign", "1"));
	js.slot.pcl_kp = std::atof(get("slot_pcl_kp", "0"));
	js.slot.pcl_kd = std::atof(get("slot_pcl_kd", "0"));
	js.motion = params.count("motion") != 0 && params.at("motion") == "true";
	return js;
}
BoardAssembly parseBoardParams(const std::unordered_map<std::string, std::string> & params) {
	BoardAssembly ba;
	auto it = params.find("board_ctrl_words");
	if (it != params.end()) {
		const std::string & ws = it->second;
		std::size_t b = 0, start = 0;
		while (b < 4 && start <= ws.size()) {
			auto comma = ws.find(',', start);
			ba.ctrl_words[b] = static_cast<std::uint8_t>(
				std::strtoul(ws.substr(start, comma == std::string::npos ? std::string::npos : comma - start).c_str(), nullptr, 0));
			++b;
			if (comma == std::string::npos) break;
			start = comma + 1;
		}
	}
	it = params.find("board_feedback_timeout_s");
	if (it != params.end()) ba.feedback_timeout_s = std::atof(it->second.c_str());
	return ba;
}

bool assembleBoard(const std::vector<JointSlot> & joints,
	unistackbot_protocol::BoardLayout & layout, std::string & error) {
	layout.slots.clear();
	for (const auto & js : joints) layout.slots.push_back(js.slot);
	std::string why;
	if (!unistackbot_protocol::validateBoardLayout(layout, &why)) { error = why; return false; }
	return true;
}
}  // namespace unistackbot_udp_board
