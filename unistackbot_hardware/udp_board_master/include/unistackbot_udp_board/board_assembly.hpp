#ifndef UNISTACKBOT_UDP_BOARD__BOARD_ASSEMBLY_HPP_
#define UNISTACKBOT_UDP_BOARD__BOARD_ASSEMBLY_HPP_
// D2-H1: MOS 板装配边界
#include <unordered_map>
#include "unistackbot_bus/master_base.hpp"
#include <string>
#include <vector>
#include "unistackbot_protocol/board_protocol.hpp"
namespace unistackbot_udp_board {
[[nodiscard]] bool configureUdpBoard(const unistackbot_bus::RawBusSpec & raw,
	unistackbot_bus::ResolvedBusTopology & out, std::string & error);

struct JointSlot {
	unistackbot_protocol::SlotConv slot;
	bool motion{false};
	std::string statemachine;
};
struct BoardAssembly {
	unistackbot_protocol::BoardLayout layout;
	std::uint8_t ctrl_words[4] = {0, 0, 0, 0};
	double feedback_timeout_s{0.5};
	std::vector<JointSlot> joints;
	bool ok{false};
	std::string error;
};
JointSlot parseJointSlot(const std::unordered_map<std::string, std::string> & params);
// 板级全局参数解析 (ctrl_words/timeout; 原 RobotSystem 内联迁入)
BoardAssembly parseBoardParams(const std::unordered_map<std::string, std::string> & params);

bool assembleBoard(const std::vector<JointSlot> & joints,
	unistackbot_protocol::BoardLayout & layout, std::string & error);
}  // namespace unistackbot_udp_board
#endif
