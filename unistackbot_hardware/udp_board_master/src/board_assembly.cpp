#include "unistackbot_udp_board/board_assembly.hpp"
#include <cstdlib>
#include <algorithm>
#include <map>
#include <yaml-cpp/yaml.h>
#include "unistackbot_bus/master_factory.hpp"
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
// ── D3-B: 物理整板槽位库存 (board_layout_file) ──
// 逻辑装配 (deploy/2 parts) 裁剪公开关节不改变物理帧: 库存 = 全部已安装电机
// (不伪装 kUnused), URDF joint = 逻辑导出子集。双源对账: URDF 关节声明了 slot param
// 时与库存逐字段比较, 不一致拒启 (装配资产漂移防线)。
namespace
{
struct PhysNode
{
	std::string name;
	unistackbot_udp_board::JointSlot slot;
};

[[nodiscard]] bool loadBoardLayoutFile(const std::string & path, std::vector<PhysNode> & nodes,
	std::string & error)
{
	YAML::Node doc;
	try
	{
		doc = YAML::LoadFile(path);
	}
	catch (const YAML::Exception & e)
	{
		error = "板库存 yaml 读取失败: " + std::string(e.what());
		return false;
	}
	if (!doc["joints"] || !doc["joints"].IsSequence())
	{
		error = "板库存缺 joints 序列: " + path;
		return false;
	}
	std::map<std::string, bool> seen;
	for (const auto & j : doc["joints"])
	{
		PhysNode n;
		if (!j["name"] || !j["kind"] || !j["bus"] || !j["motor"])
		{
			error = "板库存条目缺 name/kind/bus/motor: " + path;
			return false;
		}
		n.name = j["name"].as<std::string>();
		if (seen.count(n.name) != 0)
		{
			error = "板库存关节重名: " + n.name;
			return false;
		}
		seen[n.name] = true;
		// 槽位字段复用 parseJointSlot 的词表与缺省 (kind 字符串 → SlotKind/状态机选择)
		std::unordered_map<std::string, std::string> p;
		p["slot_kind"] = j["kind"].as<std::string>();
		p["slot_bus"] = std::to_string(j["bus"].as<int>());
		p["slot_motor"] = std::to_string(j["motor"].as<int>());
		if (j["direction"]) { p["slot_direction"] = j["direction"].as<std::string>(); }
		if (j["rx_extra_sign"]) { p["slot_rx_extra_sign"] = j["rx_extra_sign"].as<std::string>(); }
		if (j["pcl_kp"]) { p["slot_pcl_kp"] = j["pcl_kp"].as<std::string>(); }
		if (j["pcl_kd"]) { p["slot_pcl_kd"] = j["pcl_kd"].as<std::string>(); }
		if (j["bus"].as<int>() < 0 || j["bus"].as<int>() > UINT8_MAX ||
			j["motor"].as<int>() < 0 || j["motor"].as<int>() > UINT8_MAX) {
			error = "invalid physical slot address: " + n.name;
			return false;
		}
		n.slot = parseJointSlot(p);
		if (n.slot.slot.kind == unistackbot_protocol::SlotKind::kUnused)
		{
			error = "板库存条目 kind 不在词表 (arm_head|wheel_drive|steer|lift): " + n.name;
			return false;
		}
		nodes.push_back(std::move(n));
	}
	if (nodes.empty())
	{
		error = "板库存为空: " + path;
		return false;
	}
	return true;
}

// 双源槽位对账: URDF slot param 与库存逐字段相等 (未声明字段跳过——库存为单一来源)
[[nodiscard]] bool slotParamsMatch(const std::unordered_map<std::string, std::string> & urdf,
	const unistackbot_protocol::SlotConv & slot, std::string & why)
{
	// 每次调用现算 (static 会固化首次传入的 slot 值——实测所有关节都跟第一个关节比, 装配对账全错)
	const struct { const char * key; double value; } fields[] = {
		{"slot_bus", static_cast<double>(slot.bus)},
		{"slot_motor", static_cast<double>(slot.motor)},
		{"slot_direction", slot.direction},
		{"slot_rx_extra_sign", slot.rx_extra_sign},
		{"slot_pcl_kp", slot.pcl_kp},
		{"slot_pcl_kd", slot.pcl_kd},
	};
	for (const auto & f : fields)
	{
		const auto it = urdf.find(f.key);
		if (it == urdf.end())
		{
			continue;
		}
		char * end = nullptr;
		const double value = std::strtod(it->second.c_str(), &end);
		if (end == it->second.c_str() || *end || value != f.value)
		{
			why = std::string(f.key) + "=" + it->second + " vs 库存 " + std::to_string(f.value);
			return false;
		}
	}
	const auto kind = urdf.find("slot_kind");
	if (kind != urdf.end())
	{
		std::unordered_map<std::string, std::string> p{{"slot_kind", kind->second}};
		const auto parsed = unistackbot_udp_board::parseJointSlot(p);
		if (parsed.slot.kind != slot.kind)
		{
			why = std::string("slot_kind=") + kind->second + " vs 库存 kind 不一致";
			return false;
		}
	}
	return true;
}
}  // namespace


bool configureUdpBoard(const unistackbot_bus::RawBusSpec & raw,
	unistackbot_bus::ResolvedBusTopology & out, std::string & error)
{
	using namespace unistackbot_bus;
	ResolvedBusTopology result;
	auto & cfg = result.config;
	cfg.endpoint = raw.endpoint;
	cfg.rate_hz = raw.rate_hz;
	cfg.protocol = raw.protocol;
	cfg.statemachine = raw.statemachine;
	cfg.bus_params = raw.bus_params;
	cfg.sensors = raw.sensors;
	const auto board = parseBoardParams(raw.bus_params);
	std::copy_n(board.ctrl_words, 4, cfg.board_ctrl_word);
	cfg.board_feedback_timeout_s = board.feedback_timeout_s;

	std::vector<PhysNode> inventory;
	const auto file = raw.bus_params.find("board_layout_file");
	if (file != raw.bus_params.end() && !file->second.empty()) {
		try {
			if (!loadBoardLayoutFile(file->second, inventory, error)) return false;
		} catch (const YAML::Exception & e) {
			error = e.what();
			return false;
		}
	} else {
		for (const auto & j : raw.joints) {
			const auto parsed = parseJointSlot(j.params);
			// Omitted kind retains the legacy unused slot. An explicit typo must fail.
			if (j.params.count("slot_kind") && parsed.slot.kind == unistackbot_protocol::SlotKind::kUnused) {
				error = "invalid slot_kind: " + j.name;
				return false;
			}
			inventory.push_back({j.name, parsed});
		}
	}
	std::map<std::string, std::size_t> indices;
	for (const auto & physical : inventory) {
		const auto & slot = physical.slot.slot;
		if (physical.name.empty() || !indices.emplace(physical.name, cfg.nodes.size()).second ||
			cfg.nodes.size() > UINT8_MAX) {
			error = "invalid physical node or slot_kind: " + physical.name;
			return false;
		}
		NodeSpec node;
		node.name = physical.name;
		node.id = static_cast<std::uint8_t>(cfg.nodes.size());
		node.statemachine = physical.slot.statemachine;
		cfg.nodes.push_back(std::move(node));
		cfg.board_layout.slots.push_back(slot);
		result.physical_names.push_back(physical.name);
		result.disabled_policy.push_back(slot.kind == unistackbot_protocol::SlotKind::kArmHead
			? DisabledHoldPolicy::kHoldPosition : DisabledHoldPolicy::kStop);
	}
	if (!unistackbot_protocol::validateBoardLayout(cfg.board_layout, &error)) return false;
	for (const auto & joint : raw.joints) {
		const auto it = indices.find(joint.name);
		if (it == indices.end()) {
			error = "missing or duplicate logical joint: " + joint.name;
			return false;
		}
		const auto p = it->second;
		if (!slotParamsMatch(joint.params, cfg.board_layout.slots[p], error) ||
			!parseDisabledPolicy(joint, result.disabled_policy[p], error)) return false;
		cfg.nodes[p].params = joint.params;
		result.logical_to_physical.push_back(p);
		indices.erase(it);
	}
	out = std::move(result);
	return true;
}
}  // namespace unistackbot_udp_board
