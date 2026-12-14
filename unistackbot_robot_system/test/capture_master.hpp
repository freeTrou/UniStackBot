#pragma once
#include <algorithm>
#include "unistackbot_bus/master_factory.hpp"

namespace
{
using unistackbot_bus::MasterConfig;
using unistackbot_bus::NodeSnapshot;
using unistackbot_protocol::NodeCommand;
using NM = unistackbot_protocol::NodeMode;

// ── 捕获桩主站: publish_cmd 留底, take_state 恰喂一次合格反馈 ──
class CaptureMaster final : public unistackbot_bus::MasterBase
{
public:
	unistackbot_statemachine::NeutralState bus_state{unistackbot_statemachine::NeutralState::kEnabled};
	[[nodiscard]] bool start(const MasterConfig & cfg) override
	{
		config = cfg;
		node_count_ = cfg.nodes.size();
		return true;
	}
	void stop() override {}
	void publish_cmd(const NodeCommand * cmds, std::size_t n) override
	{
		last_cmd_.assign(cmds, cmds + n);
		++publish_count_;
	}
	[[nodiscard]] bool take_state(std::vector<NodeSnapshot> & out) override
	{
		if (!feed_once_ || out.size() != node_count_)
		{
			return false;
		}
		for (std::size_t i = 0; i < out.size(); ++i)
		{
			out[i].fb.position = 0.40 + 0.01 * static_cast<double>(i);   // 逐节点可分辨实测位
			out[i].fb.speed = 0.0;
			out[i].fb.tau = 0.0;
			out[i].state = unistackbot_statemachine::NeutralState::kEnabled;
			out[i].valid = true;
			out[i].stamp_ns = 12345ULL;
		}
		feed_once_ = false;
		return true;
	}
	std::vector<unistackbot_bus::SensorSnapshot> sensor_feed;
	bool sensor_pending = false;
	[[nodiscard]] bool take_sensors(std::vector<unistackbot_bus::SensorSnapshot> & out) override
	{
		if (!sensor_pending || out.size() != sensor_feed.size()) return false;
		for (std::size_t k = 0; k < out.size(); ++k) {
			const auto & src = sensor_feed[k];
			if (src.values.size() != out[k].values.size()) return false;
			std::copy(src.values.begin(), src.values.end(), out[k].values.begin());
			out[k].stamp_ns = src.stamp_ns;
			out[k].valid = src.valid;
		}
		sensor_pending = false;
		return true;
	}
	void quick_stop() override {}
	void enable(std::uint8_t id) override { enabled.push_back(id); }
	void disable(std::uint8_t id) override { disabled.push_back(id); }
	void fault_clear() override {}
	[[nodiscard]] unistackbot_statemachine::NeutralState state() const override
	{
		return bus_state;
	}
	[[nodiscard]] unistackbot_bus::ParamStatus read_param(std::uint8_t, std::uint32_t,
		std::uint64_t &, int) override
	{
		return unistackbot_bus::ParamStatus::kUnsupported;
	}
	[[nodiscard]] unistackbot_bus::ParamStatus write_param(std::uint8_t, std::uint32_t,
		std::uint64_t, int) override
	{
		return unistackbot_bus::ParamStatus::kUnsupported;
	}

	MasterConfig config;
	std::vector<std::uint8_t> enabled, disabled;
	std::size_t node_count_ = 0;
	std::size_t publish_count_ = 0;
	std::vector<NodeCommand> last_cmd_;

private:
	bool feed_once_ = true;
};

CaptureMaster * g_cap = nullptr;
std::unique_ptr<unistackbot_bus::MasterBase> makeCapture()
{
	auto p = std::make_unique<CaptureMaster>();
	g_cap = p.get();
	return p;
}

}  // namespace
