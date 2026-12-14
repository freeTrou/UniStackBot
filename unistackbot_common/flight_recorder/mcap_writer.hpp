#pragma once

#include <array>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace unistackbot_common::flight
{
enum class TriggerReason { kManual, kEmergencyStop, kProtectionLatched };

inline const char * reasonName(TriggerReason reason)
{
	switch (reason) {
	case TriggerReason::kManual: return "manual";
	case TriggerReason::kEmergencyStop: return "emergency_stop";
	case TriggerReason::kProtectionLatched: return "protection_latched";
	}
	return "unknown";
}

struct FlightRecorderConfig
{
	std::string host_name, algorithm_name;
	double dt_s = .002;
	std::vector<std::string> obs_names, cmd_names;
	std::size_t capacity = 4096, default_post_trigger_frames = 250;
	std::string output_dir = "/tmp/unistackbot_flight_recorder";
	bool lock_memory = false;
};

struct FrameHeader
{
	std::uint64_t seq, stamp_ns, period_ns, exec_ns;
	std::uint8_t controller_state, stop_phase_state, flags;
};

struct RingStorage
{
	std::vector<FrameHeader> headers;
	std::vector<double> obs_values, cmd_values;
	std::vector<std::uint8_t> obs_valid;
	std::size_t next = 0, count = 0;
};

// Unchunked MCAP v0. Only the dump worker owns the stream and serialization scratch.
namespace mcap
{
inline std::string quote(const std::string & value)
{
	std::string out = "\"";
	constexpr char hex[] = "0123456789abcdef";
	for (unsigned char c : value) {
		if (c < 32) {
			out += "\\u00";
			out += hex[c >> 4];
			out += hex[c & 15];
		} else {
			if (c == '"' || c == '\\') out += '\\';
			out += c;
		}
	}
	return out + '"';
}

inline std::string names(const std::vector<std::string> & list)
{
	std::string result = "[";
	for (const auto & name : list) {
		if (result.size() > 1) result += ',';
		result += quote(name);
	}
	return result + ']';
}

inline void number(std::string & out, double value)
{
	if (!std::isfinite(value)) {
		out += "null";
		return;
	}
	char buf[64];
	const auto result = std::to_chars(buf, buf + sizeof(buf), value);
	if (result.ec != std::errc{}) throw std::runtime_error("number conversion");
	out.append(buf, result.ptr);
}

inline std::string payload(const RingStorage & ring, std::size_t i, const FlightRecorderConfig & cfg)
{
	const auto & h = ring.headers[i];
	std::string out = "{\"seq\":" + std::to_string(h.seq) + ",\"t_ns\":" + std::to_string(h.stamp_ns)
		+ ",\"period_ns\":" + std::to_string(h.period_ns) + ",\"exec_ns\":" + std::to_string(h.exec_ns)
		+ ",\"controller_state\":" + std::to_string(h.controller_state)
		+ ",\"stop_phase_state\":" + std::to_string(h.stop_phase_state);
	unsigned mask = 1;
	for (auto key : {"anchored", "estop_active", "estop_latched", "protection_latched"}) {
		out += ",\"";
		out += key;
		out += h.flags & mask ? "\":true" : "\":false";
		mask <<= 1;
	}
	const auto obs = cfg.obs_names.size(), cmd = cfg.cmd_names.size();
	out += ",\"obs\":[";
	for (std::size_t k = 0; k < obs; ++k) {
		if (k) out += ',';
		number(out, ring.obs_values[i * obs + k]);
	}
	out += "],\"obs_valid\":[";
	for (std::size_t k = 0; k < obs; ++k) {
		if (k) out += ',';
		out += ring.obs_valid[i * obs + k] ? "true" : "false";
	}
	out += "],\"cmd\":[";
	for (std::size_t k = 0; k < cmd; ++k) {
		if (k) out += ',';
		number(out, ring.cmd_values[i * cmd + k]);
	}
	return out + "]}";
}

struct Bytes : std::string
{
	Bytes & le(std::uint64_t n, unsigned width)
	{
		for (unsigned i = 0; i < width; ++i) push_back(static_cast<char>(n >> (8 * i)));
		return *this;
	}
	Bytes & str(const std::string & s)
	{
		if (s.size() > UINT32_MAX) throw std::length_error("MCAP string");
		le(s.size(), 4);
		append(s);
		return *this;
	}
};

class Writer
{
	std::ofstream file_;
	std::uint32_t crc_ = UINT32_MAX;
	std::uint64_t offset_ = 0;
	void put(const std::string & data)
	{
		static constexpr auto table = [] {
			std::array<std::uint32_t, 256> lookup{};
			for (std::uint32_t i = 0; i < lookup.size(); ++i) {
				auto c = i;
				for (int j = 0; j < 8; ++j) c = (c >> 1) ^ ((c & 1) ? 0xedb88320u : 0u);
				lookup[i] = c;
			}
			return lookup;
		}();
		for (unsigned char byte : data) crc_ = table[(crc_ ^ byte) & 255] ^ (crc_ >> 8);
		file_.write(data.data(), data.size());
		offset_ += data.size();
	}
	void record(unsigned op, const Bytes & bytes)
	{
		put(Bytes{}.le(op, 1).le(bytes.size(), 8));
		put(bytes);
	}

public:
	void write(const std::string & path, const FlightRecorderConfig & cfg, const RingStorage & ring,
		TriggerReason reason, std::uint64_t trigger, std::uint64_t dropped)
	{
		file_.exceptions(std::ios::badbit | std::ios::failbit);
		file_.open(path, std::ios::binary);
		const std::string magic = "\x89MCAP0\r\n";
		put(magic);
		record(1, Bytes{}.str("unistackbot_flight").str("unistackbot_common/flight_recorder"));
		const char * json_schema = R"({"type":"object","properties":{
"seq":{"type":"integer"},"t_ns":{"type":"integer"},"period_ns":{"type":"integer"},"exec_ns":{"type":"integer"},
"controller_state":{"type":"integer"},"stop_phase_state":{"type":"integer"},
"anchored":{"type":"boolean"},"estop_active":{"type":"boolean"},"estop_latched":{"type":"boolean"},
"protection_latched":{"type":"boolean"},"obs":{"type":"array","items":{"type":["number","null"]}},
"obs_valid":{"type":"array","items":{"type":"boolean"}},"cmd":{"type":"array","items":{"type":["number","null"]}}}})";
		Bytes schema, channel, meta;
		schema.le(1, 2).str("unistackbot.rt_flight.v1").str("jsonschema").str(json_schema);
		meta.str("host_name").str(cfg.host_name).str("algorithm").str(cfg.algorithm_name);
		channel.le(1, 2).le(1, 2).str("/" + cfg.host_name + "/rt_flight").str("json").str(meta);
		record(3, schema);
		record(4, channel);
		std::string dt;
		number(dt, cfg.dt_s);
		meta.str("trigger_reason").str(reasonName(reason)).str("dt_s").str(dt)
			.str("obs_names").str(names(cfg.obs_names)).str("cmd_names").str(names(cfg.cmd_names))
			.str("trigger_seq").str(std::to_string(trigger)).str("dropped_dumps").str(std::to_string(dropped));
		const std::string name = "unistackbot.flight_summary";
		const auto meta_start = offset_;
		record(12, Bytes{}.str(name).str(meta));
		const auto meta_size = offset_ - meta_start;
		std::uint64_t start = UINT64_MAX, end = 0;
		auto index = ring.count == cfg.capacity ? ring.next : 0;
		for (std::size_t n = 0; n < ring.count; ++n) {
			const auto & h = ring.headers[index];
			if (h.stamp_ns < start) start = h.stamp_ns;
			if (h.stamp_ns > end) end = h.stamp_ns;
			Bytes message;
			message.le(1, 2).le(h.seq, 4).le(h.stamp_ns, 8).le(h.stamp_ns, 8);
			message += payload(ring, index, cfg);
			record(5, message);
			index = (index + 1) % cfg.capacity;
		}
		record(15, Bytes{}.le(~crc_, 4));
		const auto summary = offset_;
		crc_ = UINT32_MAX;
		record(3, schema);
		record(4, channel);
		record(11, Bytes{}.le(ring.count, 8).le(1, 2).le(1, 4).le(0, 4).le(1, 4).le(0, 4)
			.le(start, 8).le(end, 8).le(10, 4).le(1, 2).le(ring.count, 8));
		record(13, Bytes{}.le(meta_start, 8).le(meta_size, 8).str(name));
		// Summary CRC includes the footer prefix up to (but excluding) the CRC itself.
		put(Bytes{}.le(2, 1).le(20, 8).le(summary, 8).le(0, 8));
		put(Bytes{}.le(~crc_, 4));
		put(magic);
		file_.close();
	}
};
}  // namespace mcap
}  // namespace unistackbot_common::flight
