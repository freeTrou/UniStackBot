#include "flight_recorder.hpp"

#include <cassert>
#include <cstdlib>
#include <iostream>
#include <new>

using namespace unistackbot_common::flight;
using Clock = std::chrono::steady_clock;

thread_local bool measuring = false;
thread_local std::size_t heap_calls = 0;

void * operator new(std::size_t n)
{
	if (measuring) ++heap_calls;
	if (auto * p = std::malloc(n ? n : 1)) return p;
	throw std::bad_alloc();
}
void * operator new[](std::size_t n) { return ::operator new(n); }
void operator delete(void * p) noexcept { std::free(p); }
void operator delete[](void * p) noexcept { std::free(p); }
void operator delete(void * p, std::size_t) noexcept { std::free(p); }
void operator delete[](void * p, std::size_t) noexcept { std::free(p); }

namespace
{
std::uint32_t crc(const std::string & data, std::size_t first, std::size_t end)
{
	std::uint32_t c = UINT32_MAX;
	while (first < end) {
		c ^= static_cast<unsigned char>(data[first++]);
		for (int j = 0; j < 8; ++j) c = (c >> 1) ^ (c & 1 ? 0xedb88320u : 0);
	}
	return ~c;
}

void verify(const DumpResult & result, std::uint64_t first)
{
	std::ifstream input(result.path, std::ios::binary);
	std::string s(std::istreambuf_iterator<char>{input}, {});
	const std::string magic = "\x89MCAP0\r\n";
	assert(s.size() > 45 && s.substr(0, 8) == magic && s.substr(s.size() - 8) == magic);
	auto read = [&](std::size_t p, unsigned n) {
		std::uint64_t v = 0;
		for (unsigned i = 0; i < n; ++i) v |= std::uint64_t(static_cast<unsigned char>(s.at(p + i))) << (8 * i);
		return v;
	};
	std::size_t count = 0, summary = 0, stats = 0, footer = 0, off = 8;
	while (off < s.size() - 8) {
		const auto op = read(off, 1), length = read(off + 1, 8), body = off + 9;
		assert(body <= s.size() - 8 && length <= s.size() - 8 - body);
		if (op == 5) {
			assert(length > 22 && read(body, 2) == 1);
			if (!first) first = read(body + 2, 4);
			assert(read(body + 2, 4) == first + count);
			assert(read(body + 6, 8) == (first + count) * 1000000);
			++count;
		} else if (op == 15) {
			assert(length == 4 && crc(s, 0, off) == read(body, 4));
			summary = body + length;
		} else if (op == 11) {
			assert(length == 56 && read(body, 8) == count && read(body + 48, 8) == count);
			++stats;
		} else if (op == 2) {
			assert(summary && length == 20 && read(body, 8) == summary);
			assert(crc(s, summary, body + 16) == read(body + 16, 4));
			++footer;
		}
		off = body + length;
	}
	assert(off == s.size() - 8 && footer == 1 && stats == 1 && count == result.frames && count);
}

void sample(FlightRecorder & recorder, std::uint64_t seq)
{
	double obs[60]{}, cmd[60]{};
	std::uint8_t valid[60]{};
	obs[0] = static_cast<double>(seq);
	obs[1] = std::numeric_limits<double>::quiet_NaN();
	cmd[0] = -obs[0];
	valid[0] = 1;
	recorder.record({0, seq * 1000000, 1000000, 123, 1, 0, 1}, obs, valid, cmd);
}

void benchmark(FlightRecorderConfig cfg)
{
	FlightRecorder recorder;
	cfg.capacity = 10000;
	assert(recorder.configure(cfg));
	std::array<std::int64_t, 10000> times{};
	std::uint64_t id{};
	auto next = Clock::now();
	for (std::size_t i = 0; i < times.size(); ++i) {
		next += std::chrono::milliseconds(1);
		std::this_thread::sleep_until(next);
		measuring = true;
		const auto start = Clock::now();
		if (i == 9999) assert(recorder.requestDump(TriggerReason::kManual, 0, &id));
		sample(recorder, i + 1);
		times[i] = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start).count();
		measuring = false;
	}
	std::sort(times.begin(), times.end());
	std::cout << "60 axes @1kHz 10000 frames heap_calls=" << heap_calls
		<< " P99_ns=" << times[9899] << std::endl;
	assert(!heap_calls);
#if !defined(__SANITIZE_THREAD__) && !defined(__SANITIZE_ADDRESS__)
	assert(times[9899] < 20000);
#endif
	DumpResult result;
	assert(recorder.waitDump(id, 30000, result) && result.frames == 10000);
	verify(result, 1);
}

void window(FlightRecorderConfig cfg)
{
	FlightRecorder recorder;
	cfg.capacity = 0;
	assert(!recorder.configure(cfg));
	cfg.capacity = 256;
	assert(recorder.configure(cfg) && recorder.postFrames() == 128);
	std::uint64_t id{};
	for (unsigned i = 1; i <= 600; ++i) {
		if (i == 500) {
			assert(recorder.requestDump(TriggerReason::kProtectionLatched, 50, &id));
			assert(!recorder.requestDump(TriggerReason::kManual, 0));
		}
		sample(recorder, i);
	}
	DumpResult result;
	assert(recorder.waitDump(id, 5000, result) && result.frames == 256);
	verify(result, 295);
	assert(recorder.droppedDumps() == 1);
	assert(recorder.requestDump(TriggerReason::kManual, 0, &id));
	sample(recorder, 601);
	assert(recorder.waitDump(id, 5000, result) && result.frames == 51);
	verify(result, 551);
	std::cout << "PASS window 295..500..550 and immediate flip 551..601\n";
}

void stress(FlightRecorderConfig cfg)
{
	FlightRecorder recorder;
	cfg.capacity = 128;
	assert(recorder.configure(cfg));
	std::atomic<bool> done{false};
	std::thread producer([&] {
		std::uint64_t seq = 0;
		measuring = true;
		while (!done.load(std::memory_order_relaxed)) sample(recorder, ++seq);
		assert(!heap_calls);
	});
	for (int n = 0; n < 10; ++n) {
		std::uint64_t id{};
		assert(recorder.requestDump(TriggerReason::kManual, 32, &id));
		DumpResult result;
		assert(recorder.waitDump(id, 5000, result));
		verify(result, 0);
	}
	done = true;
	producer.join();
	std::cout << "PASS concurrent flips=10\n";
}
}  // namespace

int main()
{
	char dir[] = "/tmp/flight-test-XXXXXX";
	assert(mkdtemp(dir));
	FlightRecorderConfig cfg;
	cfg.output_dir = dir;
	cfg.host_name = "bench";
	cfg.algorithm_name = "test\"plugin";
	cfg.dt_s = .001;
	for (unsigned i = 0; i < 60; ++i) {
		cfg.obs_names.push_back("axis" + std::to_string(i));
		cfg.cmd_names.push_back("axis" + std::to_string(i) + "/position");
	}
	std::cout << "output=" << dir << std::endl;
	benchmark(cfg);
	window(cfg);
	stress(cfg);
}
