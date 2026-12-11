#include "rt_stats.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>
int main() {
	unistackbot_common::RtStats stats(100);
	assert(stats.snapshot().count == 0 && stats.snapshot().p99_ns == 0);
	for (int i = 0; i < 99; ++i) stats.record(100);
	stats.record(1000);
	auto s = stats.snapshot();
	assert(s.count == 100 && s.min_ns == 100 && s.max_ns == 1000);
	assert(s.mean_ns == 109 && s.overrun_count == 1 && s.jitter_max_ns == 900 && s.p99_ns == 127);
	unistackbot_common::RtStats extreme(0);
	extreme.record(UINT64_MAX);
	assert(extreme.snapshot().p99_ns == UINT64_MAX);
	std::puts("PASS rt_stats");
}
