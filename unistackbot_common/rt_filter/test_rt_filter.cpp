#include "rt_filter.hpp"
#include <cassert>
#include <cstdio>
int main() {
	unistackbot_common::LowPassFilter filter(1);
	assert(filter.update(2, 1) == 1 && filter.update(NAN, 1) == 1);
	assert(filter.update(3, 0) == 1 && filter.update(3, 1) == 2);
	unistackbot_common::SlewRateLimiter limiter(2, -1, 1);
	assert(limiter.update(8, .25) == .5 && limiter.update(8, 10) == 1);
	assert(limiter.update(-8, .25) == .5 && limiter.update(-8, 10) == -1);
	assert(limiter.update(INFINITY, 1) == -1 && limiter.update(1, NAN) == -1);
	std::puts("PASS rt_filter");
}
