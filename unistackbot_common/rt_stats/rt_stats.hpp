#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>

namespace unistackbot_common
{
// Single-owner accumulator. Read a snapshot on the same thread, or after it stops.
class RtStats
{
public:
	struct Summary {
		std::uint64_t count{}, min_ns{}, max_ns{}, overrun_count{}, jitter_max_ns{}, p99_ns{};
		double mean_ns{};
	};
	explicit RtStats(std::uint64_t period_ns) : period_(period_ns) {}
	void record(std::uint64_t ns) noexcept {
		auto & s = summary_;
		s.min_ns = s.count ? std::min(s.min_ns, ns) : ns;
		s.max_ns = std::max(s.max_ns, ns);
		++s.count;
		s.mean_ns += (static_cast<double>(ns) - s.mean_ns) / static_cast<double>(s.count);
		s.overrun_count += ns > period_;
		s.jitter_max_ns = std::max(s.jitter_max_ns, ns > period_ ? ns - period_ : period_ - ns);
		std::size_t bucket = 0;
		for (auto bits = ns; bits; bits >>= 1) ++bucket;
		++histogram_[bucket];
	}
	Summary snapshot() const noexcept {
		auto s = summary_;
		// Nearest-rank p99, reported at the inclusive upper edge of its bucket.
		auto rank = s.count - s.count / 100;
		for (std::size_t i = 0; i < histogram_.size(); ++i) {
			if (histogram_[i] >= rank) {
				auto upper = i == 64 ? std::numeric_limits<std::uint64_t>::max() : (std::uint64_t{1} << i) - 1;
				s.p99_ns = std::min(upper, s.max_ns);
				break;
			}
			rank -= histogram_[i];
		}
		return s;
	}
private:
	std::uint64_t period_;
	Summary summary_{};
	std::array<std::uint64_t, 65> histogram_{};
};
}
