#pragma once
#include <algorithm>
#include <cmath>

namespace unistackbot_common
{
// Times in seconds. Invalid input or nonpositive dt holds the last valid output.
class LowPassFilter
{
public:
	explicit LowPassFilter(double tau_s, double initial = 0) noexcept
		: tau_(tau_s), value_(std::isfinite(initial) ? initial : 0) {}
	double update(double input, double dt) noexcept {
		if (std::isfinite(input) && std::isfinite(dt) && dt > 0 && std::isfinite(tau_) && tau_ >= 0) {
			const double alpha = 1 / (1 + tau_ / dt);
			value_ = (1 - alpha) * value_ + alpha * input;
		}
		return value_;
	}
private:
	double tau_, value_;
};

class SlewRateLimiter
{
public:
	SlewRateLimiter(double units_per_second, double lower, double upper, double initial = 0) noexcept
		: rate_(units_per_second), lower_(lower), upper_(upper), value_(std::isfinite(initial) ? initial : 0) {
		if (validBounds()) value_ = std::clamp(value_, lower_, upper_);
	}
	double update(double target, double dt) noexcept {
		if (validBounds() && std::isfinite(rate_) && rate_ >= 0 && std::isfinite(target) && std::isfinite(dt) && dt > 0) {
			const double step = rate_ * dt;
			value_ = std::clamp(std::clamp(target, lower_, upper_), value_ - step, value_ + step);
		}
		return value_;
	}
private:
	bool validBounds() const noexcept { return std::isfinite(lower_) && std::isfinite(upper_) && lower_ <= upper_; }
	double rate_, lower_, upper_, value_;
};
}
