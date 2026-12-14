#pragma once

#include "mcap_writer.hpp"
#include "rt_tune/rt_tune.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <mutex>
#include <thread>

namespace unistackbot_common::flight
{
struct DumpResult
{
	std::uint64_t id = 0;
	std::string path;
	std::size_t frames = 0;
	bool ok = false;
};

// One producer. Configure before the first cycle, stop after the final cycle.
// Only requestDump may run on either the producer or a service thread.
class FlightRecorder
{
	enum class Phase { idle, reserving, pending, ready };
	static_assert(std::atomic<Phase>::is_always_lock_free && std::atomic<std::uint64_t>::is_always_lock_free);
	std::atomic<Phase> phase_{Phase::idle};
	std::atomic<std::uint64_t> dropped_{0};
	FlightRecorderConfig cfg_;
	RingStorage rings_[2];
	unsigned active_ = 0, frozen_ = 0;
	std::uint64_t written_ = 0, trigger_ = 0, id_ = 0;
	std::size_t remaining_ = 0;
	TriggerReason reason_{};
	std::atomic<bool> stopping_{true};
	std::mutex mutex_;
	std::condition_variable completed_;
	DumpResult last_, manual_;
	std::thread worker_;

	template<typename T>
	void allocate(std::vector<T> & v, std::size_t count)
	{
		v.resize(count);
		if (!count) return;
		// Force private writable pages even on demand-zero allocators.
		auto * bytes = reinterpret_cast<volatile unsigned char *>(v.data());
		const auto size = v.size() * sizeof(T);
		for (std::size_t i = 0; i < size; i += 4096) bytes[i] = 0;
		bytes[size - 1] = 0;
		if (cfg_.lock_memory && ::mlock(v.data(), size))
			std::fprintf(stderr, "flight recorder: mlock failed: %s\n", std::strerror(errno));
	}

	void dump()
	{
		const auto & ring = rings_[frozen_];
		DumpResult result;
		result.id = id_;
		result.frames = ring.count;
		std::string tmp;
		try {
			const auto stamp = ring.headers[(ring.next + cfg_.capacity - 1) % cfg_.capacity].stamp_ns;
			result.path = (std::filesystem::path(cfg_.output_dir) /
				(cfg_.host_name + "_" + reasonName(reason_) + "_" + std::to_string(stamp) +
				"_" + std::to_string(id_) + ".mcap")).string();
			tmp = result.path + ".tmp";
			mcap::Writer{}.write(tmp, cfg_, ring, reason_, trigger_, dropped_.load());
			std::filesystem::rename(tmp, result.path);
			result.ok = true;
		} catch (const std::exception & e) {
			if (!tmp.empty()) std::remove(tmp.c_str());
			std::fprintf(stderr, "flight recorder: dump failed: %s\n", e.what());
		}
		{
			std::lock_guard<std::mutex> lock(mutex_);
			last_ = result;
			if (reason_ == TriggerReason::kManual) manual_ = result;
			phase_.store(Phase::idle, std::memory_order_release);
		}
		completed_.notify_all();
	}

	void run()
	{
		// A newly created thread may inherit FIFO from the controller manager.
		sched_param normal{};
		::pthread_setschedparam(pthread_self(), SCHED_OTHER, &normal);
		rt_tune::apply(-1, 0, 10, "flight_dump");
		for (;;) {
			const bool stop = stopping_.load(std::memory_order_acquire);
			if (phase_.load(std::memory_order_acquire) == Phase::ready) dump();
			else if (stop) break;
			else std::this_thread::sleep_for(std::chrono::milliseconds(5));
		}
	}

public:
	~FlightRecorder() { stop(); }

	bool configure(FlightRecorderConfig cfg)
	{
		if (worker_.joinable() || !cfg.capacity || cfg.output_dir.empty() || cfg.host_name.empty() ||
			cfg.host_name.find('/') != std::string::npos || !std::isfinite(cfg.dt_s) || cfg.dt_s <= 0 ||
			std::max(cfg.obs_names.size(), cfg.cmd_names.size()) > SIZE_MAX / cfg.capacity) return false;
		try {
			cfg.output_dir = std::filesystem::absolute(cfg.output_dir).string();
			std::filesystem::create_directories(cfg.output_dir);
			cfg.default_post_trigger_frames = std::min(cfg.default_post_trigger_frames, cfg.capacity / 2);
			cfg_ = std::move(cfg);
			for (auto & ring : rings_) {
				allocate(ring.headers, cfg_.capacity);
				allocate(ring.obs_values, cfg_.capacity * cfg_.obs_names.size());
				allocate(ring.obs_valid, cfg_.capacity * cfg_.obs_names.size());
				allocate(ring.cmd_values, cfg_.capacity * cfg_.cmd_names.size());
			}
			stopping_ = false;
			worker_ = std::thread(&FlightRecorder::run, this);
			return true;
		} catch (const std::exception & e) {
			std::fprintf(stderr, "flight recorder: configure failed: %s\n", e.what());
			stop();
			return false;
		}
	}

	void stop()
	{
		stopping_ = true;
		if (worker_.joinable()) worker_.join();
		completed_.notify_all();
		for (auto & ring : rings_) {
			if (cfg_.lock_memory) {
				auto unlock = [](auto & v) { if (!v.empty()) ::munlock(v.data(), v.size() * sizeof(v[0])); };
				unlock(ring.headers);
				unlock(ring.obs_values);
				unlock(ring.obs_valid);
				unlock(ring.cmd_values);
			}
			ring = {};
		}
		phase_ = Phase::idle;
	}

	std::uint64_t droppedDumps() const noexcept { return dropped_.load(std::memory_order_relaxed); }
	std::size_t postFrames() const noexcept { return cfg_.default_post_trigger_frames; }

	bool requestDump(TriggerReason reason, std::size_t post, std::uint64_t * id = nullptr) noexcept
	{
		Phase expected = Phase::idle;
		if (stopping_.load(std::memory_order_relaxed) ||
			!phase_.compare_exchange_strong(expected, Phase::reserving, std::memory_order_acquire)) {
			dropped_.fetch_add(1, std::memory_order_relaxed);
			return false;
		}
		reason_ = reason;
		remaining_ = std::min(post, cfg_.capacity / 2);
		trigger_ = 0;
		++id_;
		if (id) *id = id_;
		phase_.store(Phase::pending, std::memory_order_release);
		return true;
	}

	// Input pointers cover the dimensions supplied at configure time.
	void record(FrameHeader h, const double * obs, const std::uint8_t * valid, const double * cmd) noexcept
	{
		auto & ring = rings_[active_];
		const auto i = ring.next;
		h.seq = ++written_;
		ring.headers[i] = h;
		const auto n = cfg_.obs_names.size(), m = cfg_.cmd_names.size();
		if (n) {
			std::memcpy(ring.obs_values.data() + i * n, obs, n * sizeof(double));
			std::memcpy(ring.obs_valid.data() + i * n, valid, n);
		}
		if (m) std::memcpy(ring.cmd_values.data() + i * m, cmd, m * sizeof(double));
		ring.next = i + 1 == cfg_.capacity ? 0 : i + 1;
		if (ring.count < cfg_.capacity) ++ring.count;

		if (phase_.load(std::memory_order_acquire) != Phase::pending) return;
		if (!trigger_) trigger_ = h.seq;
		else --remaining_;
		if (remaining_) return;
		// Publish only after the producer has relinquished the frozen storage.
		frozen_ = active_;
		active_ ^= 1;
		rings_[active_].next = rings_[active_].count = 0;
		phase_.store(Phase::ready, std::memory_order_release);
	}

	bool waitDump(std::uint64_t id, int timeout_ms, DumpResult & result)
	{
		std::unique_lock<std::mutex> lock(mutex_);
		completed_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [&] {
			return last_.id >= id || stopping_.load();
		});
		result = manual_.id == id ? manual_ : last_;
		return result.id == id && result.ok;
	}
};
}  // namespace unistackbot_common::flight
