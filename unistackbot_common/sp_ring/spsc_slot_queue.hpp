#pragma once

#include <atomic>
#include <cstddef>
#include <memory>
#include <stdexcept>

namespace unistackbot_common
{
// One spare slot distinguishes full from empty. Indices wrap at the physical
// length, so even non-power-of-two capacities work across indefinite operation.
template<class Slot>
class SpscSlotQueue
{
	static_assert(std::atomic<std::size_t>::is_always_lock_free);
	std::unique_ptr<Slot[]> slots_;
	std::size_t capacity_ = 0;
	alignas(64) std::atomic<std::size_t> head_{0};
	alignas(64) std::atomic<std::size_t> tail_{0};
	std::size_t next(std::size_t i) const noexcept { return i == capacity_ ? 0 : i + 1; }

public:
	template<class Init> void init(std::size_t capacity, Init init_slot)
	{
		if (!capacity || capacity == static_cast<std::size_t>(-1))
			throw std::invalid_argument("invalid queue capacity");
		auto slots = std::make_unique<Slot[]>(capacity + 1);
		for (std::size_t i = 0; i <= capacity; ++i) init_slot(slots[i]);
		slots_.swap(slots);
		capacity_ = capacity;
		reset();
	}
	Slot * tryReserveWrite() noexcept
	{
		const auto tail = tail_.load(std::memory_order_relaxed);
		return next(tail) == head_.load(std::memory_order_acquire) ? nullptr : &slots_[tail];
	}
	void commitWrite() noexcept
	{
		tail_.store(next(tail_.load(std::memory_order_relaxed)), std::memory_order_release);
	}
	const Slot * peekRead() const noexcept
	{
		const auto head = head_.load(std::memory_order_relaxed);
		return head == tail_.load(std::memory_order_acquire) ? nullptr : &slots_[head];
	}
	void consumeRead() noexcept
	{
		head_.store(next(head_.load(std::memory_order_relaxed)), std::memory_order_release);
	}
	std::size_t size() const noexcept
	{
		const auto head = head_.load(std::memory_order_acquire);
		const auto tail = tail_.load(std::memory_order_acquire);
		return tail >= head ? tail - head : capacity_ + 1 - head + tail;
	}
	std::size_t capacity() const noexcept { return capacity_; }
	// Both endpoints must be quiescent. Slot allocations survive reset.
	void reset() noexcept
	{
		head_.store(0, std::memory_order_relaxed);
		tail_.store(0, std::memory_order_relaxed);
	}
};
}
