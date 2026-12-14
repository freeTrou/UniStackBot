#pragma once

#include <array>
#include <atomic>

namespace unistackbot_common
{
// One producer and one consumer. Only the middle slot changes hands.
// Never retain a write reference after publish or a read pointer after the next take.
template<class Slot>
class SpscSlotExchange
{
	static_assert(std::atomic<unsigned>::is_always_lock_free);
	static constexpr unsigned unread = 4;
	std::array<Slot, 3> slots_{};
	alignas(64) unsigned front_ = 0;
	alignas(64) unsigned back_ = 1;
	alignas(64) std::atomic<unsigned> middle_{2};

public:
	template<class Init> void init(Init init_slot)
	{
		for (auto & slot : slots_) init_slot(slot);
		front_ = 0;
		back_ = 1;
		middle_.store(2, std::memory_order_relaxed);
	}
	Slot & writeSlot() noexcept { return slots_[back_]; }
	void publishSlot() noexcept
	{
		back_ = middle_.exchange(back_ | unread, std::memory_order_acq_rel) & ~unread;
	}
	const Slot * takeSlot() noexcept
	{
		if (!(middle_.load(std::memory_order_acquire) & unread)) return nullptr;
		front_ = middle_.exchange(front_, std::memory_order_acq_rel) & ~unread;
		return &slots_[front_];
	}
};
}
