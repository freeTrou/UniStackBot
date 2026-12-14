#pragma once
#include <array>
#include <atomic>
#include <cstring>
#include <memory>
#include <vector>
#include "unistackbot_algorithm/control/types.hpp"

namespace unistackbot_controller
{
// SPSC latest-value exchange. Front belongs to the reader, back to the writer;
// both exchange exclusively with the middle slot. Bit 2 marks unread data.
template<class Slot>
class SlotArena
{
public:
	template<class Init> void configure(Init init)
	{
		for (auto & slot : slots_) init(slot);
		front_ = 0;
		back_ = 1;
		middle_.store(2);
	}
	Slot & write() { return slots_[back_]; }
	void publish() { back_ = middle_.exchange(back_ | 4, std::memory_order_acq_rel) & 3; }
	const Slot * take()
	{
		if (!(middle_.load(std::memory_order_acquire) & 4)) return nullptr;
		front_ = middle_.exchange(front_, std::memory_order_acq_rel) & 3;
		return &slots_[front_];
	}
private:
	std::array<Slot, 3> slots_;
	std::atomic<unsigned> middle_{2};
	unsigned front_ = 0, back_ = 1;
};

struct RuntimeCapacityConfig
{
	std::size_t resource_capacity = 0, observation_capacity = 0, end_effector_capacity = 0;
	std::size_t interface_ref_capacity = 0;
	std::size_t command_queue_depth = unistackbot_algorithm::kDefaultCommandQueueDepth;
	std::size_t max_plan_results_per_cycle = 8;
	std::size_t max_events_per_cycle = 16;
	std::size_t safety_resource_guard = unistackbot_algorithm::kDefaultSafetyResourceGuard;
};

struct ObservationSlot
{
	unistackbot_algorithm::ObservationView meta{};
	std::vector<unistackbot_algorithm::ObservationField> fields;
};

struct OutputSlot
{
	std::uint64_t stop_generation{};
	unistackbot_algorithm::CycleOutput meta{};
	std::vector<unistackbot_algorithm::InterfaceReference> refs;
	std::vector<unistackbot_algorithm::PlanResultDelivery> plans;
	std::vector<unistackbot_algorithm::EventOut> events;
	void prepare()
	{
		meta = {};
		meta.refs = {refs.data(), 0, refs.size()};
		meta.plan_results = {plans.data(), 0, plans.size()};
		meta.events = {events.data(), 0, events.size()};
	}
	template<class T> static bool matches(unistackbot_algorithm::MutableSpan<T> view, const std::vector<T> & buf)
	{
		return view.data == buf.data() && view.capacity == buf.size() && view.count <= buf.size();
	}
	bool valid() const
	{
		return matches(meta.refs, refs) && matches(meta.plan_results, plans) && matches(meta.events, events);
	}
};

struct CommandSlot
{
	unistackbot_algorithm::AlgorithmCommand cmd{};
	std::uint64_t ticket = 0;
	std::uint64_t recovery_generation = 0;
	std::unique_ptr<unistackbot_algorithm::ResourceName[]> names;
	std::vector<double> values;
	std::vector<unistackbot_algorithm::InterfaceReference> direct_refs;
	std::vector<unistackbot_algorithm::EndEffectorTarget> targets;
	std::vector<unistackbot_algorithm::EndEffectorOffset> offsets;
	template<class T> static void copy(unistackbot_algorithm::Span<T> & span, T * dest)
	{
		if (span.count) std::memcpy(dest, span.data, span.count * sizeof(T));
		span.data = dest;
	}
	void assign(const unistackbot_algorithm::AlgorithmCommand & input)
	{
		cmd = input;
		copy(cmd.joint_targets, names.get());
		copy(cmd.values, values.data());
		copy(cmd.direct_refs, direct_refs.data());
		copy(cmd.ee_targets, targets.data());
		copy(cmd.ee_offsets, offsets.data());
	}
};
}
