#include "runtime/runtime_context.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstdio>

using namespace unistackbot_algorithm;
using namespace unistackbot_controller;
using namespace std::chrono_literals;

struct Probe {
	std::atomic<bool> block{false}, entered{false}, overflow{false}, destroyed{false};
};

class StressPlugin final : public ControlAlgorithm {
public:
	explicit StressPlugin(Probe & probe) : probe_(probe) {}
	~StressPlugin() override { probe_.destroyed.store(true); }
	ConfigureResult configure(const AlgorithmConfig & config) override {
		assert(config.command_resources.count == 60 && config.observation_bindings.count == 181);
		ConfigureResult result{};
		result.capabilities.rt_safe = true;
		return result;
	}
	ActivateResult activate(const ObservationView & obs) override {
		assert(obs.fields.count == 181);
		return {};
	}
	Admission submit(const AlgorithmCommand & cmd, const ObservationView &) override {
		assert(cmd.direct_refs.count == 1 && cmd.direct_refs[0].value == 123.);
		assert(cmd.values.count == 60);
		for (std::size_t i = 0; i < cmd.values.count; ++i) assert(cmd.values[i] == i + 1);
		if (cmd.type == CommandType::kJointPlan) {
			pending_ = true;
			id_ = cmd.request_id;
		}
		return {AdmissionKind::kAccepted, AdmissionReason::kNone, pending_ ? 1u : 0u, false};
	}
	StepResult step(const CycleInput & input, CycleOutput & out) override {
		const auto id = input.observation.snapshot_id;
		assert(input.observation.fields.count == 181);
		for (std::size_t i = 0; i < 181; ++i) assert(input.observation.fields[i].value == id);
		assert(out.plan_results.capacity == 2 && out.events.capacity == 3);
		if (pending_) {
			auto & plan = out.plan_results[out.plan_results.count++];
			plan = {};
			plan.request_id = id_;
			plan.module_sequence = 1;
			plan.finished = true;
			out.events[out.events.count++] = {};
			pending_ = false;
		}
		out.used_snapshot_id = id;
		assert(out.refs.capacity == 180);
		for (std::size_t i = 0; i < 180; ++i)
			out.refs[out.refs.count++] = {i/3, static_cast<std::uint8_t>(i%3), 0, double(id+i), false};
		if (probe_.overflow.load()) ++out.refs.count;
		if (probe_.block.load()) {
			probe_.entered.store(true);
			while (probe_.block.load()) std::this_thread::yield();
		}
		return StepResult::kNewReference;
	}
	DeactivateResult deactivate(const DeactivateRequest &) override { return {Status::kOk, {}, true, true}; }
private:
	Probe & probe_;
	bool pending_ = false;
	Uuid id_{};
};

int main()
{
	Probe probe;
	AlgorithmRuntime runtime;
	ResourceName resources[60]{};
	ObservationBinding bindings[181]{};
	for (std::size_t i = 0; i < 60; ++i) {
		std::snprintf(resources[i], sizeof(ResourceName), "joint%zu", i);
		for (std::size_t c = 0; c < 3; ++c) {
			auto & row = bindings[3*i+c];
			std::strcpy(row.resource, resources[i]);
			row.kind = static_cast<FieldKind>(c);
		}
	}
	std::strcpy(bindings[180].resource, "imu");
	bindings[180].kind = FieldKind::kVelocity;
	AlgorithmConfig cfg{};
	cfg.abi_version = kAlgorithmAbiVersion;
	cfg.command_resources = {resources, 60};
	static const std::vector<std::uint8_t> masks(60, 7);
	cfg.command_channel_masks = {masks.data(), masks.size()};
	cfg.observation_bindings = {bindings, 181};
	cfg.dt_s = .0001;
	RuntimeCapacityConfig cap;
	cap.interface_ref_capacity = 180;
	cap.max_plan_results_per_cycle = 2;
	cap.max_events_per_cycle = 3;
	cap.command_queue_depth = 4;
	std::string why;
	cap.safety_resource_guard = 180;
	assert(!runtime.configureDirect(new StressPlugin(probe), cfg, why, cap));
	cap.safety_resource_guard = 256;
	probe.destroyed.store(false);
	assert(runtime.configureDirect(new StressPlugin(probe), cfg, why, cap));
	std::atomic<unsigned> events{0}, notifications{0};
	runtime.setEventCallback([&](const EventOut &) { ++events; });
	runtime.setPlanNotifyCallback([&](const PlanLedgerEntry & entry) {
		PlanLedgerEntry stored;
		assert(runtime.queryReceipt(entry.request_id, stored));
		assert(stored.state == 4 && stored.final_state.finished);
		++notifications;
	});
	auto & seed = runtime.observationSlot();
	seed.meta.fields = {seed.fields.data(), seed.fields.size()};
	assert(runtime.activate(seed.meta, why));
	std::atomic<bool> io_done{false};
	std::thread io([&] {
		for (int n = 0; n < 500; ++n) {
			std::array<double, 60> values;
			for (std::size_t i = 0; i < values.size(); ++i) values[i] = i+1;
			AlgorithmCommand cmd{};
			InterfaceReference ref{59, 2, 0, 123., true};
			cmd.direct_refs = {&ref, 1};
			cmd.values = {values.data(), values.size()};
			if (n == 0) {
				cmd.type = CommandType::kJointPlan;
				cmd.request_id.bytes[0] = 1;
			}
			auto ticket = runtime.submitAsync(cmd);
			assert(ticket);
			values.fill(-1);
			ref.value = -1;
			AdmissionMailbox result;
			assert(runtime.waitAdmission(ticket, 2000, result));
			assert(result.admission.kind == AdmissionKind::kAccepted);
		}
		io_done.store(true);
	});
	std::size_t frames = 0;
	const auto deadline = std::chrono::steady_clock::now() + 20s;
	for (std::uint64_t id = 1; !io_done.load() || frames < 100; ++id) {
		assert(std::chrono::steady_clock::now() < deadline);
		auto & slot = runtime.observationSlot();
		for (auto & f : slot.fields) f.value = id;
		slot.meta.snapshot_id = id;
		slot.meta.fields = {slot.fields.data(), slot.fields.size()};
		runtime.rtPublishObservation();
		CycleOutput out{};
		if (!runtime.rtTakeOutput(out)) continue;
		assert(out.refs.count == 180);
		for (std::size_t i = 0; i < 180; ++i)
			assert(out.refs[i].value == out.used_snapshot_id+i && out.refs[i].channel == i%3);
		++frames;
	}
	io.join();
	assert(events.load() == 1 && notifications.load() == 1);
	probe.overflow.store(true);
	while (!runtime.protectionLatched()) assert(std::chrono::steady_clock::now() < deadline);
	CycleOutput discarded{};
	(void)runtime.rtTakeOutput(discarded);
	probe.block.store(true);
	while (!probe.entered.load()) assert(std::chrono::steady_clock::now() < deadline);
	assert(!runtime.rtTakeOutput(discarded));
	DeactivateRequest stop{};
	assert(!runtime.deactivate(stop, why));
	assert(runtime.configured() && !probe.destroyed.load());
	probe.block.store(false);
	stop.phase_deadline_ns = 1000000000;
	assert(runtime.deactivate(stop, why) && probe.destroyed.load());
	// Block the inline caller and drain concurrently. Timeout must preserve
	// ownership, reject another caller and permit a later retry.
	cap.execution_mode = ExecutionMode::kInlineRt;
	cap.command_queue_depth = 1;
	probe.entered = probe.destroyed = probe.overflow = false;
	assert(runtime.configureDirect(new StressPlugin(probe), cfg, why, cap));
	auto & initial = runtime.observationSlot();
	initial.meta = {};
	initial.meta.fields = {initial.fields.data(), initial.fields.size()};
	std::fill(initial.fields.begin(), initial.fields.end(), ObservationField{});
	assert(runtime.activate(initial.meta, why));
	AlgorithmCommand expired{};
	expired.generated_ns = 1;
	AdmissionMailbox receipt;
	const auto ticket = runtime.submitAsync(expired);
	assert(ticket && !runtime.waitAdmission(ticket, 0, receipt));
	assert(!runtime.submitAsync(expired));
	assert(runtime.rtStepInline(initial.meta, discarded));
	const auto next = runtime.submitAsync(expired);
	assert(next && runtime.rtStepInline(initial.meta, discarded));
	assert(runtime.waitAdmission(next, 1, receipt) && receipt.admission.reason == AdmissionReason::kExpired);
	probe.block = true;
	std::thread caller([&] {
		CycleOutput result{};
		assert(runtime.rtStepInline(initial.meta, result));
	});
	while (!probe.entered.load()) std::this_thread::yield();
	stop.phase_deadline_ns = 0;
	assert(!runtime.deactivate(stop, why) && !probe.destroyed.load());
	assert(!runtime.rtStepInline(initial.meta, discarded));
	probe.block = false;
	caller.join();
	stop.phase_deadline_ns = 1000000000;
	assert(runtime.deactivate(stop, why) && probe.destroyed.load());
	std::puts("PASS inline timeout, late receipt reuse and drain ownership");
	std::printf("PASS 60 axes, 181 observations, 180 refs, 500 admissions, %zu frames, overflow and timeout ownership\n", frames);
}
