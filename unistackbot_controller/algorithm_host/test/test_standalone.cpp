#include "runtime/runtime_context.hpp"
#include "joint_position_adapter.hpp"
#include "external_algorithm_adapter.hpp"

#include <array>
#include <cassert>
#include <cstdlib>
#include <fstream>
#include <thread>

using namespace unistackbot_algorithm;
using namespace unistackbot_controller;

// Interpose on the test executable and bundled OTG, counting only the cycle thread.
static thread_local bool measuring = false;
static thread_local std::size_t heap_calls = 0;
extern "C" void * __real__Znwm(std::size_t);
extern "C" void * __real__Znam(std::size_t);
extern "C" void * __real_malloc(std::size_t);
extern "C" void * __wrap__Znwm(std::size_t n) { heap_calls += measuring; return __real__Znwm(n); }
extern "C" void * __wrap__Znam(std::size_t n) { heap_calls += measuring; return __real__Znam(n); }
extern "C" void * __wrap_malloc(std::size_t n) { heap_calls += measuring; return __real_malloc(n); }

static void run(const char * path, bool external, ExecutionMode mode)
{
	constexpr std::size_t n = 60;
	ResourceName names[n]{};
	ObservationBinding rows[n]{};
	ObservationField fields[n]{};
	std::uint8_t masks[n]{};
	double targets[n]{};
	InterfaceReference refs[n]{};
	std::ofstream yaml(path);
	yaml << "schema: joint_position_algorithm/1\ncmd_timeout_s: 1.0\njoints:\n";
	for (std::size_t i = 0; i < n; ++i) {
		std::snprintf(names[i], sizeof(names[i]), "axis_%zu", i);
		std::strcpy(rows[i].resource, names[i]);
		std::strcpy(rows[i].interface_name, "position");
		fields[i] = {0., true, true, 1, 1};
		masks[i] = kChannelMaskPosition;
		targets[i] = .01;
		refs[i] = {i, 0, 0, targets[i], false};
		yaml << "  " << names[i] << ": {unit: rad, min: -1, max: 1, max_velocity: 1,"
			" min_pos: -1, max_pos: 1, max_vel: 1, max_effort: 0, max_step_delta: 0.002}\n";
	}
	yaml << "otg: {max_acceleration: 4, max_jerk: 50, max_target_jump: 0.05}\n";
	yaml.close();
	AlgorithmConfig cfg{};
	cfg.abi_version = kAlgorithmAbiVersion;
	cfg.dt_s = .002;
	cfg.command_resources = {names, n};
	cfg.command_channel_masks = {masks, n};
	cfg.observation_bindings = {rows, n};
	std::snprintf(cfg.private_config_path, sizeof(cfg.private_config_path), "%s", path);
	RuntimeCapacityConfig cap;
	cap.execution_mode = mode;
	cap.inline_rt_budget_ns = 1000000;
	AlgorithmRuntime runtime;
	std::string why;
	std::shared_ptr<ControlAlgorithm> plugin;
	if (external) plugin = std::make_shared<ExternalAlgorithmAdapter>();
	else plugin = std::make_shared<JointPositionAdapter>();
	assert(runtime.configureOwned("standalone", std::move(plugin), cfg, why, cap));
	ObservationView obs{};
	obs.anchor_valid = true;
	obs.fields = {fields, n};
	const bool direct = mode == ExecutionMode::kInlineRt;
	heap_calls = 0;
	measuring = direct;
	assert(runtime.activate(obs, why));
	measuring = false;
	std::atomic<bool> done{false}, reached{false};
	std::atomic<std::uint64_t> holding{0};
	const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
	std::thread io([&] {
		auto send = [&](CommandType type, std::uint64_t generation = 0) {
			AlgorithmCommand cmd{};
			cmd.type = type;
			cmd.valid_for_ns = 1000000000;
			cmd.request_id.bytes[0] = 1;
			cmd.speed_rate = 1.;
			if (type == CommandType::kDirectReference) cmd.direct_refs = {refs, n};
			if (type == CommandType::kJointServo) {
				cmd.values = {targets, n};
				cmd.joint_targets = {names, n};
			}
			AdmissionMailbox box;
			auto ticket = runtime.submitAsync(cmd, generation);
			assert(ticket && runtime.waitAdmission(ticket, 3000, box));
			return box.admission;
		};
		const auto motion = external ? CommandType::kDirectReference : CommandType::kJointServo;
		if (direct) assert(send(CommandType::kJointPlan).reason == AdmissionReason::kUnsupportedCmd);
		assert(send(motion).kind == AdmissionKind::kAccepted);
		while (!reached.load()) std::this_thread::yield();
		for (unsigned k = 1; k <= 30; ++k) {
			runtime.latchProtection();
			runtime.setHostStopTransaction(k);
			while (holding.load() != k) std::this_thread::yield();
			assert(send(motion).reason == AdmissionReason::kSoftStop);
			assert(send(CommandType::kResume).reason == AdmissionReason::kSoftStop);
			assert(send(CommandType::kResume, k).kind == AdmissionKind::kAccepted);
			runtime.clearProtection();
			assert(send(motion).kind == AdmissionKind::kAccepted);
		}
		done = true;
	});
	while (!done.load()) {
		assert(std::chrono::steady_clock::now() < deadline);
		++obs.snapshot_id;
		CycleOutput out{};
		std::uint64_t generation = 0, elapsed = 0;
		if (direct) {
			measuring = true;
			assert(runtime.rtStepInline(obs, out, &generation, &elapsed));
			measuring = false;
			assert(out.used_snapshot_id == obs.snapshot_id && elapsed);
		} else {
			auto & slot = runtime.observationSlot();
			std::copy_n(fields, n, slot.fields.data());
			slot.meta = obs;
			slot.meta.fields = {slot.fields.data(), n};
			runtime.rtPublishObservation();
			if (!runtime.rtTakeOutput(out, &generation)) { std::this_thread::yield(); continue; }
		}
		if (out.state == AlgorithmState::kHolding && generation) holding = generation;
		bool all = out.refs.count == n;
		for (std::size_t i = 0; i < out.refs.count; ++i) {
			assert(out.refs[i].resource_index == i);
			fields[i].value = out.refs[i].value;
			all &= std::abs(fields[i].value - targets[i]) < 1e-6;
		}
		if (all) reached = true;
	}
	io.join();
	assert(heap_calls == 0);
	DeactivateRequest stop{};
	stop.phase_deadline_ns = 1000000000;
	assert(runtime.deactivate(stop, why));
	std::printf("PASS %s %s 60 axes, 30 stop/recover cycles, %s\n", external ? "external" : "joint",
		direct ? "inline_rt" : "async_worker", direct ? "heap_calls = 0" : "closed loop");
}

int main(int argc, char ** argv)
{
	assert(argc == 2);
	for (auto mode : {ExecutionMode::kAsyncWorker, ExecutionMode::kInlineRt})
		for (bool external : {false, true}) run(argv[1], external, mode);
}
