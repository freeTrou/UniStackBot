#include "../external_algorithm_adapter.hpp"
#include <array>
#include <cassert>
#include <fstream>
#include <limits>
#include <thread>

using namespace unistackbot_algorithm;
static size_t allocations;
extern "C" void * __real__Znwm(size_t);
extern "C" void * __real__Znam(size_t);
extern "C" void * __real_malloc(size_t);
extern "C" void * __wrap__Znwm(size_t n) { ++allocations; return __real__Znwm(n); }
extern "C" void * __wrap__Znam(size_t n) { ++allocations; return __real__Znam(n); }
extern "C" void * __wrap_malloc(size_t n) { ++allocations; return __real_malloc(n); }

int main(int argc, char ** argv) {
	assert(argc == 2);
	ResourceName names[60]{};
	std::array<ObservationBinding,60> rows{};
	std::array<ObservationField,60> fields{};
	std::array<InterfaceReference,180> commands{}, output{};
	std::ofstream file(argv[1]);
	file << "cmd_timeout_s: 0.05\njoints:\n";
	for (size_t i = 0; i < 60; ++i) {
		std::snprintf(names[i],sizeof(names[i]),"axis%zu",i);
		std::strcpy(rows[i].resource,names[i]);
		fields[i] = {.25,true,true,1,1};
		file << "  " << names[i] << ": {min_pos: -1, max_pos: 1, max_vel: 0.5, max_effort: 0.75, max_step_delta: 0.1}\n";
		for (uint8_t c = 0; c < 3; ++c) commands[3*i+c] = {i,c,0,5.,c == 2};
	}
	file.close();
	ExternalAlgorithmAdapter plugin;
	AlgorithmConfig cfg{};
	cfg.dt_s = .002;
	cfg.abi_version = kAlgorithmAbiVersion;
	cfg.command_resources = {names,60};
	std::vector<std::uint8_t> masks(60, 7);
	cfg.command_channel_masks = {masks.data(), masks.size()};
	cfg.observation_bindings = {rows.data(),60};
	std::snprintf(cfg.private_config_path,sizeof(cfg.private_config_path),"%s",argv[1]);
	assert(plugin.configure(cfg).code == Status::kOk);
	CycleInput in{};
	in.observation.fields = {fields.data(),60};
	in.observation.anchor_valid = true;
	assert(plugin.activate(in.observation).module_initialized);
	AlgorithmCommand cmd{};
	cmd.type = CommandType::kDirectReference;
	cmd.direct_refs = {commands.data(),commands.size()};
	EventOut event{};
	auto step = [&] {
		CycleOutput out{};
		out.refs = {output.data(),0,output.size()};
		out.events = {&event,0,1};
		assert(plugin.step(in,out) == StepResult::kNewReference);
		assert(out.refs.count == 180);
		return out;
	};
	const auto before = allocations;
	assert(plugin.submit(cmd,in.observation).kind == AdmissionKind::kAccepted);
	assert(step().state == AlgorithmState::kRunning);
	assert(output[0].value == .35 && output[2].feedforward);
	for (size_t k = 0; k < 16; ++k) step();
	for (size_t i = 0; i < 60; ++i)
		assert(output[3*i].value == 1 && output[3*i+1].value == .5 && output[3*i+2].value == .75);
	for (double bad : {std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
		commands.back().value = bad;
		assert(plugin.submit(cmd,in.observation).kind == AdmissionKind::kRejected);
	}
	std::this_thread::sleep_for(std::chrono::milliseconds(70));
	auto out = step();
	assert(out.state == AlgorithmState::kHolding && out.events.count == 1 && event.code == 6);
	for (size_t i = 0; i < 60; ++i)
		assert(output[3*i].value == 1 && output[3*i+1].value == 0 && output[3*i+2].value == 0);
	commands.back().value = -.25;
	assert(plugin.submit(cmd,in.observation).kind == AdmissionKind::kAccepted);
	assert(step().state == AlgorithmState::kRunning);
	fields[59].valid = false;
	assert(step().state == AlgorithmState::kHolding && event.code == 5);
	fields[59].valid = true;
	assert(plugin.submit(cmd,in.observation).reason == AdmissionReason::kSoftStop);
	AlgorithmCommand resume{};
	resume.type = CommandType::kResume;
	assert(plugin.submit(resume,in.observation).kind == AdmissionKind::kAccepted);
	assert(plugin.submit(cmd,in.observation).kind == AdmissionKind::kAccepted);
	assert(allocations == before);
	masks.back() = kChannelMaskPosition;
	assert(plugin.configure(cfg).capabilities.rt_safe);
	assert(plugin.activate(in.observation).module_initialized);
	assert(plugin.submit(cmd, in.observation).kind == AdmissionKind::kRejected);
	cmd.direct_refs.count = 178;
	assert(plugin.submit(cmd, in.observation).kind == AdmissionKind::kAccepted);
	std::puts("PASS 60 axes, 180 channels, allocation-free submit/step, finite inputs, clamps, watchdog, stale latch and recovery");
}
