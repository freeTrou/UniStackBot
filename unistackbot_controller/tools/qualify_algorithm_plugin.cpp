// Offline ABI v5 qualification. No controller manager, robot or hardware is started.
#include "unified_controller/binding_types.hpp"
#include "runtime/runtime_context.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pluginlib/class_loader.hpp>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <new>

namespace fs = std::filesystem;
using namespace unistackbot_algorithm;
using namespace unistackbot_controller;
using Names = std::vector<std::string>;

// Interpose scalar, array and over-aligned C++ allocations in the executable and loaded DSOs.
static thread_local bool measuring;
static thread_local std::size_t heap_calls;
void * operator new(std::size_t n)
{
	heap_calls += measuring;
	if (auto p = std::malloc(n ? n : 1)) return p;
	throw std::bad_alloc();
}
void * operator new(std::size_t n, std::align_val_t alignment)
{
	heap_calls += measuring;
	void * p;
	if (posix_memalign(&p, static_cast<std::size_t>(alignment), n ? n : 1)) throw std::bad_alloc();
	return p;
}
void * operator new[](std::size_t n) { return ::operator new(n); }
void * operator new[](std::size_t n, std::align_val_t a) { return ::operator new(n, a); }
void operator delete(void * p) noexcept { std::free(p); }
void operator delete[](void * p) noexcept { std::free(p); }
void operator delete(void * p, std::size_t) noexcept { std::free(p); }
void operator delete[](void * p, std::size_t) noexcept { std::free(p); }
void operator delete(void * p, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void * p, std::align_val_t) noexcept { std::free(p); }
void operator delete(void * p, std::size_t, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void * p, std::size_t, std::align_val_t) noexcept { std::free(p); }

namespace {
void require(bool ok, const char * why)
{
	if (!ok) throw std::runtime_error(why);
}

std::uint64_t now(clockid_t id = CLOCK_MONOTONIC)
{
	timespec ts;
	require(clock_gettime(id, &ts) == 0, "clock_gettime failed");
	return ts.tv_sec * 1000000000ULL + ts.tv_nsec;
}

template<std::size_t N>
void copyName(char (&dest)[N], const std::string & value)
{
	require(!value.empty() && value.size() < N, "empty or oversized ABI name/path");
	std::memcpy(dest, value.c_str(), value.size() + 1);
}

struct Options {
	std::string plugin, config, host;
	int cycles = 5000;
	double budget = 0;
	bool rt = false;

	Options(int argc, char ** argv)
	{
		for (int i = 1; i < argc; ++i) {
			const std::string arg = argv[i];
			if (arg == "--check-rt-safe") { rt = true; continue; }
			require(++i < argc, "missing option value");
			const std::string value = argv[i];
			std::size_t n;
			if (arg == "--plugin") plugin = value;
			else if (arg == "--config") config = value;
			else if (arg == "--host") host = value;
			else if (arg == "--cycles") {
				cycles = std::stoi(value, &n);
				require(n == value.size() && cycles > 0, "invalid cycles");
			} else if (arg == "--budget-us") {
				budget = std::stod(value, &n);
				require(n == value.size() && budget > 0 && budget < 1e15, "invalid budget");
			} else throw std::runtime_error("unknown argument " + arg);
		}
		require(!config.empty() && !host.empty() && !plugin.empty(),
			"required: --plugin NAME --host NAME --config controllers.yaml");
	}
};

struct Fixture {
	AlgorithmConfig cfg{};
	std::unique_ptr<ResourceName[]> names;
	std::vector<std::uint8_t> masks;
	std::vector<ObservationBinding> rows;
	std::vector<EndEffectorBinding> frames;
	std::vector<ObservationField> fields;
	std::vector<double> anchor, targets;
	std::vector<InterfaceReference> direct, refs;
	std::vector<std::size_t> position_rows;

	explicit Fixture(const Options & opt)
	{
		const auto root = YAML::LoadFile(opt.config);
		const auto params = root[opt.host]["ros__parameters"];
		auto resolve = [&](std::string path) {
			if (path.rfind("package://", 0) == 0) {
				const auto sep = path.find('/', 10);
				require(sep != std::string::npos, "invalid package path");
				return fs::path(ament_index_cpp::get_package_share_directory(path.substr(10, sep-10))) / path.substr(sep+1);
			}
			return fs::absolute(fs::path(opt.config).parent_path() / path).lexically_normal();
		};
		cfg.abi_version = kAlgorithmAbiVersion;
		cfg.dt_s = params["dt_s"].as<double>(.002);
		require(cfg.dt_s >= 2e-6 && cfg.dt_s < 1e9, "invalid dt_s");
		copyName(cfg.private_config_path, resolve(params["private_config_path"].as<std::string>()).string());
		if (params["model_path"]) copyName(cfg.model_path, resolve(params["model_path"].as<std::string>()).string());
		for (const auto & frame : params["end_frames"].as<Names>(Names{}))
			copyName(frames.emplace_back().frame, frame);
		cfg.end_effectors = {frames.data(), frames.size()};

		const auto cmd = params["command_bindings"];
		const auto res = cmd ? cmd["resource"].as<Names>() : params["command_resources"].as<Names>();
		const auto channels = cmd ? cmd["channel"].as<Names>() :
			Names(res.size(), params["command_interface"].as<std::string>("position"));
		require(!res.empty() && res.size() == channels.size(), "invalid command bindings");
		Names unique;
		for (std::size_t i = 0; i < res.size(); ++i) {
			const auto j = static_cast<std::size_t>(std::find(unique.begin(), unique.end(), res[i]) - unique.begin());
			if (j == unique.size()) { unique.push_back(res[i]); masks.push_back(0); }
			const int c = channelIndex(channels[i]);
			require(c >= 0 && !(masks[j] & (1 << c)), "invalid or duplicate channel");
			masks[j] |= 1 << c;
		}
		const auto obs = params["observation_bindings"];
		const auto resources = obs["resource"].as<Names>();
		const auto kinds = obs["kind"].as<Names>(), units = obs["unit"].as<Names>();
		const auto interfaces = obs["interface"].as<Names>(kinds);
		require(resources.size() == kinds.size() && units.size() == kinds.size() &&
			interfaces.size() == kinds.size(), "invalid observation bindings");
		for (std::size_t i = 0; i < resources.size(); ++i) {
			auto & row = rows.emplace_back();
			copyName(row.resource, resources[i]);
			copyName(row.interface_name, interfaces[i].empty() ? kinds[i] : interfaces[i]);
			setObservationType(row, kinds[i], units[i]);
		}
		cfg.observation_bindings = {rows.data(), rows.size()};
		fields.resize(rows.size(), {0, true, true, 1, 1});
		names.reset(new ResourceName[unique.size()]{});
		cfg.command_resources = {names.get(), unique.size()};
		cfg.command_channel_masks = {masks.data(), masks.size()};
		// Use joint limits when available, including one-sided joints and grippers.
		YAML::Node data;
		try {
			data = YAML::LoadFile(cfg.private_config_path);
		} catch (const YAML::ParserException &) {
			// Non-YAML private files belong to the plugin. Use generic probe positions.
		}
		for (std::size_t j = 0; j < unique.size(); ++j) {
			copyName(names[j], unique[j]);
			auto it = std::find_if(rows.begin(), rows.end(), [&](const auto & r) {
				return r.kind == FieldKind::kPosition && unique[j] == r.resource;
			});
			require(it != rows.end(), "qualification requires position observation per resource");
			position_rows.push_back(it - rows.begin());
			double lo = -1, hi = 1;
			if (data.IsMap() && data["joints"].IsMap() && data["joints"][unique[j]]) {
				const auto limits = data["joints"][unique[j]];
				lo = limits["min"].as<double>(limits["min_pos"].as<double>(lo));
				hi = limits["max"].as<double>(limits["max_pos"].as<double>(hi));
			}
			require(std::isfinite(hi-lo) && hi > lo, "invalid joint range");
			const double sign = hi > 0 ? 1 : -1;
			const double delta = sign * std::min(.01, (hi-lo) / 8);
			const double q = std::clamp(sign * .025, lo + 2*std::abs(delta), hi - 2*std::abs(delta));
			require(q != 0, "cannot create nonzero anchor");
			anchor.push_back(q);
			targets.push_back(q + delta);
			for (std::uint8_t c = 0; c < 3; ++c)
				if (masks[j] & (1 << c)) direct.push_back({j, c, 0, c ? delta : targets[j], false});
		}
		refs.resize(direct.size());
	}
};

double report(const char * key, std::vector<std::uint64_t> & samples)
{
	std::sort(samples.begin(), samples.end());
	std::cout << "TIMING " << key;
	for (double q : {.5, .99, .999, 1.})
		std::cout << ' ' << samples[static_cast<std::size_t>(std::ceil(q * samples.size())) - 1] / 1e3;
	std::cout << '\n';
	return samples.back() / 1e3;
}

class Probe {
	ControlAlgorithm & plugin;
	Fixture & f;
	CycleInput in{};
	CycleOutput out{};
	EventOut events[8]{};
	PlanResultDelivery plans[8]{};
	AlgorithmCommand motion{};
	std::vector<double> last;
	std::uint64_t sequence = 0;
	double budget;

	void activate(const std::vector<double> & positions)
	{
		in.stop_transaction_id = 0;
		last = positions;
		for (auto & field : f.fields) field.valid = true;
		for (std::size_t j = 0; j < positions.size(); ++j)
			f.fields[f.position_rows[j]].value = positions[j];
		const auto stamp = now();
		for (auto & field : f.fields) field.stamp_ns = stamp;
		const auto result = plugin.activate(in.observation);
		require(result.code == Status::kOk && result.module_initialized, "activate failed");
	}

	AdmissionKind submit(AlgorithmCommand cmd)
	{
		cmd.source_sequence = ++sequence;
		std::memcpy(cmd.request_id.bytes, &sequence, sizeof(sequence));
		if (!cmd.generated_ns) cmd.generated_ns = now();
		if (!commandFresh(cmd)) return AdmissionKind::kRejected;
		return plugin.submit(cmd, in.observation).kind;
	}

	void tick(std::uint64_t * wall = nullptr, std::uint64_t * cpu = nullptr, std::uint64_t * start = nullptr)
	{
		auto & obs = in.observation;
		obs.freshest_sample_id = ++obs.snapshot_id;
		const auto stamp = now();
		for (auto & field : f.fields) {
			field.stamp_ns = stamp;
			field.sample_id = obs.snapshot_id;
		}
		in.step_deadline_ns = stamp + static_cast<std::uint64_t>(budget * 1e3);
		out = {};
		out.refs = {f.refs.data(), 0, f.refs.size()};
		out.events = {events, 0, 8};
		out.plan_results = {plans, 0, 8};
		const auto c = now(CLOCK_THREAD_CPUTIME_ID);
		const auto w = now();
		const auto result = plugin.step(in, out);
		const auto elapsed = now() - w;
		const auto used = now(CLOCK_THREAD_CPUTIME_ID) - c;
		if (wall) { *wall = elapsed; *cpu = used; *start = w; }
		require(result != StepResult::kFault && out.state != AlgorithmState::kFault, "step fault");
		require(out.refs.data == f.refs.data() && out.refs.capacity == f.refs.size() &&
			out.refs.count <= f.refs.size() && out.events.count <= 8 && out.plan_results.count <= 8,
			"invalid output span");
		for (std::size_t i = 0; i < out.refs.count; ++i) {
			const auto & ref = out.refs[i];
			const auto j = ref.resource_index;
			require(std::isfinite(ref.value) && j < f.masks.size() && ref.channel < 3 &&
				(f.masks[j] & (1 << ref.channel)), "invalid reference value or route");
			if (!ref.channel) {
				last[j] = ref.value;
				f.fields[f.position_rows[j]].value = ref.value;
			} else if (out.state == AlgorithmState::kHolding)
				require(std::abs(ref.value) < 1e-8, "nonzero velocity/effort while holding");
		}
	}

	void stable(int cycles, bool holding = false)
	{
		const auto q = last;  // No reference retains the previous host command.
		for (int i = 0; i < cycles; ++i) {
			tick();
			if (holding) require(out.state == AlgorithmState::kHolding, "lost holding state");
			for (std::size_t j = 0; j < q.size(); ++j)
				require(std::abs(q[j] - last[j]) < 1e-7, "anchor drift or stale trajectory replay");
			for (std::size_t j = 0; j < out.refs.count; ++j)
				require(!out.refs[j].channel || std::abs(out.refs[j].value) < 1e-8, "nonzero idle command");
		}
	}

	// Keep the second motion distinct even if the first reached its endpoint before Stop.
	void reverseTarget()
	{
		for (std::size_t j = 0; j < f.targets.size(); ++j)
			f.targets[j] = 2 * f.anchor[j] - f.targets[j];
		for (auto & ref : f.direct)
			ref.value = ref.channel ? -ref.value : f.targets[ref.resource_index];
	}

	void move()
	{
		require(submit(motion) == AdmissionKind::kAccepted, "legal target rejected");
		const auto before = last;
		bool moved = false;
		// Interrupt short direct moves before they reach the requested position.
		const int ticks = motion.type == CommandType::kDirectReference ? 2 : 10;
		for (int i = 0; i < ticks; ++i) {
			tick();
			moved |= before != last;
			for (std::size_t j = 0; j < out.refs.count; ++j)
				moved |= out.refs[j].channel && out.refs[j].value != 0;
		}
		require(moved, "no motion on legal target");
	}

	void deactivate()
	{
		DeactivateRequest req{};
		req.phase_deadline_ns = 100000000;
		req.allow_brake = true;
		const auto start = now();
		const auto result = plugin.deactivate(req);
		require(now() - start < req.phase_deadline_ns && result.code == Status::kOk &&
			result.threads_stopped, "deactivation failed or exceeded 100 ms");
	}

public:
	Probe(ControlAlgorithm & p, Fixture & fixture, const Options & opt)
	: plugin(p), f(fixture), last(f.anchor), budget(opt.budget ? opt.budget : f.cfg.dt_s * 5e5)
	{
		in.actual_dt_s = f.cfg.dt_s;
		in.observation.fields = {f.fields.data(), f.fields.size()};
		in.observation.anchor_valid = true;
		motion.valid_for_ns = 1000000000;
		motion.speed_rate = 1;
	}

	void configure(bool rt)
	{
		const auto r = plugin.configure(f.cfg);
		require(r.code == Status::kOk, "configure failed");
		const auto & caps = r.capabilities;
		auto supports = [&](CommandType t) { return caps.supports[static_cast<unsigned>(t)]; };
		require(caps.semantic_version == kAlgorithmAbiVersion && supports(CommandType::kStop) &&
			supports(CommandType::kResume), "expected ABI v5 and Stop/Resume");
		require(!rt || caps.rt_safe, "plugin does not declare rt_safe");
		if (supports(CommandType::kDirectReference)) {
			motion.type = CommandType::kDirectReference;
			motion.direct_refs = {f.direct.data(), f.direct.size()};
		} else {
			require(supports(CommandType::kJointServo), "need DirectReference or JointServo for motion probe");
			motion.type = CommandType::kJointServo;
			motion.joint_targets = f.cfg.command_resources;
			motion.values = {f.targets.data(), f.targets.size()};
		}
	}

	void dirty()
	{
		activate(f.anchor);
		auto bad = motion;
		bad.type = static_cast<CommandType>(255);
		require(submit(bad) == AdmissionKind::kRejected, "unknown command accepted");
		bad = motion;
		bad.generated_ns = now() - 1000000;
		bad.valid_for_ns = 1;
		require(submit(bad) == AdmissionKind::kRejected, "expired TTL accepted");
		for (double value : {NAN, INFINITY}) {
			for (auto & field : f.fields) field.value = value;
			tick();
		}
		for (auto & field : f.fields) field.value = 0;
		deactivate();
		std::cout << "PASS 1 ABI v5, NaN/Inf, unknown command, runtime TTL, reference bounds\n";
	}

	void lifecycle()
	{
		activate(f.anchor);
		stable(200);
		move();
		AlgorithmCommand cmd{};
		cmd.type = CommandType::kStop;
		cmd.valid_for_ns = 1000000000;
		require(submit(cmd) == AdmissionKind::kAccepted, "stop rejected");
		in.stop_transaction_id = 42;
		bool stopped = false;
		for (int i = 0; i < 1000; ++i) {
			tick();
			require(out.output_class == OutputClass::kBraking || out.output_class == OutputClass::kHolding,
				"normal output during stop");
			if (out.state == AlgorithmState::kHolding && out.brake_complete && out.stop_transaction_id_echo == 42) {
				stopped = true;
				break;
			}
		}
		require(stopped, "missing stop handshake");
		stable(50, true);
		cmd.type = CommandType::kResume;
		require(submit(cmd) == AdmissionKind::kAccepted, "resume rejected");
		const auto stopped_position = last;
		activate(stopped_position);
		stable(200);
		reverseTarget();
		move();
		for (auto & field : f.fields) field.valid = false;
		for (int i = 0; i < 100; ++i) {
			tick();
			require(out.state == AlgorithmState::kStopping || out.state == AlgorithmState::kHolding,
				"no protection for stale observation");
		}
		require(out.state == AlgorithmState::kHolding, "stale observation did not settle");
		stable(10, true);
		reverseTarget();
		deactivate();
		std::cout << "PASS 2 anchor 200, stop echo, hold, resume 200, stale 100, bounded deactivate\n";
	}

	void benchmark(const Options & opt)
	{
		std::vector<std::uint64_t> wall(opt.cycles), cpu(opt.cycles), periods(opt.cycles);
		heap_calls = 0;
		measuring = true;
		activate(f.anchor);
		require(submit(motion) == AdmissionKind::kAccepted, "motion rejected");
		auto prev = now();
		for (int i = 0; i < opt.cycles; ++i) {
			if (i && i % 40 == 0) {
				reverseTarget();
				require(submit(motion) == AdmissionKind::kAccepted, "stream target rejected");
			}
			std::uint64_t start;
			tick(&wall[i], &cpu[i], &start);
			periods[i] = start - prev;
			prev = start;
		}
		measuring = false;
		deactivate();
		std::cout << "cycles=" << opt.cycles << " heap_calls=" << heap_calls
			<< " budget_us=" << budget << " P50/P99/P99.9/Max (us)\n";
		std::cout << std::fixed << std::setprecision(3);
		if (periods.size() > 1) periods.erase(periods.begin());
		report("period_us", periods);
		const double maximum = report("exec_us", wall);
		report("cpu_us", cpu);
		std::cout << "hard_budget=" << (maximum <= budget ? "PASS" : "FAIL")
			<< " margin_2x=" << (maximum < budget / 2 ? "PASS" : "FAIL") << '\n';
		require(!opt.rt || heap_calls == 0, "heap allocation on RT path");
		require(maximum < budget / 2, "insufficient 2x margin");
		std::cout << "PASS 3 RT timing and allocation checks\n";
	}
};
}  // namespace

int main(int argc, char ** argv)
try {
	Options options(argc, argv);
	Fixture fixture(options);
	pluginlib::ClassLoader<ControlAlgorithm> loader("unistackbot_algorithm", "unistackbot_algorithm::ControlAlgorithm");
	for (int gate = 1; gate <= 3; ++gate) {
		auto plugin = loader.createSharedInstance(options.plugin);
		Probe probe(*plugin, fixture, options);
		probe.configure(options.rt);
		if (gate == 1) probe.dirty();
		else if (gate == 2) probe.lifecycle();
		else probe.benchmark(options);
	}
	return 0;
} catch (const std::exception & e) {
	measuring = false;
	std::cerr << "FAIL " << e.what() << '\n';
	return 1;
}
