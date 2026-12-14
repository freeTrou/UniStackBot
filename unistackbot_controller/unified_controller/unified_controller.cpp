#include "unified_controller/unified_controller.hpp"

#include "runtime/plugin_loader.hpp"
#include "unified_controller/binding_types.hpp"
#include <algorithm>
#include <chrono>
#include <cstring>
#include <cmath>
#include <ctime>
#include "rt_tune/rt_tune.hpp"

#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "unistackbot_algorithm/control/contract_version.hpp"

namespace unistackbot_controller
{
using unistackbot_interface::msg::Command;
using unistackbot_interface::msg::ControlState;
using unistackbot_interface::srv::CommandReceipt;
using unistackbot_interface::srv::Recover;
using unistackbot_interface::srv::SubmitCommand;
using unistackbot_algorithm::AlgorithmCommand;
using unistackbot_algorithm::AlgorithmConfig;
using unistackbot_algorithm::ObservationView;
using unistackbot_algorithm::ObservationField;

namespace
{
std::uint64_t monotonicNs()
{
	return std::chrono::duration_cast<std::chrono::nanoseconds>(
		std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::uint64_t threadCpuNs() noexcept
{
	timespec ts{};
	if (::clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) != 0) return 0;
	return ts.tv_sec * 1000000000ULL + ts.tv_nsec;
}

void uuidFromMsg(const std::array<uint8_t, 16> & in, unistackbot_algorithm::Uuid & out)
{
	std::memcpy(out.bytes, in.data(), 16);
}

}   // namespace

controller_interface::CallbackReturn UnifiedController::on_init()
{
	// 参数读取**探测式容错**: CM 创建 controller node 时已按 yaml overrides 自动声明
	// (automatically_declare_parameters_from_overrides) —— declare_parameter 同名会抛
	// ParameterAlreadyDeclaredException 崩 CM (实测); 裸 get_parameter 缺参时抛
	// ParameterTypeException 也崩 CM (实测)。一律 has_parameter 先探。
	auto node = get_node();
	auto get_str = [&node](const char * key, std::string & out, const std::string & def) {
		out = node->has_parameter(key) ? node->get_parameter(key).as_string() : def;
		return !out.empty();
	};
	auto get_vec = [&node](const char * key) {
		return node->has_parameter(key)
			? node->get_parameter(key).as_string_array()
			: std::vector<std::string>{};
	};
	auto get_double = [&node](const char * key, double def) {
		return node->has_parameter(key) ? node->get_parameter(key).as_double() : def;
	};
	try {
		std::string mode, policy;
		get_str("execution_mode", mode, "async_worker");
		get_str("inline_rt_overrun_policy", policy, "latch_hold");
		dt_s_ = get_double("dt_s", 0.002);
		const double period_us = dt_s_ * 1e6;
		if (!(period_us > 0 && period_us < INT64_MAX / 1000) ||
			(mode == "inline_rt" && period_us < 2))
			return controller_interface::CallbackReturn::ERROR;
		const auto budget = node->has_parameter("inline_rt_budget_us")
			? node->get_parameter("inline_rt_budget_us").as_int() : (mode == "inline_rt" ? static_cast<int64_t>(0.5 * period_us) : 0);
		const auto limit = node->has_parameter("inline_rt_max_consecutive_overruns")
			? node->get_parameter("inline_rt_max_consecutive_overruns").as_int() : 3;
		if ((mode != "async_worker" && mode != "inline_rt") ||
			(policy != "latch_hold" && policy != "warn_only") ||
			(mode == "inline_rt" && budget > static_cast<int64_t>(period_us)) ||
			budget < 0 || budget > INT64_MAX / 1000 || limit <= 0)
			return controller_interface::CallbackReturn::ERROR;
		capacity_.execution_mode = mode == "inline_rt" ? ExecutionMode::kInlineRt : ExecutionMode::kAsyncWorker;
		capacity_.inline_rt_budget_ns = static_cast<std::uint64_t>(budget) * 1000;
		overrun_limit_ = limit;
		latch_hold_ = policy == "latch_hold";
	} catch (const std::exception & e) {
		RCLCPP_ERROR(node->get_logger(), "invalid execution parameters: %s", e.what());
		return controller_interface::CallbackReturn::ERROR;
	}
	get_str("algorithm", algorithm_name_, "");
	if (algorithm_name_.empty())
	{
		RCLCPP_ERROR(node->get_logger(), "unified_controller: 缺 algorithm 参数 (pluginlib 名)");
		return controller_interface::CallbackReturn::ERROR;
	}
	// model_path 可选 (joint_position_adapter 类插件仅用 private_config_path;
	// 需要模型的算法——如 arm_controller_adapter——由插件 configure 自行校验拒启)
	(void)get_str("model_path", model_path_, "");
	if (!get_str("private_config_path", private_config_path_, ""))
	{
		RCLCPP_ERROR(node->get_logger(), "unified_controller: 缺 private_config_path");
		return controller_interface::CallbackReturn::ERROR;
	}
	state_publish_rate_hz_ = get_double("state_publish_rate_hz", 50.);
	if (!(state_publish_rate_hz_ > 0 && state_publish_rate_hz_ <= 500) ||
		1e9 / state_publish_rate_hz_ >= static_cast<double>(INT64_MAX))
		return controller_interface::CallbackReturn::ERROR;
	const auto ttl = node->has_parameter("stream_default_ttl_ms")
		? node->get_parameter("stream_default_ttl_ms").as_int() : 500;
	if (ttl <= 0 || static_cast<uint64_t>(ttl) > UINT64_MAX / 1000000)
		return controller_interface::CallbackReturn::ERROR;
	stream_ttl_ns_ = static_cast<uint64_t>(ttl) * 1000000;
	if (!get_str("estop_topic", estop_topic_, "/robot/emergency_stop"))
		return controller_interface::CallbackReturn::ERROR;
	estop_policies_ = get_vec("estop_policies");
	get_str("command_interface", command_iface_, "position");
	joints_ = get_vec("command_resources");
	ee_frames_ = get_vec("end_frames");
	obs_res_ = get_vec("observation_bindings.resource");
	obs_kind_ = get_vec("observation_bindings.kind");
	obs_unit_ = get_vec("observation_bindings.unit");
	auto resources = get_vec("command_bindings.resource");
	auto channels = get_vec("command_bindings.channel");
	if (resources.empty() && channels.empty()) {
		resources = joints_;
		channels.assign(resources.size(), command_iface_);
	}
	get_str("health_source_mode", health_mode_, "strict");
	strict_health_ = health_mode_ == "strict";
	obs_interfaces_ = get_vec("observation_bindings.interface");
	if (obs_interfaces_.empty()) obs_interfaces_.resize(obs_res_.size());
	if (resources.empty() || channels.size() != resources.size() ||
		obs_res_.size() != obs_kind_.size() || obs_res_.size() != obs_unit_.size() ||
		obs_interfaces_.size() != obs_res_.size()) return controller_interface::CallbackReturn::ERROR;
	joints_.clear();
	for (std::size_t i = 0; i < resources.size(); ++i) {
		const auto & name = resources[i];
		auto it = std::find(joints_.begin(), joints_.end(), name);
		std::size_t j = it - joints_.begin();
		if (it == joints_.end()) { joints_.push_back(name); routes_.push_back({-1,-1,-1}); }
		int c = channelIndex(channels[i]);
		if (c < 0 || routes_[j][c] >= 0 || name.empty() || name.size() >= unistackbot_algorithm::kMaxResourceName)
			return controller_interface::CallbackReturn::ERROR;
		routes_[j][c] = static_cast<int>(i);
		cmd_iface_names_.push_back(name + "/" + channels[i]);
	}
	for (std::size_t i = 0; i < obs_interfaces_.size(); ++i) {
		if (obs_res_[i].empty() || obs_res_[i].size() >= unistackbot_algorithm::kMaxResourceName)
			return controller_interface::CallbackReturn::ERROR;
		if (obs_interfaces_[i].empty()) obs_interfaces_[i] = obs_kind_[i];
		if (obs_interfaces_[i].empty() || obs_interfaces_[i].size() >= unistackbot_algorithm::kMaxResourceName)
			return controller_interface::CallbackReturn::ERROR;
	}
	if (!estop_policies_.empty() && estop_policies_.size() != joints_.size())
		return controller_interface::CallbackReturn::ERROR;
	const std::array<std::string, 4> names{"hold_position", "zero_velocity", "zero_effort", "delegate_to_algorithm"};
	for (std::size_t j = 0; j < routes_.size(); ++j) {
		std::size_t index = 0;
		if (estop_policies_.empty()) {
			while (index < 3 && routes_[j][index] < 0) ++index;
		} else {
			index = std::find(names.begin(), names.end(), estop_policies_[j]) - names.begin();
			if (index == names.size() || (index < 3 && routes_[j][index] < 0))
				return controller_interface::CallbackReturn::ERROR;
		}
		policies_.push_back(static_cast<EstopPolicy>(index));
		delegated_ |= policies_.back() == EstopPolicy::Delegate;
	}
	obs_names_ = obs_res_;
	return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration UnifiedController::command_interface_configuration() const
{
	controller_interface::InterfaceConfiguration conf;
	conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
	conf.names = cmd_iface_names_;
	return conf;
}

controller_interface::InterfaceConfiguration UnifiedController::state_interface_configuration() const
{
	controller_interface::InterfaceConfiguration conf;
	conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
	auto add = [&](std::string name) {
		if (std::find(conf.names.begin(), conf.names.end(), name) == conf.names.end())
			conf.names.push_back(std::move(name));
	};
	for (std::size_t i = 0; i < obs_res_.size(); ++i) {
		add(obs_res_[i] + "/" + obs_interfaces_[i]);
		if (strict_health_) {
			add(obs_res_[i] + "/feedback_valid");
			add(obs_res_[i] + "/feedback_stamp");
		}
	}
	for (std::size_t i = 0; i < joints_.size(); ++i) {
		if (routes_[i][0] < 0) continue;
		add(joints_[i] + "/position");
		if (strict_health_) {
			add(joints_[i] + "/feedback_valid");
			add(joints_[i] + "/feedback_stamp");
		}
	}
	return conf;
}

controller_interface::CallbackReturn UnifiedController::on_configure(
	const rclcpp_lifecycle::State &)
{
	std::lock_guard<std::mutex> lock(lifecycle_io_);
	// 注: Humble 流程 = configure 成功后 CM 才认领接口 → 状态/命令接口定址在 on_activate
	if (runtime_ && runtime_->activated()) return controller_interface::CallbackReturn::ERROR;

	auto result = configureRuntime();
	if (result == controller_interface::CallbackReturn::SUCCESS) {
		flight_.reset();
		if (!configureFlight()) return controller_interface::CallbackReturn::ERROR;
		if (capacity_.execution_mode == ExecutionMode::kInlineRt) {
			namespace tune = unistackbot_common::rt_tune;
			const auto logger = get_node()->get_logger();
			if (const int rc = tune::lock_memory())
				RCLCPP_WARN(logger, "inline_rt mlockall: %s; check ulimit -l and memlock limits", std::strerror(rc));
			std::int64_t runtime, period;
			if (const int rc = tune::read_rt_throttle(runtime, period))
				RCLCPP_WARN(logger, "cannot read RT throttle: %s", std::strerror(rc));
			else if (runtime > 0)
				RCLCPP_INFO(logger, "RT throttle active: %lld/%lld us (read only)",
					static_cast<long long>(runtime), static_cast<long long>(period));
		}
		setupIo();
	}
	return result;
}

bool UnifiedController::configureFlight()
{
	auto node = get_node();
	try {
		if (!node->has_parameter("flight_recorder.enabled") ||
			!node->get_parameter("flight_recorder.enabled").as_bool()) return true;
		unistackbot_common::flight::FlightRecorderConfig cfg;
		cfg.host_name = node->get_name();
		cfg.algorithm_name = algorithm_name_;
		cfg.dt_s = dt_s_;
		cfg.cmd_names = cmd_iface_names_;
		for (std::size_t i = 0; i < obs_res_.size(); ++i)
			cfg.obs_names.push_back(obs_res_[i] + "/" + obs_interfaces_[i]);
		const auto integer = [&](const char * key, std::int64_t fallback) {
			return node->has_parameter(key) ? node->get_parameter(key).as_int() : fallback;
		};
		const auto capacity = integer("flight_recorder.capacity", cfg.capacity);
		const auto post = integer("flight_recorder.post_trigger_frames", cfg.default_post_trigger_frames);
		if (capacity <= 0 || post < 0) throw std::invalid_argument("invalid flight recorder window");
		cfg.capacity = capacity;
		cfg.default_post_trigger_frames = post;
		if (node->has_parameter("flight_recorder.output_dir"))
			cfg.output_dir = node->get_parameter("flight_recorder.output_dir").as_string();
		if (node->has_parameter("flight_recorder.lock_memory"))
			cfg.lock_memory = node->get_parameter("flight_recorder.lock_memory").as_bool();
		flight_obs_.resize(cfg.obs_names.size());
		flight_valid_.resize(cfg.obs_names.size());
		auto recorder = std::make_shared<unistackbot_common::flight::FlightRecorder>();
		if (!recorder->configure(std::move(cfg))) throw std::runtime_error("flight recorder setup failed");
		flight_ = std::move(recorder);
		previous_start_ = 0;
		recorded_estop_edge_ = estop_generation_.load() ? 0 : estop_edges_.load();
		previous_protection_ = false;
		return true;
	} catch (const std::exception & e) {
		RCLCPP_ERROR(node->get_logger(), "%s", e.what());
		return false;
	}
}

controller_interface::CallbackReturn UnifiedController::configureRuntime()
{
	// ── AlgorithmConfig 装配 (宿主参数映射: 见 D3-PAR-A 报告 §2) ──
	AlgorithmConfig cfg{};
	cfg.abi_version = unistackbot_algorithm::kAlgorithmAbiVersion;
	auto read_capacity = [&](const char * name, std::size_t & value) {
		if (!get_node()->has_parameter(name)) return true;
		const auto n = get_node()->get_parameter(name).get_parameter_value();
		if (n.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) return false;
		const auto count = n.get<int64_t>();
		if (count <= 0) return false;
		value = static_cast<std::size_t>(count);
		return true;
	};
	if ((!strict_health_ && health_mode_ != "derived_from_host_clock") ||
		!read_capacity("capacity.safety_resource_guard", capacity_.safety_resource_guard) ||
		!read_capacity("capacity.command_queue_depth", capacity_.command_queue_depth) ||
		!read_capacity("capacity.max_plan_results_per_cycle", capacity_.max_plan_results_per_cycle) ||
		!read_capacity("capacity.max_events_per_cycle", capacity_.max_events_per_cycle) ||
		std::max({cmd_iface_names_.size(), obs_res_.size(), ee_frames_.size()}) > capacity_.safety_resource_guard)
		return controller_interface::CallbackReturn::ERROR;
	last_refs_.assign(cmd_iface_names_.size(), 0.0);
	capacity_.resource_capacity = joints_.size();
	capacity_.observation_capacity = obs_res_.size();
	capacity_.end_effector_capacity = ee_frames_.size();
	capacity_.interface_ref_capacity = cmd_iface_names_.size();
	auto names = std::make_unique<unistackbot_algorithm::ResourceName[]>(joints_.size());
	std::vector<unistackbot_algorithm::EndEffectorBinding> frames(ee_frames_.size());
	std::vector<unistackbot_algorithm::ObservationBinding> bindings(obs_res_.size());
	telemetry_ = std::make_unique<TelemetryField[]>(obs_res_.size());
	cfg.command_resources = {names.get(), joints_.size()};
	std::vector<std::uint8_t> masks(joints_.size());
	for (std::size_t i = 0; i < routes_.size(); ++i)
		for (unsigned c = 0; c < 3; ++c)
			if (routes_[i][c] >= 0) masks[i] |= 1u << c;
	cfg.command_channel_masks = {masks.data(), masks.size()};
	cfg.end_effectors = {frames.data(), frames.size()};
	cfg.observation_bindings = {bindings.data(), bindings.size()};
	io_storage_.names.reset(new unistackbot_algorithm::ResourceName[joints_.size()]);
	io_storage_.direct_refs.resize(capacity_.interface_ref_capacity);
	io_storage_.targets.resize(frames.size());
	io_storage_.offsets.resize(frames.size());
	for (std::size_t i = 0; i < cfg.command_resources.count; ++i)
	{
		std::snprintf(names[i], unistackbot_algorithm::kMaxResourceName, "%s",
			joints_[i].c_str());
	}
	// EE 帧绑定 (参数 ee_frames; 双臂适配要求恰 2 = vendor 控制帧, 笛卡尔目标定义帧)

	for (std::size_t i = 0; i < frames.size(); ++i)
	{
		std::snprintf(frames[i].frame, unistackbot_algorithm::kMaxResourceName, "%s",
			ee_frames_[i].c_str());
	}
	// 观测绑定: 平行数组逐行 (resource/kind/unit 字符串 → 契约枚举)

	for (std::size_t i = 0; i < obs_res_.size(); ++i)
	{
		std::snprintf(bindings[i].interface_name, sizeof(bindings[i].interface_name), "%s", obs_interfaces_[i].c_str());
		std::snprintf(bindings[i].resource,
			unistackbot_algorithm::kMaxResourceName, "%s", obs_res_[i].c_str());
		setObservationType(bindings[i], obs_kind_[i], obs_unit_[i]);
	}

	cfg.dt_s = dt_s_;
	std::snprintf(cfg.model_path, unistackbot_algorithm::kMaxNameLen, "%s", model_path_.c_str());
	std::snprintf(cfg.private_config_path, unistackbot_algorithm::kMaxNameLen, "%s",
		private_config_path_.c_str());

	runtime_ = std::make_unique<AlgorithmRuntime>();
	std::string why;
	if (!configurePlugin(*runtime_, algorithm_name_, cfg, why, capacity_))
	{
		RCLCPP_ERROR(get_node()->get_logger(), "unified_controller: runtime configure 失败: %s",
			why.c_str());
		runtime_.reset();
		return controller_interface::CallbackReturn::ERROR;
	}
	RCLCPP_INFO(get_node()->get_logger(), "unified_controller: '%s' 已配置 (%zu 命令资源, %zu 观测绑定)",
		algorithm_name_.c_str(), cfg.command_resources.count, bindings.size());
	return controller_interface::CallbackReturn::SUCCESS;
}

void UnifiedController::setupIo()
{
	auto node = get_node();
	// Dump waits must not hold the lifecycle lock or serialize emergency callbacks.
	using Dump = std_srvs::srv::Trigger;
	using namespace unistackbot_common::flight;
	dump_group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
	dump_service_ = node->create_service<Dump>("~/dump_flight_recorder",
		[this](Dump::Request::SharedPtr, Dump::Response::SharedPtr res) {
			std::shared_ptr<FlightRecorder> recorder;
			std::uint64_t id;
			{
				std::lock_guard<std::mutex> lock(lifecycle_io_);
				recorder = flight_;
				if (!recorder) { res->message = "flight recorder disabled"; return; }
				if (!anchored_) { res->message = "host inactive"; return; }
				if (!recorder->requestDump(TriggerReason::kManual, 0, &id)) {
					res->message = "flight recorder busy";
					return;
				}
			}
			DumpResult result;
			res->success = recorder->waitDump(id, 5000, result);
			res->message = res->success ? "path=" + result.path + " frames=" + std::to_string(result.frames)
				: "flight recorder dump failed or timed out";
		}, rmw_qos_profile_services_default, dump_group_);
	estop_service_ = node->create_service<EmergencyStop>("~/emergency_stop",
		[this](EmergencyStop::Request::SharedPtr req, EmergencyStop::Response::SharedPtr res) {
			res->success = handleEmergencyStop(req->enable, res->message);
		});
	estop_subscription_ = node->create_subscription<std_msgs::msg::Bool>(estop_topic_, 10,
		[this](std_msgs::msg::Bool::SharedPtr msg) { onEmergencyStopTopic(msg->data); });
	// ~/command 点流 (reliable+KeepLast(1) 由 QoS override 预留给部署; 默认即可靠)
	cmd_sub_ = node->create_subscription<Command>(
		"~/command", rclcpp::QoS(1).reliable(),
		[this](const Command::SharedPtr msg) { handleCommand(msg); });
	// ~/submit_command (短服务; 同一受理处理器)
	submit_srv_ = node->create_service<SubmitCommand>(
		"~/submit_command",
		[this](const SubmitCommand::Request::SharedPtr req, SubmitCommand::Response::SharedPtr res) {
			auto empty_id = [](const auto & id) {
				return std::all_of(id.begin(), id.end(), [](auto b) { return b == 0; });
			};
			const auto & id = req->command.identity;
			if (!stopGeneration() && (empty_id(id.request_id) || empty_id(id.session_id) || !id.source_sequence)) {
				res->admission = 2;
				res->reason_code = static_cast<uint8_t>(unistackbot_algorithm::AdmissionReason::kInputInvalid);
				res->detail = "explicit request_id, session_id and source_sequence required";
				return;
			}
			handleSubmit(req->command, *res);
		});
	// ~/command_receipt (账本查询)
	receipt_srv_ = node->create_service<CommandReceipt>(
		"~/command_receipt",
		[this](const CommandReceipt::Request::SharedPtr req, CommandReceipt::Response::SharedPtr res) {
			std::lock_guard<std::mutex> lock(lifecycle_io_);
			unistackbot_algorithm::Uuid rid;
			uuidFromMsg(req->request_id, rid);
			unistackbot_controller::PlanLedgerEntry e;
			if (runtime_ != nullptr && runtime_->queryReceipt(rid, e))
			{
				res->state = e.state;
				res->final_state.error_code = static_cast<uint8_t>(e.final_state.error_code);
				res->final_state.finished = e.final_state.finished;
				res->final_state.reference_finished = e.final_state.reference_finished;
				res->final_state.target_reached = e.final_state.target_reached;
				res->final_state.sequence = e.final_state.module_sequence;
			}
			else
			{
				res->state = 6;   // UnknownEpoch / 未登记
				res->detail = "request_id not in ledger";
			}
		});
	// ~/recover (唯一恢复入口: 清保护 + kResume)
	recover_srv_ = node->create_service<Recover>(
		"~/recover",
		[this](const Recover::Request::SharedPtr req, Recover::Response::SharedPtr res) {
			std::lock_guard<std::mutex> lock(lifecycle_io_);
			(void)req;
			if (estop_active_) {
				res->reason = "emergency stop active; clear emergency_stop first";
				return;
			}
			if (stopGeneration() && stop_phase_state_.load() != 2) {
				res->reason = "emergency stop still in progress";
				return;
			}
			if (runtime_ == nullptr || !runtime_->activated())
			{
				res->accepted = false;
				res->reason = "runtime not activated";
				return;
			}
			for (std::size_t i = 0; i < obs_res_.size(); ++i) {
				if (!telemetry_[i].valid.load()) { res->reason = "invalid feedback"; return; }
			}
			// kResume 重试: kStopping→kStopped 过渡窗内 kReset 会被原库拒
			// (实测 recover 撞过渡 → A5/A6 连锁), 有界重试覆盖该窗
			AlgorithmCommand resume{};
			resume.type = unistackbot_algorithm::CommandType::kResume;
			resume.valid_for_ns = 1000000000ULL;
			bool accepted = false;
			std::string why = "resume rejected by adapter";
			for (int attempt = 0; attempt < 4 && !accepted; ++attempt)
			{
				for (int i = 0; i < 16; ++i)
				{
					resume.request_id.bytes[i] = static_cast<std::uint8_t>(0x40 + attempt);
				}
				const std::uint64_t ticket = runtime_->submitAsync(resume, stopGeneration());
				unistackbot_controller::AdmissionMailbox m;
				if (runtime_->waitAdmission(ticket, 2000, m) &&
					m.admission.kind == unistackbot_algorithm::AdmissionKind::kAccepted)
				{
					accepted = true;
					break;
				}
				why = m.detail.empty() ? "resume rejected (transition window?)" : m.detail;
				std::this_thread::sleep_for(std::chrono::milliseconds(500));
			}
			if (!accepted)
			{
				res->accepted = false;
				res->reason = why;
				return;
			}

			runtime_->clearProtection();
			consecutive_overruns_.store(0);
			stop_phase_state_.store(0);
			overrun_latched_.store(false);
			estop_generation_.store(0);
			res->accepted = true;
			res->mode_epoch = runtime_->lastEpoch();
			res->checklist_mask = 1;   // bit0 = 有效反馈 (本批简化位)
		});
	// ~/state (非 RT 发布, 取 runtime 缓存 + 最近参考帧)
	state_pub_ = std::make_shared<StatePublisher>(node->create_publisher<ControlState>(
		"~/state", rclcpp::QoS(1).reliable()));
	state_timer_ = node->create_wall_timer(std::chrono::nanoseconds(static_cast<int64_t>(1e9 / state_publish_rate_hz_)),
		[this]() { publishState(); });
}

bool UnifiedController::handleEmergencyStop(bool enable, std::string & message)
{
	std::lock_guard<std::mutex> lock(lifecycle_io_);
	if (enable) {
		// Preserve even a short assertion cleared between two update cycles.
		if (!estop_active_.exchange(true)) estop_edges_.fetch_add(1);
		if (!estop_generation_.load()) {
			stop_phase_state_.store(1);
			estop_generation_.store(++next_generation_);
			if (runtime_ && runtime_->activated()) {
				runtime_->latchProtection();
				runtime_->setHostStopTransaction(next_generation_);
			}
		}
		message = "emergency stop active; drive enable preserved";
	} else {
		message = estop_active_ ? "emergency stop cleared" : "emergency stop already cleared";
		estop_active_ = false;
		if (estop_generation_.load()) message += "; holding current state until /recover";
	}
	return true;
}

void UnifiedController::onEmergencyStopTopic(bool active)
{
	if (!active) return;  // A broadcast false never releases a stop.
	std::string message;
	handleEmergencyStop(true, message);
}

void UnifiedController::handleCommand(const Command::SharedPtr msg)
{
	if (!msg->identity.valid_for_ns) msg->identity.valid_for_ns = stream_ttl_ns_;
	if (!msg->identity.generated_ns)
		msg->identity.generated_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::steady_clock::now().time_since_epoch()).count();
	SubmitCommand::Response res;
	if (!handleSubmit(*msg, res))
	{
		RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
			"unified_controller: 点流命令被拒 (admission=%u reason=%u type=%u detail=%s)",
			static_cast<unsigned>(res.admission), static_cast<unsigned>(res.reason_code),
			static_cast<unsigned>(msg->cmd_type), res.detail.c_str());
	}
}

bool UnifiedController::handleSubmit(const Command & cmd, SubmitCommand::Response & res)
{
	std::lock_guard<std::mutex> lock(lifecycle_io_);
	if (stopGeneration()) {
		res.admission = 2;
		res.reason_code = static_cast<uint8_t>(unistackbot_algorithm::AdmissionReason::kSoftStop);
		res.detail = estop_generation_.load() ? "emergency stop latched" : "inline_rt_overrun";
		return false;
	}
	if (runtime_ == nullptr || !runtime_->activated())
	{
		res.admission = 2;
		res.reason_code = static_cast<uint8_t>(unistackbot_algorithm::AdmissionReason::kNotReady);
		res.detail = "runtime not activated";
		return false;
	}
	if (runtime_->protectionLatched() && cmd.cmd_type != static_cast<uint8_t>(unistackbot_algorithm::CommandType::kStop)) {
		res.admission = 2;
		res.reason_code = static_cast<uint8_t>(unistackbot_algorithm::AdmissionReason::kSoftStop);
		res.detail = "protection latched";
		return false;
	}
	const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
		std::chrono::steady_clock::now().time_since_epoch()).count();
	const auto stamp = cmd.identity.generated_ns;
	if (stamp <= 0 || stamp > now_ns || !cmd.identity.valid_for_ns ||
		static_cast<uint64_t>(now_ns - stamp) >= cmd.identity.valid_for_ns) {
		res.admission = 2;
		res.reason_code = static_cast<uint8_t>(unistackbot_algorithm::AdmissionReason::kExpired);
		res.detail = "invalid or expired monotonic timestamp/TTL";
		return false;
	}
	AlgorithmCommand out{};
	if (!buildAlgorithmCommand(cmd, out)) {
		res.detail = "invalid command shape, resource name or unclaimed channel";
		res.admission = 2;
		res.reason_code = static_cast<uint8_t>(unistackbot_algorithm::AdmissionReason::kInputInvalid);
		return false;
	}
	const std::uint64_t ticket = runtime_->submitAsync(out);
	unistackbot_controller::AdmissionMailbox m;
	if (!runtime_->waitAdmission(ticket, 2000, m))
	{
		res.admission = 2;
		res.reason_code = static_cast<uint8_t>(unistackbot_algorithm::AdmissionReason::kCapacity);   // 宿主受理等待超时: 契约域B 无 Timeout 档, 以 Capacity 表达容量/时限不可达
		res.detail = "admission wait timeout";
		return false;
	}
	res.admission = static_cast<uint8_t>(m.admission.kind);
	res.reason_code = m.admission.kind == unistackbot_algorithm::AdmissionKind::kAccepted
		? 0
		: static_cast<uint8_t>(m.admission.reason);
	res.module_sequence = m.admission.module_sequence;
	res.mode_epoch = m.mode_epoch;
	res.detail = m.detail;
	return m.admission.kind == unistackbot_algorithm::AdmissionKind::kAccepted;
}

bool UnifiedController::buildAlgorithmCommand(const Command & msg, AlgorithmCommand & out)
{
	if (msg.cmd_type >= unistackbot_algorithm::kCommandTypeCount ||
		msg.direct_refs.size() > io_storage_.direct_refs.size()) return false;
	for (size_t i = 0; i < msg.direct_refs.size(); ++i) {
		const auto & ref = msg.direct_refs[i];
		const auto it = std::find(joints_.begin(), joints_.end(), ref.resource);
		const auto j = static_cast<size_t>(it - joints_.begin());
		if (it == joints_.end() || ref.channel >= 3 || ref.element || routes_[j][ref.channel] < 0)
			return false;
		io_storage_.direct_refs[i] = {j, ref.channel, ref.element, ref.value, ref.feedforward};
	}
	out.direct_refs = {io_storage_.direct_refs.data(), msg.direct_refs.size()};
	out.type = static_cast<unistackbot_algorithm::CommandType>(msg.cmd_type);
	uuidFromMsg(msg.identity.request_id, out.request_id);
	uuidFromMsg(msg.identity.session_id, out.session_id);
	out.source_sequence = msg.identity.source_sequence;
	out.generated_ns = static_cast<std::uint64_t>(msg.identity.generated_ns);
	out.valid_for_ns = msg.identity.valid_for_ns;
	out.speed_rate = msg.speed_rate;
	out.mode = msg.mode;
	if (msg.joint_targets.size() > joints_.size() || msg.values.size() > joints_.size() ||
		msg.ee_targets.size() > ee_frames_.size() || msg.ee_offsets.size() > ee_frames_.size()) return false;
	for (std::size_t i = 0; i < msg.joint_targets.size(); ++i) {
		if (out.type == unistackbot_algorithm::CommandType::kJointServo) {
			const auto it = std::find(joints_.begin(), joints_.end(), msg.joint_targets[i]);
			if (it == joints_.end() || routes_[it - joints_.begin()][0] < 0) return false;
		}
		if (msg.joint_targets[i].size() >= unistackbot_algorithm::kMaxResourceName) return false;
		std::strcpy(io_storage_.names[i], msg.joint_targets[i].c_str());
	}
	out.joint_targets = {io_storage_.names.get(), msg.joint_targets.size()};
	out.values = {msg.values.data(), msg.values.size()};
	out.ee_targets = {io_storage_.targets.data(), msg.ee_targets.size()};
	for (std::size_t i = 0; i < msg.ee_targets.size(); ++i)
	{
		const auto & t = msg.ee_targets[i];
		std::size_t idx = ee_frames_.size();
		for (std::size_t k = 0; k < ee_frames_.size(); ++k)
		{
			if (ee_frames_[k] == t.frame)
			{
				idx = k;
				break;
			}
		}
		if (idx == ee_frames_.size())
		{
			return false;
		}
		io_storage_.targets[i].end_effector_index = idx;
		for (int k = 0; k < 3; ++k)
		{
			io_storage_.targets[i].position[k] = t.position[k];
		}
		for (int k = 0; k < 4; ++k)
		{
			io_storage_.targets[i].quaternion[k] = t.quaternion[k];   // [x,y,z,w]
		}
	}
	out.ee_offsets = {io_storage_.offsets.data(), msg.ee_offsets.size()};
	for (std::size_t i = 0; i < msg.ee_offsets.size(); ++i) {
		const auto & src = msg.ee_offsets[i];
		auto it = std::find(ee_frames_.begin(), ee_frames_.end(), src.frame);
		if (it == ee_frames_.end()) return false;
		auto & dst = io_storage_.offsets[i];
		dst.end_effector_index = it - ee_frames_.begin();
		std::copy(src.xyz.begin(), src.xyz.end(), dst.xyz);
		std::copy(src.rpy.begin(), src.rpy.end(), dst.rpy);
	}
	std::copy(msg.linear.begin(), msg.linear.end(), out.linear);
	std::copy(msg.twist.begin(), msg.twist.end(), out.twist);
	out.mode_epoch = msg.identity.mode_epoch;
	out.plan_duration_s = msg.plan_duration_s;
	out.tcp_frame = msg.tcp_frame;
	if (msg.cmd_type == static_cast<uint8_t>(unistackbot_algorithm::CommandType::kCancelPlan))
	{
		uuidFromMsg(msg.cancel_target, out.cancel_target);
	}
	return true;
}

bool UnifiedController::buildObservationView(ObservationView & view)
{
	auto & fields = runtime_->observationSlot().fields;
	view = {};
	view.fields = {fields.data(), fields.size()};
	view.snapshot_id = ++observation_snapshot_counter_;
	view.anchor_valid = true;
	const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
		std::chrono::steady_clock::now().time_since_epoch()).count();
	for (std::size_t i = 0; i < fields.size(); ++i) {
		auto & f = fields[i];
		f.value = state_refs_[obs_row_state_idx_[i]].get().get_value();
		f.supported = true;
		f.valid = std::isfinite(f.value);
		f.stamp_ns = now;
		if (strict_health_) {
			const double stamp = state_refs_[obs_row_stamp_idx_[i]].get().get_value() * 1e9;
			const bool stamp_ok = stamp >= 0 && stamp < 0x1p64;
			const double health = state_refs_[obs_row_valid_idx_[i]].get().get_value();
			f.valid = f.valid && stamp_ok && std::isfinite(health) && health > 0.5;
			f.stamp_ns = stamp_ok ? static_cast<std::uint64_t>(stamp) : 0;
		}
		if (flight_) {
			flight_obs_[i] = f.value;
			flight_valid_[i] = f.valid;
		}
		f.sample_id = f.stamp_ns;
		view.anchor_valid &= f.valid;
		telemetry_[i].value.store(f.value, std::memory_order_relaxed);
		telemetry_[i].valid.store(f.valid, std::memory_order_relaxed);
		telemetry_[i].stamp.store(f.stamp_ns, std::memory_order_relaxed);
	}
	return true;
}

controller_interface::CallbackReturn UnifiedController::on_activate(const rclcpp_lifecycle::State &)
{
	std::lock_guard<std::mutex> lock(lifecycle_io_);
	if (runtime_ == nullptr)
	{
		return controller_interface::CallbackReturn::ERROR;
	}
	// deactivate releases the plugin. Rebuild its inactive configuration before anchoring.
	if (!runtime_->configured() && configureRuntime() != controller_interface::CallbackReturn::SUCCESS)
		return controller_interface::CallbackReturn::ERROR;
	if (!flight_ && !configureFlight()) return controller_interface::CallbackReturn::ERROR;
	// 状态接口定址 (Humble: configure 成功后 CM 已认领 → 此处引用可达)
	state_refs_.clear();
	state_ref_names_.clear();
	if (state_interfaces_.size() != state_interface_configuration().names.size())
	{
		RCLCPP_ERROR(get_node()->get_logger(), "unified_controller: 状态接口到手数 %zu != 预期 %zu",
			state_interfaces_.size(), state_interface_configuration().names.size());
		return controller_interface::CallbackReturn::ERROR;
	}
	for (const auto & s : state_interfaces_)
	{
		state_ref_names_.push_back(s.get_name());
		state_refs_.push_back(std::cref(s));
	}
	// 绑定行 → 状态接口索引映射 (fields[i] 按绑定行序取值; 行名 = 资源/kind)
	// strict 模式要求每一行均有健康接口。
	obs_row_valid_idx_.assign(obs_res_.size(), -1);
	obs_row_stamp_idx_.assign(obs_res_.size(), -1);
	obs_row_state_idx_.assign(obs_res_.size(), -1);
	for (std::size_t i = 0; i < obs_res_.size(); ++i)
	{
		// [RC-02] 健康行映射 (feedback_valid/feedback_stamp; 不存在 = -1)
		const std::string want_v = obs_res_[i] + "/feedback_valid";
		const std::string want_t = obs_res_[i] + "/feedback_stamp";
		for (std::size_t k = 0; k < state_ref_names_.size(); ++k)
		{
			if (obs_row_valid_idx_[i] < 0 && state_ref_names_[k] == want_v)
			{
				obs_row_valid_idx_[i] = static_cast<long>(k);
			}
			if (obs_row_stamp_idx_[i] < 0 && state_ref_names_[k] == want_t)
			{
				obs_row_stamp_idx_[i] = static_cast<long>(k);
			}
		}
		const std::string want = obs_res_[i] + "/" + obs_interfaces_[i];
		for (std::size_t k = 0; k < state_ref_names_.size(); ++k)
		{
			if (state_ref_names_[k] == want)
			{
				obs_row_state_idx_[i] = static_cast<long>(k);
				break;
			}
		}
		if (obs_row_state_idx_[i] < 0 || (strict_health_ &&
			(obs_row_valid_idx_[i] < 0 || obs_row_stamp_idx_[i] < 0))) return controller_interface::CallbackReturn::ERROR;
	}
	loan_indices_.clear();
	for (std::size_t i = 0; i < cmd_iface_names_.size(); ++i) {
		const auto & name = cmd_iface_names_[i];
		auto it = std::find_if(command_interfaces_.begin(), command_interfaces_.end(),
			[&](auto & loan){return loan.get_name() == name;});
		if (it == command_interfaces_.end()) return controller_interface::CallbackReturn::ERROR;
		loan_indices_.push_back(it - command_interfaces_.begin());
		last_refs_[i] = 0;
		if (it->get_interface_name() == "position") {
			auto pos = std::find(state_ref_names_.begin(), state_ref_names_.end(), name);
			if (pos == state_ref_names_.end()) return controller_interface::CallbackReturn::ERROR;
			last_refs_[i] = state_refs_[pos-state_ref_names_.begin()].get().get_value();
			if (!std::isfinite(last_refs_[i])) return controller_interface::CallbackReturn::ERROR;
		}
	}
	estop_hold_refs_.resize(last_refs_.size());
	position_indices_.assign(joints_.size(), -1);
	health_indices_.assign(joints_.size(), -1);
	stamp_indices_.assign(joints_.size(), -1);
	for (std::size_t j = 0; j < joints_.size(); ++j) {
		if (routes_[j][0] < 0) continue;
		auto pos = std::find(state_ref_names_.begin(), state_ref_names_.end(), joints_[j] + "/position");
		if (pos == state_ref_names_.end()) return controller_interface::CallbackReturn::ERROR;
		position_indices_[j] = pos - state_ref_names_.begin();
		if (!strict_health_) continue;
		auto health = std::find(state_ref_names_.begin(), state_ref_names_.end(), joints_[j] + "/feedback_valid");
		auto stamp = std::find(state_ref_names_.begin(), state_ref_names_.end(), joints_[j] + "/feedback_stamp");
		if (health == state_ref_names_.end() || stamp == state_ref_names_.end())
			return controller_interface::CallbackReturn::ERROR;
		health_indices_[j] = health - state_ref_names_.begin();
		stamp_indices_[j] = stamp - state_ref_names_.begin();
	}
	captured_generation_ = 0;
	refs_valid_ = true;
	// 锚定观测 → runtime activate
	ObservationView anchor;
	if (!buildObservationView(anchor))
	{
		RCLCPP_ERROR(get_node()->get_logger(), "unified_controller: 锚定观测装配失败");
		return controller_interface::CallbackReturn::ERROR;
	}
	std::string why;
	if (!runtime_->activate(anchor, why))
	{
		RCLCPP_ERROR(get_node()->get_logger(), "unified_controller: activate 失败: %s", why.c_str());
		return controller_interface::CallbackReturn::ERROR;
	}
	// A broadcast received in standby must also protect a later handover.
	consecutive_overruns_.store(0);
	if (const auto generation = stopGeneration()) {
		stop_phase_state_.store(1);
		runtime_->latchProtection();
		runtime_->setHostStopTransaction(generation);
	}
	anchored_ = true;
	RCLCPP_INFO(get_node()->get_logger(), "unified_controller: 激活 (非零锚定, 首参考=保持实测位)");
	return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn UnifiedController::on_deactivate(
	const rclcpp_lifecycle::State &)
{
	std::lock_guard<std::mutex> lock(lifecycle_io_);
	if (runtime_ != nullptr && runtime_->activated())
	{
		unistackbot_algorithm::DeactivateRequest req{};
		req.allow_brake = true;
		req.phase_deadline_ns = 2000000000ULL;
		std::string why;
		if (!runtime_->deactivate(req, why))
		{
			// 超时保留所有权: 控制器 deactivated 但 runtime 对象在位 (可再次 activate 重试)
			RCLCPP_ERROR(get_node()->get_logger(), "unified_controller: 停用未完成 (%s)——对象保留",
				why.c_str());
			anchored_ = false;
			return controller_interface::CallbackReturn::ERROR;
		}
	}
	anchored_ = false;
	if (flight_) {
		flight_->stop();
		flight_.reset();
	}
	refs_valid_ = false;
	return controller_interface::CallbackReturn::SUCCESS;
}

void UnifiedController::captureStop(std::uint64_t generation)
{
	// All static policies preserve position where present and zero dynamic channels.
	std::fill(estop_hold_refs_.begin(), estop_hold_refs_.end(), 0.);
	for (std::size_t j = 0; j < routes_.size(); ++j) {
		// A late delegate gets a static fallback until it supplies a braking frame.
		if (policies_[j] == EstopPolicy::Delegate && generation != kOverrunStop) continue;
		const int slot = routes_[j][0];
		if (slot >= 0) {
			const double pos = state_refs_[position_indices_[j]].get().get_value();
			const long health = health_indices_[j];
			bool valid = true;
			if (health >= 0) {
				const double flag = state_refs_[health].get().get_value();
				const double stamp = state_refs_[stamp_indices_[j]].get().get_value() * 1e9;
				valid = std::isfinite(flag) && flag > .5 && stamp >= 0 && stamp < 0x1p64;
			}
			estop_hold_refs_[slot] = valid && std::isfinite(pos) ? pos : last_refs_[slot];
		}
		for (int index : routes_[j])
			if (index >= 0) last_refs_[index] = estop_hold_refs_[index];
	}
	captured_generation_ = generation;
	if (!delegated_) stop_phase_state_.store(2);
}

void UnifiedController::recordFlight(std::uint64_t start, std::uint64_t generation)
{
	using namespace unistackbot_common::flight;
	const bool active = generation && estop_active_.load();
	const bool protection = generation || runtime_->protectionLatched();
	// Align the trigger with the first RT output that actually sees the latch.
	const auto edge = estop_edges_.load();
	if (generation && edge != recorded_estop_edge_) {
		recorded_estop_edge_ = edge;
		flight_->requestDump(TriggerReason::kEmergencyStop, flight_->postFrames());
	} else if (protection && !previous_protection_ && !generation && !estop_generation_.load())
		flight_->requestDump(TriggerReason::kProtectionLatched, flight_->postFrames());
	previous_protection_ = protection;
	FrameHeader frame{};
	frame.stamp_ns = start;
	frame.period_ns = previous_start_ ? start - previous_start_ : 0;
	previous_start_ = start;
	frame.controller_state = static_cast<std::uint8_t>(runtime_->lastState());
	frame.stop_phase_state = stop_phase_state_.load();
	frame.flags = (anchored_ ? 1 : 0) | (active ? 2 : 0) | (generation ? 4 : 0) | (protection ? 8 : 0);
	frame.exec_ns = capacity_.execution_mode == ExecutionMode::kInlineRt ? inline_exec_ns_ : monotonicNs() - start;
	flight_->record(frame, flight_obs_.data(), flight_valid_.data(), last_refs_.data());
}

controller_interface::return_type UnifiedController::update(const rclcpp::Time &,
	const rclcpp::Duration &)
{
	if (runtime_ == nullptr || !runtime_->activated())
	{
		// 未激活: 持当前命令值 (不跳零)
		return controller_interface::return_type::OK;
	}
	const auto start = flight_ ? monotonicNs() : 0;
	auto & view = runtime_->observationSlot().meta;
	const bool observed = buildObservationView(view);
	unistackbot_algorithm::CycleOutput out{};
	std::uint64_t frame_generation = 0;
	bool available = false;
	if (capacity_.execution_mode == ExecutionMode::kInlineRt) {
		inline_exec_ns_ = 0;
		const auto cpu_start = threadCpuNs();
		available = observed && runtime_->rtStepInline(view, out, &frame_generation, &inline_exec_ns_);
		const auto cpu_end = threadCpuNs();
		if (capacity_.inline_rt_budget_ns && inline_exec_ns_ > capacity_.inline_rt_budget_ns) {
			last_overrun_wall_ns_.store(inline_exec_ns_, std::memory_order_relaxed);
			last_overrun_cpu_ns_.store(cpu_start && cpu_end >= cpu_start ? cpu_end - cpu_start : 0,
				std::memory_order_relaxed);
			overrun_count_.fetch_add(1, std::memory_order_release);
			const auto streak = consecutive_overruns_.fetch_add(1) + 1;
			if (latch_hold_ && streak >= overrun_limit_ && !stopGeneration()) {
				overrun_latched_.store(true);
				runtime_->latchProtection();
				stop_phase_state_.store(1);
				runtime_->requestWatchdogStop(kOverrunStop);
			}
		} else {
			consecutive_overruns_.store(0);
		}
	} else {
		if (observed) runtime_->rtPublishObservation();
		available = runtime_->rtTakeOutput(out, &frame_generation);
	}
	const auto generation = stopGeneration();
	if (generation && generation != captured_generation_) captureStop(generation);
	if (!generation) captured_generation_ = 0;
	const auto emergency = generation == kOverrunStop ? 0 : generation;
	if (available && frame_generation == generation &&
		(!generation || (delegated_ && out.output_class != unistackbot_algorithm::OutputClass::kNormal))) {
		bool valid = true;
		for (std::size_t i = 0; i < out.refs.count; ++i) {
			const auto & ref = out.refs[i];
			if (ref.resource_index >= routes_.size() || ref.channel >= 3 || ref.element ||
				routes_[ref.resource_index][ref.channel] < 0 || !std::isfinite(ref.value)) {
				valid = false;
				break;
			}
		}
		if (!valid) {
			runtime_->latchProtection();
			if (!generation) {
				if (flight_) recordFlight(start, emergency);
				return controller_interface::return_type::ERROR;
			}
		} else if (!runtime_->protectionLatched() || out.output_class != unistackbot_algorithm::OutputClass::kNormal) {
			for (std::size_t i = 0; i < out.refs.count; ++i) {
				const auto & ref = out.refs[i];
				if (!generation || policies_[ref.resource_index] == EstopPolicy::Delegate)
					last_refs_[routes_[ref.resource_index][ref.channel]] = ref.value;
			}
			if (generation && out.state == unistackbot_algorithm::AlgorithmState::kHolding && stop_phase_state_.load() == 1)
				stop_phase_state_.store(2);
		}
	}
	// 参考下发 (激活期每拍写"保持/参考", 驱动器看门狗永远有帧)
	if (refs_valid_)
	{
		for (std::size_t i = 0; i < command_interfaces_.size() && i < last_refs_.size(); ++i)
		{
			command_interfaces_[loan_indices_[i]].set_value(last_refs_[i]);
		}
	}
	if (flight_) recordFlight(start, emergency);
	return controller_interface::return_type::OK;
}

void UnifiedController::publishState()
{
	std::lock_guard<std::mutex> lock(lifecycle_io_);
	if (state_pub_ == nullptr || !state_pub_->trylock())
	{
		return;
	}
	const auto count = overrun_count_.load(std::memory_order_acquire);
	if (count != reported_overruns_) {
		RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
			"inline_rt deadline exceeded: %llu total wall_us=%.3f cpu_us=%.3f",
			static_cast<unsigned long long>(count), last_overrun_wall_ns_.load() / 1e3,
			last_overrun_cpu_ns_.load() / 1e3);
		reported_overruns_ = count;
	}
	ControlState & s = state_pub_->msg_;
	s.controller_state = static_cast<uint8_t>(runtime_ != nullptr
		? runtime_->lastState()
		: unistackbot_algorithm::AlgorithmState::kReady);
	s.configured_ok = runtime_ != nullptr && runtime_->configured();
	s.anchored = anchored_;
	s.mode_epoch = runtime_ != nullptr ? runtime_->lastEpoch() : 0;
	s.reference_sequence = 0;   // 随参考帧更新 (本批简化: 账本/状态发布不含参考序细节)
	s.observation_names = obs_names_;
	s.observation_values.resize(obs_names_.size());
	// 观测快照 (最近一拍 RT 侧值经缓存; 本批以当前接口值填充)
	s.observation_valid.assign(obs_names_.size(), true);
	s.observation_stamps_ns.assign(obs_names_.size(), 0);
	s.joint_positions.clear();
	s.joint_velocities.clear();
	s.joint_efforts.clear();
	for (std::size_t i = 0; i < obs_res_.size(); ++i) {
		s.observation_valid[i] = telemetry_[i].valid.load();
		s.observation_stamps_ns[i] = telemetry_[i].stamp.load();
		const auto value = telemetry_[i].value.load();
		s.observation_values[i] = value;
		if (obs_interfaces_[i] == "position") s.joint_positions.push_back(value);
		if (obs_interfaces_[i] == "velocity") s.joint_velocities.push_back(value);
		if (obs_interfaces_[i] == "effort") s.joint_efforts.push_back(value);
	}
	s.stop_phase_state = stop_phase_state_.load();
	s.protection_latched = stopGeneration() || (runtime_ && runtime_->protectionLatched());
	s.protection_reason = s.protection_latched ? "algorithm host protection" : "";
	if (overrun_latched_.load()) s.protection_reason = "inline_rt_overrun";
	if (estop_generation_.load()) s.protection_reason = estop_active_ ? "emergency_stop_active" : "emergency_stop_latched";
	state_pub_->unlockAndPublish();
}

}  // namespace unistackbot_controller

PLUGINLIB_EXPORT_CLASS(unistackbot_controller::UnifiedController,
	controller_interface::ControllerInterface)
