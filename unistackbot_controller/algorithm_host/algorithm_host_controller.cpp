#include "algorithm_host/algorithm_host_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>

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
using unistackbot_algorithm::FieldKind;
using unistackbot_algorithm::Unit;

namespace
{
void uuidFromMsg(const std::array<uint8_t, 16> & in, unistackbot_algorithm::Uuid & out)
{
	std::memcpy(out.bytes, in.data(), 16);
}

constexpr std::size_t kBindPerJoint = 1;   // 本批绑定 = 每关节 position (腰额外 vel 见下)
}   // namespace

controller_interface::CallbackReturn AlgorithmHost::on_init()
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
	get_str("algorithm", algorithm_name_, "");
	if (algorithm_name_.empty())
	{
		RCLCPP_ERROR(node->get_logger(), "algorithm_host: 缺 algorithm 参数 (pluginlib 名)");
		return controller_interface::CallbackReturn::ERROR;
	}
	// model_path 可选 (joint_position_adapter 类插件仅用 private_config_path;
	// 需要模型的算法——如 arm_controller_adapter——由插件 configure 自行校验拒启)
	(void)get_str("model_path", model_path_, "");
	if (!get_str("private_config_path", private_config_path_, ""))
	{
		RCLCPP_ERROR(node->get_logger(), "algorithm_host: 缺 private_config_path");
		return controller_interface::CallbackReturn::ERROR;
	}
	dt_s_ = get_double("dt_s", 0.002);
	get_str("command_interface", command_iface_, "position");
	joints_ = get_vec("command_resources");
	ee_frames_ = get_vec("end_frames");
	obs_res_ = get_vec("observation_bindings.resource");
	obs_kind_ = get_vec("observation_bindings.kind");
	obs_unit_ = get_vec("observation_bindings.unit");
	if (joints_.empty())
	{
		RCLCPP_ERROR(node->get_logger(), "algorithm_host: 缺 command_resources (认领序)");
		return controller_interface::CallbackReturn::ERROR;
	}
	if (obs_res_.size() != obs_kind_.size() || obs_res_.size() != obs_unit_.size())
	{
		RCLCPP_ERROR(node->get_logger(), "algorithm_host: observation_bindings 平行数组长度不一致");
		return controller_interface::CallbackReturn::ERROR;
	}
	// 命令接口名 (认领序)
	for (const auto & j : joints_)
	{
		cmd_iface_names_.push_back(j + "/" + command_iface_);
	}
	// 观测绑定序 = observation_bindings.resource 逐行; 纯观测资源 (不在命令面) 单列
	obs_names_ = obs_res_;
	for (const auto & r : obs_res_)
	{
		if (std::find(joints_.begin(), joints_.end(), r) == joints_.end() &&
			std::find(obs_only_res_.begin(), obs_only_res_.end(), r) == obs_only_res_.end())
		{
			obs_only_res_.push_back(r);
		}
	}
	return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration AlgorithmHost::command_interface_configuration() const
{
	controller_interface::InterfaceConfiguration conf;
	conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
	conf.names = cmd_iface_names_;
	return conf;
}

controller_interface::InterfaceConfiguration AlgorithmHost::state_interface_configuration() const
{
	controller_interface::InterfaceConfiguration conf;
	conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
	for (const auto & j : joints_)
	{
		conf.names.push_back(j + "/position");
		conf.names.push_back(j + "/velocity");
		conf.names.push_back(j + "/effort");
	}
	for (const auto & j : obs_only_res_)
	{
		conf.names.push_back(j + "/position");
		conf.names.push_back(j + "/velocity");
	}
	// [RC-02] 健康伴生接口 (RobotSystem D2 导出): 存在才认领 (kinematic 后端无——
	// 不硬需求, 行级回退 valid 按数值接口存在性)
	for (const auto & j : joints_)
	{
		conf.names.push_back(j + "/feedback_valid");
		conf.names.push_back(j + "/feedback_stamp");
	}
	for (const auto & j : obs_only_res_)
	{
		conf.names.push_back(j + "/feedback_valid");
		conf.names.push_back(j + "/feedback_stamp");
	}
	return conf;
}

controller_interface::CallbackReturn AlgorithmHost::on_configure(
	const rclcpp_lifecycle::State &)
{
	// 注: Humble 流程 = configure 成功后 CM 才认领接口 → 状态/命令接口定址在 on_activate
	last_refs_.assign(cmd_iface_names_.size(), 0.0);

	// ── AlgorithmConfig 装配 (宿主参数映射: 见 D3-PAR-A 报告 §2) ──
	AlgorithmConfig cfg{};
	cfg.abi_version = unistackbot_algorithm::kAlgorithmAbiVersion;
	cfg.command_resource_count = joints_.size() <= unistackbot_algorithm::kMaxResources
		? joints_.size()
		: unistackbot_algorithm::kMaxResources;
	for (std::size_t i = 0; i < cfg.command_resource_count; ++i)
	{
		std::snprintf(cfg.command_resources[i], unistackbot_algorithm::kMaxResourceName, "%s",
			joints_[i].c_str());
	}
	// EE 帧绑定 (参数 ee_frames; 双臂适配要求恰 2 = vendor 控制帧, 笛卡尔目标定义帧)
	cfg.end_effector_count = std::min(ee_frames_.size(), unistackbot_algorithm::kMaxEndEffectors);
	for (std::size_t i = 0; i < cfg.end_effector_count; ++i)
	{
		std::snprintf(cfg.end_effectors[i].frame, unistackbot_algorithm::kMaxResourceName, "%s",
			ee_frames_[i].c_str());
	}
	// 观测绑定: 平行数组逐行 (resource/kind/unit 字符串 → 契约枚举)
	std::size_t b = 0;
	for (std::size_t i = 0; i < obs_res_.size() && b < unistackbot_algorithm::kMaxObsFields; ++i)
	{
		std::snprintf(cfg.observation_bindings[b].resource,
			unistackbot_algorithm::kMaxResourceName, "%s", obs_res_[i].c_str());
		cfg.observation_bindings[b].kind = obs_res_[i].empty() ? FieldKind::kPosition
			: (obs_kind_[i] == "velocity" ? FieldKind::kVelocity
			: (obs_kind_[i] == "effort" ? FieldKind::kEffort
			: (obs_kind_[i] == "discrete" ? FieldKind::kDiscrete
			: (obs_kind_[i] == "raw" ? FieldKind::kRaw : FieldKind::kPosition))));
		cfg.observation_bindings[b].unit =
			obs_unit_[i] == "metre" ? Unit::kMetre
			: obs_unit_[i] == "metre_per_s" ? Unit::kMetrePerS
			: obs_unit_[i] == "nm" ? Unit::kNm
			: obs_unit_[i] == "newton" ? Unit::kNewton
			: obs_unit_[i] == "count" ? Unit::kCount
			: obs_unit_[i] == "raw" ? Unit::kRawUnit
			: obs_unit_[i] == "rad_per_s" ? Unit::kRadPerS
			: Unit::kRad;
		++b;
	}
	cfg.observation_binding_count = b;
	cfg.dt_s = dt_s_;
	std::snprintf(cfg.model_path, unistackbot_algorithm::kMaxNameLen, "%s", model_path_.c_str());
	std::snprintf(cfg.private_config_path, unistackbot_algorithm::kMaxNameLen, "%s",
		private_config_path_.c_str());

	runtime_ = std::make_unique<AlgorithmRuntime>();
	std::string why;
	runtime_->setEventCallback([this](const unistackbot_algorithm::EventOut & e) {
		if (e.code == 5)
		{
			protection_latched_ = true;
			protection_reason_ = e.detail;
		}
	});
	if (!runtime_->configure(algorithm_name_, cfg, why))
	{
		RCLCPP_ERROR(get_node()->get_logger(), "algorithm_host: runtime configure 失败: %s",
			why.c_str());
		runtime_.reset();
		return controller_interface::CallbackReturn::ERROR;
	}
	setupIo();
	RCLCPP_INFO(get_node()->get_logger(), "algorithm_host: '%s' 已配置 (%zu 命令资源, %zu 观测绑定)",
		algorithm_name_.c_str(), cfg.command_resource_count, cfg.observation_binding_count);
	return controller_interface::CallbackReturn::SUCCESS;
}

void AlgorithmHost::setupIo()
{
	auto node = get_node();
	// ~/command 点流 (reliable+KeepLast(1) 由 QoS override 预留给部署; 默认即可靠)
	cmd_sub_ = node->create_subscription<Command>(
		"~/command", rclcpp::QoS(1).reliable(),
		[this](const Command::SharedPtr msg) { handleCommand(msg); });
	// ~/submit_command (短服务; 同一受理处理器)
	submit_srv_ = node->create_service<SubmitCommand>(
		"~/submit_command",
		[this](const SubmitCommand::Request::SharedPtr req, SubmitCommand::Response::SharedPtr res) {
			handleSubmit(req->command, *res);
		});
	// ~/command_receipt (账本查询)
	receipt_srv_ = node->create_service<CommandReceipt>(
		"~/command_receipt",
		[this](const CommandReceipt::Request::SharedPtr req, CommandReceipt::Response::SharedPtr res) {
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
			(void)req;
			if (runtime_ == nullptr || !runtime_->activated())
			{
				res->accepted = false;
				res->reason = "runtime not activated";
				return;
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
				const std::uint64_t ticket = runtime_->submitAsync(resume);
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
			protection_latched_ = false;
			protection_reason_.clear();
			res->accepted = true;
			res->mode_epoch = runtime_->lastEpoch();
			res->checklist_mask = 1;   // bit0 = 有效反馈 (本批简化位)
		});
	// ~/state @20Hz (非 RT 发布, 取 runtime 缓存 + 最近参考帧)
	state_pub_ = std::make_shared<StatePublisher>(node->create_publisher<ControlState>(
		"~/state", rclcpp::QoS(1).reliable()));
	state_timer_ = node->create_wall_timer(std::chrono::milliseconds(50),
		[this]() { publishState(); });
}

void AlgorithmHost::handleCommand(const Command::SharedPtr msg)
{
	SubmitCommand::Response res;
	if (!handleSubmit(*msg, res))
	{
		RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
			"algorithm_host: 点流命令被拒 (admission=%u reason=%u type=%u detail=%s)",
			static_cast<unsigned>(res.admission), static_cast<unsigned>(res.reason_code),
			static_cast<unsigned>(msg->cmd_type), res.detail.c_str());
	}
}

bool AlgorithmHost::handleSubmit(const Command & cmd, SubmitCommand::Response & res)
{
	if (runtime_ == nullptr || !runtime_->activated())
	{
		res.admission = 2;
		res.reason_code = static_cast<uint8_t>(unistackbot_algorithm::AdmissionReason::kNotReady);
		res.detail = "runtime not activated";
		return false;
	}
	AlgorithmCommand out;
	buildAlgorithmCommand(cmd, out);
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

void AlgorithmHost::buildAlgorithmCommand(const Command & msg, AlgorithmCommand & out) const
{
	out.type = static_cast<unistackbot_algorithm::CommandType>(msg.cmd_type);
	uuidFromMsg(msg.identity.request_id, out.request_id);
	uuidFromMsg(msg.identity.session_id, out.session_id);
	out.source_sequence = msg.identity.source_sequence;
	out.generated_ns = static_cast<std::uint64_t>(msg.identity.generated_ns);
	out.valid_for_ns = msg.identity.valid_for_ns;
	out.speed_rate = msg.speed_rate;
	out.mode = msg.mode;
	out.joint_target_count = std::min(msg.joint_targets.size(),
		unistackbot_algorithm::kMaxResources);
	for (std::size_t i = 0; i < out.joint_target_count; ++i)
	{
		std::snprintf(out.joint_targets[i], unistackbot_algorithm::kMaxResourceName, "%s",
			msg.joint_targets[i].c_str());
	}
	out.value_count = std::min(msg.values.size(), unistackbot_algorithm::kMaxResources);
	for (std::size_t i = 0; i < out.value_count; ++i)
	{
		out.values[i] = msg.values[i];
	}
	// EE 目标透传: msg 携带帧名 → 宿主按 ee_frames 绑定序换 index (适配器按 index 取帧)
	out.ee_target_count = std::min(msg.ee_targets.size(),
		unistackbot_algorithm::kMaxEndEffectors);
	for (std::size_t i = 0; i < out.ee_target_count; ++i)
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
			continue;   // 未知帧: 跳过 (适配器按 count 校验拒)
		}
		out.ee_targets[i].end_effector_index = static_cast<std::uint16_t>(idx);
		for (int k = 0; k < 3; ++k)
		{
			out.ee_targets[i].position[k] = t.position[k];
		}
		for (int k = 0; k < 4; ++k)
		{
			out.ee_targets[i].quaternion[k] = t.quaternion[k];   // [x,y,z,w]
		}
	}
	out.tcp_frame = msg.tcp_frame;
	if (msg.cmd_type == static_cast<uint8_t>(unistackbot_algorithm::CommandType::kCancelPlan))
	{
		uuidFromMsg(msg.cancel_target, out.cancel_target);
	}
}

bool AlgorithmHost::buildObservationView(ObservationView & view)
{
	// fields[i] 按**绑定行序**取值 (on_activate 的行→状态接口映射; 未映射行 valid=0,
	// 不冒充实测)。适配器按 (resource,kind) 查行, 行序与计数由 B 装配派生。
	// [RC-02] 真实 valid/stamp: 每绑定行先查 <joint>/feedback_valid——有则消费硬件
	// 健康位 (失鲜=0, 不冒充); 无该接口 (kinematic 后端) 回退"数值接口存在即有效"。
	// stamp 优先 feedback_stamp (源单调接收时间), 缺席用快照计数 (宿主时间轴, 非设备时戳)。
	view = ObservationView{};
	const std::uint64_t now = static_cast<std::uint64_t>(
		std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::steady_clock::now().time_since_epoch()).count());
	for (std::size_t i = 0; i < obs_res_.size() && i < unistackbot_algorithm::kMaxObsFields; ++i)
	{
		const std::string & res = obs_res_[i];
		const long si = i < obs_row_state_idx_.size() ? obs_row_state_idx_[i] : -1;
		const bool has_value_iface = si >= 0 && static_cast<std::size_t>(si) < state_refs_.size();
		// 健康接口索引 (on_activate 已定址)
		const long vi = i < obs_row_valid_idx_.size() ? obs_row_valid_idx_[i] : -1;
		const long ti = i < obs_row_stamp_idx_.size() ? obs_row_stamp_idx_[i] : -1;
		if (has_value_iface)
		{
			view.fields[i].value = state_refs_[static_cast<std::size_t>(si)].get().get_value();
		}
		if (vi >= 0 && static_cast<std::size_t>(vi) < state_refs_.size())
		{
			view.fields[i].valid = state_refs_[static_cast<std::size_t>(vi)].get().get_value() > 0.5
				? 1.0 : 0.0;   // 硬件健康位权威 (失鲜撤销→0)
		}
		else
		{
			view.fields[i].valid = has_value_iface ? 1.0 : 0.0;   // 回退: 数值接口存在即有效
		}
		view.fields[i].supported = true;
		view.fields[i].stamp_ns = (ti >= 0 && static_cast<std::size_t>(ti) < state_refs_.size())
			? static_cast<std::uint64_t>(state_refs_[static_cast<std::size_t>(ti)].get().get_value() * 1e9)
			: now;
		view.fields[i].sample_id = view.fields[i].stamp_ns;   // 源身份 (单调)
	}
	view.field_count = obs_res_.size();
	view.snapshot_id = ++observation_snapshot_counter_;
	// 锚定有效 = 全部必需行 valid (缺任一行即无有效锚——适配器按行再核必需集)
	bool all_valid = true;
	for (std::size_t i = 0; i < view.field_count; ++i)
	{
		if (view.fields[i].valid < 0.5)
		{
			all_valid = false;
			break;
		}
	}
	view.anchor_valid = all_valid;
	return true;
}

controller_interface::CallbackReturn AlgorithmHost::on_activate(const rclcpp_lifecycle::State &)
{
	if (runtime_ == nullptr)
	{
		return controller_interface::CallbackReturn::ERROR;
	}
	// 状态接口定址 (Humble: configure 成功后 CM 已认领 → 此处引用可达)
	state_refs_.clear();
	state_ref_names_.clear();
	if (state_interfaces_.size() != state_interface_configuration().names.size())
	{
		RCLCPP_ERROR(get_node()->get_logger(), "algorithm_host: 状态接口到手数 %zu != 预期 %zu",
			state_interfaces_.size(), state_interface_configuration().names.size());
		return controller_interface::CallbackReturn::ERROR;
	}
	for (const auto & s : state_interfaces_)
	{
		state_ref_names_.push_back(s.get_full_name());
		state_refs_.push_back(std::cref(s));
	}
	// 绑定行 → 状态接口索引映射 (fields[i] 按绑定行序取值; 行名 = 资源/kind)
	// [RC-02] valid/stamp 行同步定址 (缺接口 = -1 → 回退语义)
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
		const std::string want = obs_res_[i] + "/" + obs_kind_[i];
		for (std::size_t k = 0; k < state_ref_names_.size(); ++k)
		{
			if (state_ref_names_[k] == want)
			{
				obs_row_state_idx_[i] = static_cast<long>(k);
				break;
			}
		}
	}
	// 命令接口初值 = 实测位 (激活即"保持当前位", 不跳零)
	for (std::size_t i = 0; i < cmd_iface_names_.size(); ++i)
	{
		// 找同名状态接口的 position 作为初值
		const std::string want = joints_[i] + "/position";
		for (std::size_t k = 0; k < state_ref_names_.size(); ++k)
		{
			if (state_ref_names_[k] == want)
			{
				last_refs_[i] = state_refs_[k].get().get_value();
				break;
			}
		}
	}
	refs_valid_ = true;
	// 锚定观测 → runtime activate
	ObservationView anchor;
	if (!buildObservationView(anchor))
	{
		RCLCPP_ERROR(get_node()->get_logger(), "algorithm_host: 锚定观测装配失败");
		return controller_interface::CallbackReturn::ERROR;
	}
	std::string why;
	if (!runtime_->activate(anchor, why))
	{
		RCLCPP_ERROR(get_node()->get_logger(), "algorithm_host: activate 失败: %s", why.c_str());
		return controller_interface::CallbackReturn::ERROR;
	}
	anchored_ = true;
	RCLCPP_INFO(get_node()->get_logger(), "algorithm_host: 激活 (非零锚定, 首参考=保持实测位)");
	return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AlgorithmHost::on_deactivate(
	const rclcpp_lifecycle::State &)
{
	if (runtime_ != nullptr && runtime_->activated())
	{
		unistackbot_algorithm::DeactivateRequest req{};
		req.allow_brake = true;
		req.phase_deadline_ns = 2000000000ULL;
		std::string why;
		if (!runtime_->deactivate(req, why))
		{
			// 超时保留所有权: 控制器 deactivated 但 runtime 对象在位 (可再次 activate 重试)
			RCLCPP_ERROR(get_node()->get_logger(), "algorithm_host: 停用未完成 (%s)——对象保留",
				why.c_str());
			anchored_ = false;
			return controller_interface::CallbackReturn::ERROR;
		}
	}
	anchored_ = false;
	refs_valid_ = false;
	return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type AlgorithmHost::update(const rclcpp::Time &,
	const rclcpp::Duration &)
{
	if (runtime_ == nullptr || !runtime_->activated())
	{
		// 未激活: 持当前命令值 (不跳零)
		return controller_interface::return_type::OK;
	}
	// RT → worker: 观测快照
	ObservationView view;
	if (buildObservationView(view))
	{
		runtime_->rtPushObservation(view);
	}
	// worker → RT: 参考帧
	unistackbot_algorithm::CycleOutput out;
	if (runtime_->rtTakeOutput(out))
	{
		for (std::size_t i = 0; i < out.ref_count && i < last_refs_.size(); ++i)
		{
			const std::size_t idx = out.refs[i].resource_index;
			if (idx < last_refs_.size())
			{
				last_refs_[idx] = out.refs[i].value;
			}
		}
		refs_valid_ = true;
	}
	// 参考下发 (激活期每拍写"保持/参考", 驱动器看门狗永远有帧)
	if (refs_valid_)
	{
		for (std::size_t i = 0; i < command_interfaces_.size() && i < last_refs_.size(); ++i)
		{
			command_interfaces_[i].set_value(last_refs_[i]);
		}
	}
	return controller_interface::return_type::OK;
}

void AlgorithmHost::publishState()
{
	if (state_pub_ == nullptr || !state_pub_->trylock())
	{
		return;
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
	// 观测快照 (最近一拍 RT 侧值经缓存; 本批以当前接口值填充)
	s.observation_valid.assign(obs_names_.size(), true);
	s.observation_stamps_ns.assign(obs_names_.size(), 0);
	s.joint_positions.clear();
	s.joint_velocities.clear();
	s.joint_efforts.clear();
	for (const auto & r : state_refs_)
	{
		const std::string & n = r.get().get_name();
		if (n == "position")
		{
			s.joint_positions.push_back(r.get().get_value());
		}
		else if (n == "velocity")
		{
			s.joint_velocities.push_back(r.get().get_value());
		}
		else if (n == "effort")
		{
			s.joint_efforts.push_back(r.get().get_value());
		}
	}
	s.protection_latched = protection_latched_;
	s.protection_reason = protection_reason_;
	state_pub_->unlock();
}

}  // namespace unistackbot_controller

PLUGINLIB_EXPORT_CLASS(unistackbot_controller::AlgorithmHost,
	controller_interface::ControllerInterface)
