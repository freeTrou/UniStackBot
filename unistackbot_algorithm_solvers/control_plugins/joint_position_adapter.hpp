#ifndef UNISTACKBOT_ALGORITHM_SOLVERS__CONTROL_PLUGINS__JOINT_POSITION_ADAPTER_HPP_
#define UNISTACKBOT_ALGORITHM_SOLVERS__CONTROL_PLUGINS__JOINT_POSITION_ADAPTER_HPP_

/*
 * JointPositionAdapter —— 同一 ControlAlgorithm 五方法契约的**命名关节位置**算法
 * (D3-B 腰插件; 与 arm_controller_adapter 同基类同宿主, 不实现第二种 loader)。
 *
 * 承载: 命名关节目标 / 实测锚定 / 限位 / 停止与保持。通用资源与单位不写死
 * body_joint 或单轴 (torso_multidof_design.md): 命令资源表与单位全部来自配置,
 * 单位词表 rad|metre (逐关节); 本次首用 MOS 升降 1 轴, 三自由度联合算法不在本批。
 *
 * 五方法映射:
 *   configure  = 私有配置 yaml (private_config_path) 装载: 逐关节单位/限位/速度上限
 *                + OTG a/j (机型资产; URDF 无此项) + 观测绑定 position 必需/velocity
 *                可选校验 + 能力申报 (未接=false, 不冒充)。
 *   activate   = 逐资源实测位/速锚定 (anchor_valid 必需) → OtgStreamDyn 重锚 =
 *                保持当前位 (无目标不跳零); 缺锚/超限明确 kNotReady/kInvalid。
 *   submit     = kJointServo  → 命名关节目标 (全资源逐名, 缺名/越权/越限明确拒;
 *                speed_rate 原 setPlanningJoint 语义: 非有限或 ≤0 = kInputInvalid,
 *                否则 limit_scale=min(1,rate) 折算速度上限, 变更时以当前 OTG 状态
 *                重锚保连续);
 *                kLinearServo → 仅单轴+metre 装配 (能力声明), MOS setBody 兼容:
 *                values[0]=绝对高度, 越界钳位不拒 (原 [-0.3,0.5) 语义), rate 钳
 *                [0,1], **rate=0 = 零速保持 (原调用语义, 不除零不统一误拒)**;
 *                kStop → 制动至静止 (回执 echo 绑定发起事务号, 含轮询间隙兜底);
 *                kResume → 仅停止后可清闩, 不复活旧目标 (运动须新目标);
 *                其余 → kRejected kUnsupportedCmd。
 *   step       = 每拍 OtgStreamDyn 推进 (优先封装现有可复用轨迹组件, 不复制
 *                JointStream 控制器): 输出位置参考 (限位钳为兜底防线, 限位权威
 *                在受理) + 状态机 Ready/Running/Stopping/Holding + 制动完成回执
 *                + 输出信封 (epoch=已受理命令代次; 快照溯源; TTL)。自身观测失效
 *                且运动中 → 受控停 + 旧目标作废 (恢复不自动重放, 须新目标),
 *                与臂适配腰失效语义同款。
 *   deactivate = allow_brake: 预算内推进 OTG 至静止 (确定性前滚, 无线程);
 *                超预算 = kTimeout 保留所有权 (不析构不冒充, 宿主可再次停用);
 *                预算内静止或 allow_brake=false → 释放对象。
 *
 * 已知边界 (诚实记账): kJointPlan/kCartesian* 未接 = kUnsupportedCmd (能力位 false,
 * 不留空成功); 无头/EE 依赖; target_reached 出口 = 轨迹 Finished (非实测到达判定)。
 *
 * 事件码 (adapter 局部, severity 0info/1warn/2error): 2 = 观测失效通告;
 * 5 = 观测失效触发受控停 (旧目标作废, 无宿主事务时以代次+事件交付, 不冒充 tx 回执)。
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "ruckig/ruckig.hpp"
#include "ruckig/otg_stream.hpp"
#include "unistackbot_algorithm/control/algorithm.hpp"
#include "unistackbot_algorithm/control/capabilities.hpp"
#include "unistackbot_algorithm/control/contract_version.hpp"

namespace unistackbot_algorithm
{

class JointPositionAdapter final : public ControlAlgorithm
{
public:
	JointPositionAdapter() = default;
	~JointPositionAdapter() override = default;

	[[nodiscard]] ConfigureResult configure(const AlgorithmConfig & config) override
	{
		ConfigureResult r{};
		if (config.abi_version != kAlgorithmAbiVersion)
		{
			r.code = Status::kInvalid;
			std::snprintf(r.reason, sizeof(r.reason), "abi_version %u != 契约 %u",
				config.abi_version, kAlgorithmAbiVersion);
			return r;
		}
		if (config.command_resources.count == 0 || !config.command_resources.data || (config.observation_bindings.count && !config.observation_bindings.data))
		{
			r.code = Status::kInvalid;
			std::snprintf(r.reason, sizeof(r.reason), "invalid configuration spans");
			return r;
		}
		if (!config.command_channel_masks.data || config.command_channel_masks.count != config.command_resources.count) {
			r.code = Status::kInvalid;
			return r;
		}
		if (config.dt_s <= 0.0 || config.dt_s < kMinDtS || config.dt_s > kMaxDtS)
		{
			r.code = Status::kInvalid;
			std::snprintf(r.reason, sizeof(r.reason), "dt_s %.6f 不在 [%.4f, %.3f]",
				config.dt_s, kMinDtS, kMaxDtS);
			return r;
		}
		if (config.private_config_path[0] == '\0')
		{
			r.code = Status::kInvalid;
			std::snprintf(r.reason, sizeof(r.reason), "private_config_path 必填 (限位/单位/OTG 资产)");
			return r;
		}
		std::vector<std::string> res;
		for (std::size_t i = 0; i < config.command_resources.count; ++i)
		{
			const std::string name(config.command_resources[i]);
			if (name.empty() || !(config.command_channel_masks[i] & kChannelMaskPosition))
			{
				r.code = Status::kInvalid;
				std::snprintf(r.reason, sizeof(r.reason), "命令资源 %zu 缺名称或位置通道", i);
				return r;
			}
			if (std::find(res.begin(), res.end(), name) != res.end())
			{
				r.code = Status::kInvalid;
				std::snprintf(r.reason, sizeof(r.reason), "命令资源重名 '%s'", name.c_str());
				return r;
			}
			res.push_back(name);
		}
		// 机型资产装载 (非 RT, configure 期): 单位/限位/速度逐关节 + OTG a/j
		std::vector<JointSpec> specs;
		double a_max = 0.0, j_max = 0.0, jump_max = 0.1;
		std::string why;
		if (!loadJointSpecs(config.private_config_path, res, specs, a_max, j_max, jump_max, why))
		{
			r.code = Status::kInvalid;
			std::snprintf(r.reason, sizeof(r.reason), "%s", why.c_str());
			return r;
		}
		// 观测绑定: 每命令资源 position 绑定必需 (锚定), unit 与机型资产一致;
		// velocity 可选 (锚定时有效则用, 无效/缺失 = 0)
		std::vector<ObservationBinding> bindings;
		for (std::size_t i = 0; i < config.observation_bindings.count; ++i)
		{
			bindings.push_back(config.observation_bindings[i]);
		}
		for (std::size_t i = 0; i < res.size(); ++i)
		{
			const ObservationBinding * pb = nullptr, * vb = nullptr;
			for (const auto & b : bindings)
			{
				if (std::strncmp(b.resource, res[i].c_str(), kMaxResourceName) != 0)
				{
					continue;
				}
				if (b.kind == FieldKind::kPosition)
				{
					pb = &b;
				}
				else if (b.kind == FieldKind::kVelocity)
				{
					vb = &b;
				}
			}
			if (pb == nullptr)
			{
				r.code = Status::kInvalid;
				std::snprintf(r.reason, sizeof(r.reason), "资源 '%s' 缺 position 观测绑定 (锚定必需)",
					res[i].c_str());
				return r;
			}
			if (static_cast<Unit>(pb->unit) != specs[i].unit)
			{
				r.code = Status::kInvalid;
				std::snprintf(r.reason, sizeof(r.reason), "资源 '%s' 绑定单位 %u != 机型资产单位 %u",
					res[i].c_str(), static_cast<unsigned>(pb->unit), static_cast<unsigned>(specs[i].unit));
				return r;
			}
			(void)vb;   // 缺失/单位异常在 activate 期按无效速度 0 兜底, 不阻塞装配
		}
		auto impl = std::make_unique<Impl>();
		impl->resources_ = std::move(res);
		impl->specs_ = std::move(specs);
		impl->bindings_ = std::move(bindings);
		impl->dt_s_ = config.dt_s;
		impl->digest_ = config.config_digest;
		impl->linear_ok_ = impl->resources_.size() == 1 && impl->specs_[0].unit == Unit::kMetre;
		impl->a_max = a_max;
		impl->j_max = j_max;
		impl->jump_max = jump_max;
		unistackbot_common::OtgStreamDyn::Limits lim;
		lim.max_velocity.resize(impl->resources_.size());
		lim.max_acceleration.resize(impl->resources_.size());
		lim.max_jerk.resize(impl->resources_.size());
		for (std::size_t i = 0; i < impl->resources_.size(); ++i)
		{
			lim.max_velocity[i] = impl->specs_[i].v_max;
			lim.max_acceleration[i] = impl->a_max;
			lim.max_jerk[i] = impl->j_max;
		}
		if (!impl->otg.init(impl->resources_.size(), impl->dt_s_, lim, impl->jump_max))
		{
			r.code = Status::kInvalid;
			std::snprintf(r.reason, sizeof(r.reason), "OtgStreamDyn init 拒 (限值非正/有限性)");
			return r;
		}
		impl->out_pos_.assign(impl->resources_.size(), 0.0);
		impl->last_ref_.assign(impl->resources_.size(), 0.0);
		impl->target_.assign(impl->resources_.size(), 0.0);
		impl->scratch_target.resize(impl->resources_.size());
		impl->scratch_output.resize(impl->resources_.size());
		impl->base_v_ = lim.max_velocity;
		impl->scale_ = 1.0;
		impl_ = std::move(impl);
		// 能力申报: 逐位真实, 未接 = false
		r.capabilities.rt_safe = true;
		r.capabilities.semantic_version = kAlgorithmAbiVersion;
		r.capabilities.supports[static_cast<std::size_t>(CommandType::kJointServo)] = true;
		r.capabilities.supports[static_cast<std::size_t>(CommandType::kStop)] = true;
		r.capabilities.supports[static_cast<std::size_t>(CommandType::kResume)] = true;
		r.capabilities.supports[static_cast<std::size_t>(CommandType::kLinearServo)] = impl_->linear_ok_;
		impl_->names.reset(new ResourceName[config.command_resources.count]);
		std::memcpy(impl_->names.get(), config.command_resources.data, config.command_resources.count * sizeof(ResourceName));
		impl_->group = {{impl_->names.get(), config.command_resources.count}, false};
		r.capabilities.atomic_groups = {&impl_->group, 1};
		r.capabilities.observation_dependencies = impl_->group.resources;
		r.capabilities.min_dt_s = kMinDtS;
		r.capabilities.max_dt_s = kMaxDtS;
		r.capabilities.produces_reference_sequence = true;   // OTG 连续参考流
		r.capabilities.max_plan_horizon_steps = 0;           // 无计划模块
		r.code = Status::kOk;
		return r;
	}

	[[nodiscard]] ActivateResult activate(const ObservationView & initial) override
	{
		ActivateResult r{};
		if (!impl_)
		{
			r.code = Status::kNotReady;
			std::snprintf(r.reason, sizeof(r.reason), "未 configure");
			return r;
		}
		if (!initial.anchor_valid)
		{
			r.code = Status::kNotReady;
			std::snprintf(r.reason, sizeof(r.reason), "无有效锚 (anchor_valid=false)");
			return r;
		}
		const std::size_t n = impl_->resources_.size();
		auto & q = impl_->scratch_target;
		auto & v = impl_->scratch_output;
		std::fill(v.begin(), v.end(), 0.0);
		for (std::size_t i = 0; i < n; ++i)
		{
			const ObservationField * p = findField(initial, impl_->bindings_,
				impl_->resources_[i].c_str(), FieldKind::kPosition);
			const ObservationField * vel = findField(initial, impl_->bindings_,
				impl_->resources_[i].c_str(), FieldKind::kVelocity);
			if (p == nullptr || !p->valid || !std::isfinite(p->value))
			{
				r.code = Status::kNotReady;
				std::snprintf(r.reason, sizeof(r.reason), "锚缺 '%s' 有效位置观测 (非零锚定必需)",
					impl_->resources_[i].c_str());
				return r;
			}
			q[i] = p->value;
			if (vel != nullptr && vel->valid && std::isfinite(vel->value))
			{
				v[i] = vel->value;
			}
		}
		// 实测锚定: OTG 重锚 = 保持当前位 (无目标不跳零; 非零腰高不回零)
		impl_->otg.reset(q, v);
		impl_->out_pos_ = q;
		impl_->last_ref_ = q;
		impl_->target_ = q;              // 目标 = 实测 (保持), 新目标须 submit
		impl_->target_set_ = false;
		impl_->stop_requested_ = false;
		impl_->state_ = RunState::kReady;
		impl_->stop_echo_pending_ = 0;
		impl_->obs_gap_reported_ = false;
		impl_->obs_gap_stop_done_ = false;
		// Counters belong to the configured instance and survive recovery re-anchoring.
		r.module_initialized = true;
		r.code = Status::kOk;
		return r;
	}

	[[nodiscard]] Admission submit(const AlgorithmCommand & command,
		const ObservationView & /*observation*/) override
	{
		Admission a{AdmissionKind::kRejected, AdmissionReason::kNone, 0, false};
		if (!impl_)
		{
			a.reason = AdmissionReason::kNotReady;
			return a;
		}
		if (command.valid_for_ns == 0 || uuidZero(command.request_id))
		{
			a.reason = AdmissionReason::kInputInvalid;
			return a;
		}
		const bool motion = command.type == CommandType::kJointServo ||
			command.type == CommandType::kLinearServo;
		if (motion && (impl_->state_ == RunState::kStopping || impl_->state_ == RunState::kHolding))
		{
			// 停止闩锁中不受新运动 (与臂适配软停语义同款; 恢复走 kResume + 新目标)
			a.reason = AdmissionReason::kSoftStop;
			return a;
		}
		switch (command.type)
		{
		case CommandType::kJointServo:
		{
			// 原 setPlanningJoint 语义: speed_rate 非有限或 ≤0 = 拒 (kInputInvalid)
			if (!std::isfinite(command.speed_rate) || command.speed_rate <= 0.0)
			{
				a.reason = AdmissionReason::kInputInvalid;
				return a;
			}
			auto & t = impl_->scratch_target;
			if (!namedTargets(command, t))
			{
				a.reason = AdmissionReason::kInputInvalid;
				return a;
			}
			for (std::size_t i = 0; i < t.size(); ++i)
			{
				if (t[i] < impl_->specs_[i].min || t[i] > impl_->specs_[i].max)
				{
					a.reason = AdmissionReason::kJointLimit;
					return a;
				}
			}
			applyScale(std::min(1.0, command.speed_rate));
			impl_->target_ = t;
			impl_->target_set_ = true;
			break;
		}
		case CommandType::kLinearServo:
		{
			// MOS setBody 兼容: 仅单轴 + metre 装配; values[0] = 绝对高度
			if (!impl_->linear_ok_)
			{
				a.reason = AdmissionReason::kUnsupportedCmd;
				return a;
			}
			if (!command.values.data || command.values.count < 1 || !std::isfinite(command.values[0]))
			{
				a.reason = AdmissionReason::kInputInvalid;
				return a;
			}
			// 越界钳位不拒 (原 setBody [-0.3, 0.5) 钳位语义; 半开上界 = max−1e-5)
			double h = command.values[0];
			const JointSpec & sp = impl_->specs_[0];
			h = std::max(sp.min, std::min(sp.max - kLinearMaxEps, h));
			// rate 钳 [0,1]; **rate=0 = 零速保持** (原调用语义: 不除零, 不统一误拒)
			const double rate = std::isfinite(command.speed_rate) ?
				std::min(1.0, std::max(0.0, command.speed_rate)) : 0.0;
			if (rate <= 0.0)
			{
				impl_->target_ = impl_->out_pos_;   // 保持当前位 (零速)
				impl_->target_set_ = false;
				a.kind = AdmissionKind::kAccepted;
				++impl_->command_epoch_;
				return a;
			}
			applyScale(rate);
			impl_->target_[0] = h;
			impl_->target_set_ = true;
			break;
		}
		case CommandType::kStop:
			// 制动受理; 进入 kStopping 与完成回执 (echo 绑定发起事务号) 在 step
			impl_->stop_requested_ = true;
			break;
		case CommandType::kResume:
			if (impl_->state_ == RunState::kStopping)
			{
				a.reason = AdmissionReason::kSoftStop;   // 仍在停止过渡
				return a;
			}
			if (impl_->state_ == RunState::kHolding)
			{
				// 清闩不复活: 旧目标已作废, 恢复 = 保持当前位, 运动须新目标
				impl_->state_ = RunState::kReady;
				impl_->target_ = impl_->out_pos_;
				impl_->target_set_ = false;
				impl_->stop_requested_ = false;
			}
			break;   // 其余状态 kResume = 幂等接受
		case CommandType::kDirectReference:  // Only the external adapter accepts interface references.
		default:
			a.reason = AdmissionReason::kUnsupportedCmd;
			return a;
		}
		a.kind = AdmissionKind::kAccepted;
		++impl_->command_epoch_;   // 执行 epoch = 已受理命令/停止的所属代次
		return a;
	}

	[[nodiscard]] StepResult step(const CycleInput & input, CycleOutput & output) override
	{
		if (!impl_)
		{
			return StepResult::kFault;
		}
		const std::size_t n = impl_->resources_.size();
		if (output.refs.capacity < n || !output.refs.data) return StepResult::kFault;
		// ① 自身观测健康 (position 全资源有效且有限); 失效 + 运动中 → 受控停
		bool obs_ok = input.observation.anchor_valid;
		if (obs_ok)
		{
			for (std::size_t i = 0; i < n && obs_ok; ++i)
			{
				const ObservationField * p = findField(input.observation, impl_->bindings_,
					impl_->resources_[i].c_str(), FieldKind::kPosition);
				if (p == nullptr || !p->valid || !std::isfinite(p->value))
				{
					obs_ok = false;
				}
			}
		}
		const bool obs_gap_stop = !obs_ok && impl_->state_ == RunState::kRunning &&
			!impl_->obs_gap_stop_done_;
		if (!obs_ok && !impl_->obs_gap_reported_)
		{
			emit(output, 2, 1, 0, "obs invalid");
			impl_->obs_gap_reported_ = true;
		}
		if (obs_ok)
		{
			impl_->obs_gap_reported_ = false;
			impl_->obs_gap_stop_done_ = false;   // 新失效片段可再次触发受控停
		}
		// ② 停止进入 (kStop 受理 / 观测失效受控停): 旧目标作废 → kStopping;
		//    事务号绑定发起事务 (边沿登记; 兜底补绑, 与臂适配同款语义)
		const bool want_stop = impl_->stop_requested_ || obs_gap_stop;
		if (want_stop && (impl_->state_ == RunState::kReady || impl_->state_ == RunState::kRunning))
		{
			// 制动目标固定 = 进入时刻输出位 (追当前位会永不收敛; 固定点 = ruckig
			// 到点静止语义, 制动完成后在该点保持)
			impl_->target_ = impl_->out_pos_;
			impl_->target_set_ = true;
			impl_->state_ = RunState::kStopping;
			impl_->stop_requested_ = false;
			if (impl_->prev_emit_state_ != RunState::kStopping &&
				impl_->prev_emit_state_ != RunState::kHolding)
			{
				impl_->stop_echo_pending_ = input.stop_transaction_id;
			}
			else if (impl_->stop_echo_pending_ == 0 && input.stop_transaction_id != 0)
			{
				impl_->stop_echo_pending_ = input.stop_transaction_id;
			}
			if (obs_gap_stop)
			{
				// 内部失效停: 无宿主事务时以代次推进 + 事件交付, 不冒充 tx 回执
				impl_->obs_gap_stop_done_ = true;
				++impl_->command_epoch_;
				emit(output, 5, 1, impl_->command_epoch_,
					"obs loss: controlled stop; old target voided");
			}
		}
		// ③ OTG 每拍推进 (点流语义: 有目标走向目标, 无目标保持当前位)
		auto & tgt = impl_->scratch_target;
		tgt = impl_->target_set_ ? impl_->target_ : impl_->out_pos_;
		auto & out = impl_->scratch_output;
		const bool otg_ok =
			impl_->otg.update(tgt, out) == unistackbot_common::OtgStreamDyn::UpdateResult::Ok;
		if (otg_ok)
		{
			impl_->out_pos_ = out;
		}
		// ④ 制动完成检测 (kStopping → kHolding): echo 绑定发起事务号; 已停换号不再 echo
		bool brake_complete_now = false;
		if (impl_->state_ == RunState::kStopping && velocitiesAtRest())
		{
			impl_->state_ = RunState::kHolding;
			if (impl_->stop_echo_pending_ == 0)
			{
				impl_->stop_echo_pending_ = input.stop_transaction_id;   // 轮询间隙兜底
			}
			if (impl_->stop_echo_pending_ != 0)
			{
				output.stop_transaction_id_echo = impl_->stop_echo_pending_;
				output.brake_complete = true;
				brake_complete_now = true;
			}
			impl_->stop_echo_pending_ = 0;
		}
		// ⑤ 状态机: Ready(静止待命) / Running(走向目标) / Stopping / Holding
		const double eps = kArriveEps;
		bool moving = false;
		for (const double vel : impl_->otg.lastVelocity())
		{
			if (std::fabs(vel) > eps)
			{
				moving = true;
			}
		}
		if (impl_->state_ == RunState::kRunning && !moving)
		{
			impl_->state_ = RunState::kReady;   // 到达目标 = 静止待命 (目标保留不重放)
		}
		else if (impl_->state_ == RunState::kReady && impl_->target_set_)
		{
			for (std::size_t i = 0; i < n && !moving; ++i)
			{
				if (std::fabs(impl_->target_[i] - impl_->out_pos_[i]) > eps)
				{
					moving = true;
				}
			}
			if (moving)
			{
				impl_->state_ = RunState::kRunning;
			}
		}
		// ⑥ 参考输出 (限位钳 = 兜底防线; 限位权威在受理); 新输出判定才递增参考序
		bool ref_changed = impl_->state_ != impl_->prev_emit_state_ || brake_complete_now;
		for (std::size_t i = 0; i < n; ++i)
		{
			const double clamped = std::max(impl_->specs_[i].min,
				std::min(impl_->specs_[i].max, impl_->out_pos_[i]));
			if (std::fabs(clamped - impl_->last_ref_[i]) > kRefChangeEps)
			{
				ref_changed = true;
			}
			impl_->last_ref_[i] = clamped;
			output.refs[i].resource_index = i;
			output.refs[i].channel = 0;   // position
			output.refs[i].element = 0;
			output.refs[i].value = clamped;
			output.refs[i].feedforward = false;
		}
		output.refs.count = n;
		if (ref_changed)
		{
			++impl_->reference_sequence_;
		}
		output.reference_sequence = impl_->reference_sequence_;
		switch (impl_->state_)
		{
		case RunState::kStopping:
			output.state = AlgorithmState::kStopping;
			output.output_class = OutputClass::kBraking;
			break;
		case RunState::kHolding:
			output.state = AlgorithmState::kHolding;
			output.output_class = OutputClass::kHolding;
			break;
		case RunState::kRunning:
			output.state = AlgorithmState::kRunning;
			output.output_class = OutputClass::kNormal;
			break;
		case RunState::kReady:
			output.state = AlgorithmState::kReady;
			output.output_class = OutputClass::kNormal;
			break;
		}
		impl_->prev_emit_state_ = impl_->state_;
		// ⑦ 信封: epoch = 已受理命令代次; 快照溯源; TTL
		output.output_epoch = impl_->command_epoch_;
		output.used_snapshot_id = input.observation.snapshot_id;
		output.used_freshest_sample_id = input.observation.freshest_sample_id;
		output.generated_ns = nowNs();
		output.valid_for_ns = static_cast<std::uint64_t>(2.0 * impl_->dt_s_ * 1e9);
		return ref_changed ? StepResult::kNewReference : StepResult::kNoNewReference;
	}

	[[nodiscard]] DeactivateResult deactivate(const DeactivateRequest & request) override
	{
		DeactivateResult r{};
		if (!impl_)
		{
			r.code = Status::kOk;
			r.threads_stopped = true;
			return r;
		}
		if (request.allow_brake)
		{
			// 制动 = 确定性前滚至静止 (无线程; 预算内完成为准, 不冒充完成)
			const auto deadline = std::chrono::steady_clock::now() +
				std::chrono::nanoseconds(request.phase_deadline_ns);
			auto & out = impl_->scratch_output;
			bool at_rest = velocitiesAtRest();
			while (!at_rest && std::chrono::steady_clock::now() < deadline)
			{
				auto & hold = impl_->scratch_target;
				hold = impl_->out_pos_;   // 目标 = 当前位 → 制动
				(void)impl_->otg.update(hold, out);
				impl_->out_pos_ = out;
				at_rest = velocitiesAtRest();
			}
			if (!at_rest)
			{
				// 超预算保留所有权: 不析构不冒充, 宿主可再次停用
				r.code = Status::kTimeout;
				r.threads_stopped = false;
				std::snprintf(r.detail, sizeof(r.detail),
					"brake not settled within phase budget; ownership retained");
				return r;
			}
			r.brake_state_reported = true;
		}
		impl_.reset();
		r.threads_stopped = true;
		r.code = Status::kOk;
		return r;
	}

private:
	static constexpr double kMinDtS = 0.001;    // 1kHz 上限拍频
	static constexpr double kMaxDtS = 0.02;     // 50Hz 下限拍频
	static constexpr double kLinearMaxEps = 1e-5;   // MOS setBody 半开上界 (0.5 → 0.49999)
	static constexpr double kArriveEps = 1e-6;      // 到达/静止判定 (单位随装配)
	static constexpr double kRefChangeEps = 1e-9;   // 参考变化判定 (量化以下 = 同帧)

	enum class RunState : std::uint8_t { kReady = 0, kRunning, kStopping, kHolding };

	struct JointSpec
	{
		Unit unit = Unit::kRad;
		double min = 0.0;
		double max = 0.0;
		double v_max = 0.0;
	};

	class Impl
	{
	public:
		std::unique_ptr<ResourceName[]> names;
		AtomicGroup group{};
		std::vector<double> scratch_target, scratch_output;
		std::vector<std::string> resources_;
		std::vector<JointSpec> specs_;
		std::vector<ObservationBinding> bindings_;
		unistackbot_common::OtgStreamDyn otg;
		std::vector<double> base_v_;     // 速度上限基值 (rate 折算前)
		double scale_ = 1.0;             // 当前生效速度折算 (limit_scale)
		std::vector<double> out_pos_;    // 本拍输出参考
		std::vector<double> last_ref_;   // 上一拍已发布参考 (新输出判定)
		std::vector<double> target_;     // 最新目标 (作废后 = 保持位)
		bool target_set_{false};
		bool stop_requested_{false};   // kStop 受理挂起 (step 进入 kStopping 时消费)
		RunState state_{RunState::kReady};
		RunState prev_emit_state_{RunState::kReady};
		std::uint64_t command_epoch_ = 0;
		std::uint64_t reference_sequence_ = 0;
		std::uint64_t stop_echo_pending_ = 0;
		bool obs_gap_reported_{false};
		bool obs_gap_stop_done_{false};
		bool linear_ok_{false};
		double dt_s_ = 0.002;
		double a_max = 0.0;
		double j_max = 0.0;
		double jump_max = 0.1;
		Digest digest_{};
	};

	// 机型资产装载: 逐关节单位/限位/速度上限 + OTG a/j (全部显式, 无默认)
	[[nodiscard]] static bool loadJointSpecs(const char * path, const std::vector<std::string> & res,
		std::vector<JointSpec> & specs, double & a_max, double & j_max, double & jump_max,
		std::string & why)
	{
		YAML::Node doc;
		try
		{
			doc = YAML::LoadFile(path);
		}
		catch (const YAML::Exception & e)
		{
			why = "私有配置读取失败: " + std::string(e.what());
			return false;
		}
		const std::string schema = doc["schema"] ? doc["schema"].as<std::string>() : "";
		if (schema != "joint_position_algorithm/1")
		{
			why = "私有配置 schema 不符: " + schema;
			return false;
		}
		if (!doc["joints"] || !doc["joints"].IsMap())
		{
			why = "私有配置缺 joints 映射";
			return false;
		}
		specs.assign(res.size(), JointSpec{});
		for (std::size_t i = 0; i < res.size(); ++i)
		{
			const YAML::Node j = doc["joints"][res[i]];
			if (!j)
			{
				why = "私有配置缺资源 '" + res[i] + "' (装配错配明确拒, 不猜)";
				return false;
			}
			const std::string unit = j["unit"] ? j["unit"].as<std::string>() : "";
			if (unit == "rad")
			{
				specs[i].unit = Unit::kRad;
			}
			else if (unit == "metre")
			{
				specs[i].unit = Unit::kMetre;
			}
			else
			{
				why = "资源 '" + res[i] + "' unit 不在词表 (rad|metre): " + unit;
				return false;
			}
			try
			{
				specs[i].min = j["min"].as<double>();
				specs[i].max = j["max"].as<double>();
				specs[i].v_max = j["max_velocity"].as<double>();
			}
			catch (const YAML::Exception &)
			{
				why = "资源 '" + res[i] + "' 缺 min/max/max_velocity";
				return false;
			}
			if (!std::isfinite(specs[i].min) || !std::isfinite(specs[i].max) ||
				!(specs[i].min < specs[i].max) || !std::isfinite(specs[i].v_max) ||
				specs[i].v_max <= 0.0)
			{
				why = "资源 '" + res[i] + "' 限位/速度非法 (须 min<max, v>0)";
				return false;
			}
		}
		if (!doc["otg"])
		{
			why = "私有配置缺 otg (机型资产必填, 无默认)";
			return false;
		}
		const YAML::Node otg = doc["otg"];
		if (!otg["max_acceleration"] || !otg["max_jerk"])
		{
			why = "私有配置缺 otg.max_acceleration/max_jerk (机型资产必填, 无默认)";
			return false;
		}
		try
		{
			a_max = otg["max_acceleration"].as<double>();
			j_max = otg["max_jerk"].as<double>();
			jump_max = otg["max_target_jump"] ? otg["max_target_jump"].as<double>() : 0.1;
		}
		catch (const YAML::Exception &)
		{
			why = "otg 限值读取失败 (须有限数值)";
			return false;
		}
		if (!std::isfinite(a_max) || a_max <= 0.0 || !std::isfinite(j_max) || j_max <= 0.0 ||
			!std::isfinite(jump_max) || jump_max < 0.0)
		{
			why = "otg 限值非法 (须 a>0, j>0, jump>=0)";
			return false;
		}
		return true;
	}

	// 命名关节目标: 全资源逐名 (缺任一/越权资源/值非有限/值数不符 = false)
	[[nodiscard]] bool namedTargets(const AlgorithmCommand & cmd, std::vector<double> & t) const
	{
		if (cmd.joint_targets.count == 0 || cmd.joint_targets.count != cmd.values.count ||
			cmd.joint_targets.count != impl_->resources_.size() || !cmd.joint_targets.data || !cmd.values.data)
		{
			return false;
		}
		t.assign(impl_->resources_.size(), 0.0);
		for (std::size_t i = 0; i < impl_->resources_.size(); ++i)
		{
			std::size_t pos = cmd.joint_targets.count;
			for (std::size_t k = 0; k < cmd.joint_targets.count; ++k)
			{
				if (std::strncmp(cmd.joint_targets[k], impl_->resources_[i].c_str(),
					kMaxResourceName) == 0)
				{
					pos = k;
					break;
				}
			}
			if (pos == cmd.joint_targets.count)
			{
				return false;   // 缺本实例资源 (装配/命令错配)
			}
			if (!std::isfinite(cmd.values[pos]))
			{
				return false;
			}
			t[i] = cmd.values[pos];
		}
		for (std::size_t k = 0; k < cmd.joint_targets.count; ++k)
		{
			bool known = false;
			for (const auto & r : impl_->resources_)
			{
				if (std::strncmp(cmd.joint_targets[k], r.c_str(), kMaxResourceName) == 0)
				{
					known = true;
					break;
				}
			}
			if (!known)
			{
				return false;   // 越权资源 (本实例只认领自己的认领面)
			}
		}
		return true;
	}

	// 速度折算变更: 以当前 OTG 状态重锚保连续 (limit_scale = min(1, rate) 语义;
	// init 会重建内部输出缓存, 速度须先取再重锚)
	void applyScale(double scale)
	{
		if (!impl_ || scale == impl_->scale_)
		{
			return;
		}
		impl_->otg.scaleVelocityLimits(impl_->base_v_, scale);
		impl_->otg.reset(impl_->out_pos_, impl_->otg.lastVelocity());
		impl_->scale_ = scale;
	}

	[[nodiscard]] bool velocitiesAtRest() const
	{
		if (!impl_)
		{
			return true;
		}
		for (const double vel : impl_->otg.lastVelocity())
		{
			if (std::fabs(vel) > kArriveEps)
			{
				return false;
			}
		}
		return true;
	}

	// 观测定位 = fields[i]↔observation_bindings[i] 并行表 (臂适配同款口径)
	static const ObservationField * findField(const ObservationView & view,
		const std::vector<ObservationBinding> & bindings, const char * resource, FieldKind kind)
	{
		for (std::size_t i = 0; view.fields.data && i < view.fields.count && i < bindings.size(); ++i)
		{
			if (bindings[i].kind == kind &&
				std::strncmp(bindings[i].resource, resource, kMaxResourceName) == 0)
			{
				return &view.fields[i];
			}
		}
		return nullptr;
	}

	static void emit(CycleOutput & output, std::uint8_t code, std::uint8_t severity,
		std::uint64_t subject_seq, const char * detail)
	{
		if (!output.events.data || output.events.count >= output.events.capacity)
		{
			return;
		}
		EventOut & e = output.events[output.events.count++];
		e.code = code;
		e.severity = severity;
		e.subject_seq = subject_seq;
		std::snprintf(e.detail, sizeof(e.detail), "%s", detail);
	}

	static std::uint64_t nowNs()
	{
		return static_cast<std::uint64_t>(
			std::chrono::duration_cast<std::chrono::nanoseconds>(
				std::chrono::steady_clock::now().time_since_epoch()).count());
	}

	static bool uuidZero(const Uuid & a)
	{
		for (const std::uint8_t c : a.bytes)
		{
			if (c != 0)
			{
				return false;
			}
		}
		return true;
	}

	std::unique_ptr<Impl> impl_;
};

}  // namespace unistackbot_algorithm

#endif  // UNISTACKBOT_ALGORITHM_SOLVERS__CONTROL_PLUGINS__JOINT_POSITION_ADAPTER_HPP_
