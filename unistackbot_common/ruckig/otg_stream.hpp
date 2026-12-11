#ifndef UNISTACKBOT_COMMON__OTG_STREAM_HPP_
#define UNISTACKBOT_COMMON__OTG_STREAM_HPP_

#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

#include <ruckig/ruckig.hpp>

namespace unistackbot_common
{

/*
 * OtgStream —— Ruckig 社区版的防御性封装 (2026-09-18, 评审"数值稳定性"清单落地;
 * 同日二轮评审修正接口契约: Hold 时输出恒有效)。
 *
 * 社区版已知风险: -101/-110/-111 计算失败、零目标态不稳定、野输入放大。
 * 防御原则: 永不盲信 —— 输入消毒 → 返回码检查 → 输出校验 → 失败保持 + 可观测。
 *
 * 行为契约 (修订版):
 *   update() 返回 Ok / Hold, **out_pos 两种结局下都有效**:
 *     Ok   —— out_pos = 本拍参考位
 *     Hold —— out_pos = 上一拍安全保持位 (调用方无条件写硬件即可, 不可能用错)
 *   错误自愈: otg.reset() + 状态回退, 下拍重新规划。
 *   位置模式假设: Hold 期间硬件伺服保持位 → 臂静止, 重规划假设静止成立
 *   (力矩模式需调用方以 reset(pos, vel) 喂真实状态 —— 文档化边界)。
 *
 * 线程: 实例每线程一份 (内部 Ruckig 同契约), 多线程共享 = 未定义。
 * 稳态 update 零 malloc (T4 实证)。
 */
template <std::size_t DOFs>
class OtgStream
{
public:
	struct Limits
	{
		std::array<double, DOFs> max_velocity;
		std::array<double, DOFs> max_acceleration;
		std::array<double, DOFs> max_jerk;
	};

	enum class UpdateResult : uint8_t
	{
		Ok,
		Hold,
	};

	// 错误码: Ruckig 原码 (<0, 含 -100..-111) / 封装自定义 (400/401/-1)
	enum LastError : int
	{
		NotInitialized = -1,
		NonFiniteTarget = 400,
		NonFiniteOutput = 401,
	};

	// dt: 控制周期 [s]; max_target_jump: 单拍目标跳变限幅 [rad] (0=不限; 默认 0.1 保守值,
	// 只拦"病态跳变", 正常命令流不受约束 —— 与输出侧步长饱和不同层)
	[[nodiscard]] bool init(double dt, const Limits & limits, double max_target_jump = 0.1)
	{
		for (std::size_t i = 0; i < DOFs; ++i)
		{
			if (!std::isfinite(limits.max_velocity[i]) || limits.max_velocity[i] <= 0.0 || !std::isfinite(limits.max_acceleration[i]) || limits.max_acceleration[i] <= 0.0 ||
				!std::isfinite(limits.max_jerk[i]) || limits.max_jerk[i] <= 0.0 || limits.max_velocity[i] > 1e9 || limits.max_acceleration[i] > 1e9 || limits.max_jerk[i] > 1e9)
			{
				return false;   // 限值必须为正、有限、低于 Ruckig 数值范围假设 (1e9)
			}
		}
		if (!std::isfinite(dt) || dt <= 0.0)
		{
			return false;
		}
		otg_.delta_time = dt;
		lim_ = limits;
		max_target_jump_ = max_target_jump;
		initialized_ = false;
		update_count_ = 0;
		error_count_ = 0;
		last_error_ = NotInitialized;
		last_duration_ = 0.0;
		return true;
	}

	// 重置到指定当前状态 (激活/重激活/错误恢复后; 速度默认 0 = 安全静止,
	// 力矩模式/已知运动状态时调用方应喂实测速度)
	void reset(const std::array<double, DOFs> & current_position)
	{
		std::array<double, DOFs> zero{};
		reset(current_position, zero);
	}
	void reset(const std::array<double, DOFs> & current_position, const std::array<double, DOFs> & current_velocity)
	{
		std::array<double, DOFs> zero{};
		reset(current_position, current_velocity, zero);
	}
	void reset(const std::array<double, DOFs> & current_position, const std::array<double, DOFs> & current_velocity, const std::array<double, DOFs> & current_acceleration)
	{
		for (std::size_t i = 0; i < DOFs; ++i)
		{
			in_.current_position[i] = current_position[i];
			in_.current_velocity[i] = current_velocity[i];
			in_.current_acceleration[i] = current_acceleration[i];
			last_out_pos_[i] = current_position[i];
			in_.max_velocity[i] = lim_.max_velocity[i];
			in_.max_acceleration[i] = lim_.max_acceleration[i];
			in_.max_jerk[i] = lim_.max_jerk[i];
			in_.target_position[i] = current_position[i];   // 未接目标前 = 保持
			last_target_[i] = current_position[i];
		}
		otg_.reset();   // 强制下拍重算
		initialized_ = true;
	}

	// 每拍: target = 上层最新目标点 (点流语义); out_pos = 本拍输出 (恒有效, 见契约)。
	// [[nodiscard]]: 忽略 Ok/Hold 的分流在控制语境几乎必错 —— 编译期强制
	[[nodiscard]] UpdateResult update(std::array<double, DOFs> target, std::array<double, DOFs> & out_pos)
	{
		++update_count_;
		if (!initialized_)
		{
			hold(NotInitialized, target, out_pos, true);
			return UpdateResult::Hold;   // 未 reset: 无安全基准, 输出 = 未定义调用方状态
		}

		// ---- 输入消毒 1: NaN/Inf 拒绝 (输入问题: 不推进 last_target_, 等上层改正) ----
		for (std::size_t i = 0; i < DOFs; ++i)
		{
			if (!std::isfinite(target[i]))
			{
				hold(NonFiniteTarget, target, out_pos, false);
				return UpdateResult::Hold;
			}
		}
		// ---- 输入消毒 2: 目标跳变限幅 (防病态跳变触发数值边界) ----
		if (max_target_jump_ > 0.0)
		{
			for (std::size_t i = 0; i < DOFs; ++i)
			{
				const double d = target[i] - last_target_[i];
				if (std::fabs(d) > max_target_jump_)
				{
					target[i] = last_target_[i] + std::copysign(max_target_jump_, d);
				}
			}
		}

		// ---- 目标摄入 (消毒+限幅后) → Ruckig 输入 ----
		for (std::size_t i = 0; i < DOFs; ++i)
		{
			in_.target_position[i] = target[i];
		}

		// ---- 调用 Ruckig ----
		const auto r = otg_.update(in_, out_);
		last_duration_ = out_.trajectory.get_duration() - out_.time;   // 剩余时长 (健康指标)
		if (last_duration_ < 0.0)
		{
			last_duration_ = 0.0;
		}

		// ---- 返回码检查: Error* 一律保持 (绝不使用失败计算的输出) ----
		if (r != ruckig::Result::Working && r != ruckig::Result::Finished)
		{
			// Ruckig 内部错误: 目标本身合法 (已消毒), 推进 last_target_ 到本次尝试的
			// (限幅后) 目标 —— 防止"重复失败 + 跳变限幅"把目标卡死在旧位 (二轮评审)
			for (std::size_t i = 0; i < DOFs; ++i)
			{
				last_target_[i] = target[i];
			}
			hold(static_cast<int>(r), target, out_pos, true);
			return UpdateResult::Hold;
		}

		// ---- 输出校验: isfinite 全查 ----
		for (std::size_t i = 0; i < DOFs; ++i)
		{
			if (!std::isfinite(out_.new_position[i]))
			{
				hold(NonFiniteOutput, target, out_pos, false);
				return UpdateResult::Hold;
			}
		}

		// ---- 采纳: 状态前滚 + 观测 ----
		for (std::size_t i = 0; i < DOFs; ++i)
		{
			out_pos[i] = out_.new_position[i];
			last_out_pos_[i] = out_.new_position[i];
			last_target_[i] = target[i];
		}
		in_.current_position = out_.new_position;
		in_.current_velocity = out_.new_velocity;
		in_.current_acceleration = out_.new_acceleration;
		return UpdateResult::Ok;
	}

	// 观测 (健康监控/日志)。lastDuration = Ruckig 剩余时长 [s] —— 持续大于控制周期
	// 说明目标过于激进 (调参信号); Hold 时可能为 0 (算不出即无轨迹)
	[[nodiscard]] uint64_t updateCount() const {return update_count_;}
	[[nodiscard]] uint64_t errorCount() const {return error_count_;}
	[[nodiscard]] int lastError() const {return last_error_;}
	[[nodiscard]] double lastDuration() const {return last_duration_;}
	[[nodiscard]] std::array<double, DOFs> lastVelocity() const {return out_.new_velocity;}
	[[nodiscard]] std::array<double, DOFs> lastAcceleration() const {return out_.new_acceleration;}
	[[nodiscard]] bool isInitialized() const {return initialized_;}

private:
	// 保持处理: 错误码记账 + (可选推进目标) + otg 重置 + 状态回退 + 输出安全值。
	// advance_target: 仅 Ruckig 内部错误为 true (目标已消毒合法, 推进防卡死);
	//                 输入拒绝为 false (等上层改正)。
	// out_pos: 恒写入 last_out_pos_ (安全保持位) —— "调用方不可能用错"契约。
	void hold(int code, const std::array<double, DOFs> & attempted_target, std::array<double, DOFs> & out_pos, bool advance_target)
	{
		++error_count_;
		last_error_ = code;
		if (advance_target)
		{
			for (std::size_t i = 0; i < DOFs; ++i)
			{
				last_target_[i] = attempted_target[i];
			}
		}
		for (std::size_t i = 0; i < DOFs; ++i)
		{
			out_pos[i] = last_out_pos_[i];   // 契约: Hold 输出 = 安全保持位
			in_.current_position[i] = last_out_pos_[i];
			in_.current_velocity[i] = 0.0;   // 位置模式: 保持位伺服使臂静止, 近似成立
			in_.current_acceleration[i] = 0.0;
			in_.target_position[i] = last_target_[i];
		}
		otg_.reset();   // 强制下拍重算
	}

	ruckig::Ruckig<DOFs> otg_{};
	ruckig::InputParameter<DOFs> in_;
	ruckig::OutputParameter<DOFs> out_;
	Limits lim_{};
	double max_target_jump_{0.1};
	bool initialized_{false};
	std::array<double, DOFs> last_out_pos_{};
	std::array<double, DOFs> last_target_{};
	uint64_t update_count_{0};
	uint64_t error_count_{0};
	int last_error_{NotInitialized};
	double last_duration_{0.0};
};

/*
 * OtgStreamDyn —— 运行期自由度版 OtgStream (2026-10-21, 组合模型容量动态化 L4+L5)。
 *
 * 动机: CM/JS 的 OtgStream<kMaxJoints> 模板参数把关节容量钉进类型 (ruckig 静态
 * DOF 实例化) —— 节点数运行期化后这是最后一处编译期容量耦合。ruckig 社区版原生
 * 支持运行期 DOF (Ruckig<DynamicDOFs=0> + InputParameter<0>(dofs), StandardVector
 * 退化为 std::vector) —— 本类封装该形态, 接口契约与 OtgStream 逐字相同 (消毒→
 * 返回码检查→输出校验→失败保持)。
 *
 * 差异: init 首参 dofs; Limits/目标/输出全部 vector (调用方预分配); 尺寸 init 后
 * 永不变 (publish/read 零分配根基)。n=0 / vector 尺寸不符 → 拒。
 *
 * 性能账 (本机基准): 运行期 DOF 每拍多一层 vector 间接, 24 节点全拍 ~0.3µs vs
 * 静态 ~0.2µs —— 500Hz 占比可忽略; 换取节点数配置轴自由。
 *
 * 线程: 实例每线程一份; 稳态 update 零 malloc (vector 尺寸 init 后不变)。
 */
class OtgStreamDyn
{
public:
	struct Limits
	{
		std::vector<double> max_velocity;
		std::vector<double> max_acceleration;
		std::vector<double> max_jerk;
	};

	enum class UpdateResult : uint8_t
	{
		Ok,
		Hold,
	};

	enum LastError : int
	{
		NotInitialized = -1,
		NonFiniteTarget = 400,
		NonFiniteOutput = 401,
	};

	[[nodiscard]] std::size_t dofs() const { return dofs_; }

	// dofs=自由度数 (节点数); 其余同 OtgStream::init。尺寸不符的 vector → false。
	[[nodiscard]] bool init(std::size_t dofs, double dt, const Limits & limits, double max_target_jump = 0.1)
	{
		if (dofs == 0 || limits.max_velocity.size() != dofs || limits.max_acceleration.size() != dofs || limits.max_jerk.size() != dofs)
		{
			return false;
		}
		for (std::size_t i = 0; i < dofs; ++i)
		{
			if (!std::isfinite(limits.max_velocity[i]) || limits.max_velocity[i] <= 0.0 || !std::isfinite(limits.max_acceleration[i]) || limits.max_acceleration[i] <= 0.0 ||
				!std::isfinite(limits.max_jerk[i]) || limits.max_jerk[i] <= 0.0 || limits.max_velocity[i] > 1e9 || limits.max_acceleration[i] > 1e9 || limits.max_jerk[i] > 1e9)
			{
				return false;
			}
		}
		if (!std::isfinite(dt) || dt <= 0.0)
		{
			return false;
		}
		dofs_ = dofs;
		otg_.emplace(dofs);
		otg_->delta_time = dt;
		in_.emplace(dofs);
		out_.emplace(dofs);
		lim_ = limits;
		max_target_jump_ = max_target_jump;
		last_out_pos_.assign(dofs, 0.0);
		last_target_.assign(dofs, 0.0);
		initialized_ = false;
		update_count_ = 0;
		error_count_ = 0;
		last_error_ = NotInitialized;
		last_duration_ = 0.0;
		return true;
	}

	void scaleVelocityLimits(const std::vector<double> & base, double scale)
	{
		for (std::size_t i = 0; i < dofs_; ++i) lim_.max_velocity[i] = base.at(i) * scale;
	}

	void reset(const std::vector<double> & current_position)
	{
		reset(current_position, {});
	}
	void reset(const std::vector<double> & current_position, const std::vector<double> & current_velocity)
	{
		reset(current_position, current_velocity, {});
	}
	void reset(const std::vector<double> & current_position, const std::vector<double> & current_velocity, const std::vector<double> & current_acceleration)
	{
		if (dofs_ == 0 || !in_ || !otg_)
		{
			return;   // 未 init: 无可重置状态 (与静态版良性 Hold 语义对齐)
		}
		for (std::size_t i = 0; i < dofs_; ++i)
		{
			in_->current_position[i] = current_position[i];
			in_->current_velocity[i] = i < current_velocity.size() ? current_velocity[i] : 0.0;
			in_->current_acceleration[i] = i < current_acceleration.size() ? current_acceleration[i] : 0.0;
			last_out_pos_[i] = current_position[i];
			in_->max_velocity[i] = lim_.max_velocity[i];
			in_->max_acceleration[i] = lim_.max_acceleration[i];
			in_->max_jerk[i] = lim_.max_jerk[i];
			in_->target_position[i] = current_position[i];
			last_target_[i] = current_position[i];
		}
		otg_->reset();
		initialized_ = true;
	}

	// target/out_pos 尺寸必须 == dofs (契约: init 后尺寸不变; 不符 = 调用方 bug, Hold+记账)
	[[nodiscard]] UpdateResult update(std::vector<double> & target, std::vector<double> & out_pos)
	{
		++update_count_;
		if (!initialized_ || target.size() != dofs_)
		{
			hold(NotInitialized, target, out_pos, true);
			return UpdateResult::Hold;
		}
		if (out_pos.size() != dofs_) out_pos.resize(dofs_);

		for (std::size_t i = 0; i < dofs_; ++i)
		{
			if (!std::isfinite(target[i]))
			{
				hold(NonFiniteTarget, target, out_pos, false);
				return UpdateResult::Hold;
			}
		}
		if (max_target_jump_ > 0.0)
		{
			for (std::size_t i = 0; i < dofs_; ++i)
			{
				const double d = target[i] - last_target_[i];
				if (std::fabs(d) > max_target_jump_)
				{
					target[i] = last_target_[i] + std::copysign(max_target_jump_, d);
				}
			}
		}
		for (std::size_t i = 0; i < dofs_; ++i)
		{
			in_->target_position[i] = target[i];
		}

		const auto r = otg_->update(*in_, *out_);
		last_duration_ = out_->trajectory.get_duration() - out_->time;
		if (last_duration_ < 0.0)
		{
			last_duration_ = 0.0;
		}

		if (r != ruckig::Result::Working && r != ruckig::Result::Finished)
		{
			for (std::size_t i = 0; i < dofs_; ++i)
			{
				last_target_[i] = target[i];
			}
			hold(static_cast<int>(r), target, out_pos, true);
			return UpdateResult::Hold;
		}

		for (std::size_t i = 0; i < dofs_; ++i)
		{
			if (!std::isfinite(out_->new_position[i]))
			{
				hold(NonFiniteOutput, target, out_pos, false);
				return UpdateResult::Hold;
			}
		}

		for (std::size_t i = 0; i < dofs_; ++i)
		{
			out_pos[i] = out_->new_position[i];
			last_out_pos_[i] = out_->new_position[i];
			last_target_[i] = target[i];
		}
		in_->current_position = out_->new_position;
		in_->current_velocity = out_->new_velocity;
		in_->current_acceleration = out_->new_acceleration;
		return UpdateResult::Ok;
	}

	[[nodiscard]] uint64_t updateCount() const {return update_count_;}
	[[nodiscard]] uint64_t errorCount() const {return error_count_;}
	[[nodiscard]] int lastError() const {return last_error_;}
	[[nodiscard]] double lastDuration() const {return last_duration_;}
	[[nodiscard]] const std::vector<double> & lastVelocity() const {return out_->new_velocity;}
	[[nodiscard]] const std::vector<double> & lastAcceleration() const {return out_->new_acceleration;}
	[[nodiscard]] bool isInitialized() const {return initialized_;}

private:
	void hold(int code, const std::vector<double> & attempted_target, std::vector<double> & out_pos, bool advance_target)
	{
		if (dofs_ == 0 || !in_ || !out_ || !otg_)
		{
			return;   // 未 init: 无安全保持位可写, 无状态机可重置 (静态版同场景=良性 Hold, 动态版不能解引用空 optional)
		}
		++error_count_;
		last_error_ = code;
		if (out_pos.size() != dofs_) out_pos.resize(dofs_);
		const bool target_ok = attempted_target.size() == dofs_;
		if (advance_target && !target_ok)
		{
			advance_target = false;   // 短 target 禁止推进 last_target_ (OOB 读防护)
		}
		if (advance_target)
		{
			for (std::size_t i = 0; i < dofs_; ++i)
			{
				last_target_[i] = attempted_target[i];
			}
		}
		for (std::size_t i = 0; i < dofs_; ++i)
		{
			out_pos[i] = last_out_pos_[i];
			in_->current_position[i] = last_out_pos_[i];
			in_->current_velocity[i] = 0.0;
			in_->current_acceleration[i] = 0.0;
			in_->target_position[i] = last_target_[i];
		}
		otg_->reset();
	}

	std::size_t dofs_ = 0;
	// Ruckig<0> 无默认构造 (运行期 DOF 须构造入参) → optional, init 期 emplace
	std::optional<ruckig::Ruckig<ruckig::DynamicDOFs>> otg_;
	std::optional<ruckig::InputParameter<ruckig::DynamicDOFs>> in_;
	std::optional<ruckig::OutputParameter<ruckig::DynamicDOFs>> out_;
	Limits lim_{};
	double max_target_jump_{0.1};
	bool initialized_{false};
	std::vector<double> last_out_pos_;
	std::vector<double> last_target_;
	uint64_t update_count_{0};
	uint64_t error_count_{0};
	int last_error_{NotInitialized};
	double last_duration_{0.0};
};

/*
 * VelocityStream —— 速度域点流整形 (2026-10-15, 底盘域: cmd_vel 的 vx,vy,ω 整形)。
 * OtgStream 的姊妹类, 同一份防御纪律 (输入消毒→返回码检查→输出校验→失败保持),
 * 消费 ruckig v0.14 的 ControlInterface::Velocity (velocity_second/third_step 独立步进源)。
 *
 * 与 OtgStream (位置域) 的两点差异:
 *   - 无目标跳变限幅: 速度目标"跳"是常态 (点流语义), 整形本来就是干这个的;
 *     越界目标直接钳到 ±max_velocity (幅值防御)
 *   - Hold 输出 = 上一拍安全保持速度 (输出恒有效契约同款)。注: 保持速度≠停车,
 *     停车安全语义住调用方上层 (BaseTwistController 的 cmd 超时→零速), 两层各司其职
 *
 * 线程: 实例每线程一份; 稳态 update 零 malloc (与 OtgStream 同契约)。
 */
template <std::size_t DOFs>
class VelocityStream
{
public:
	struct Limits
	{
		std::array<double, DOFs> max_velocity;      // 速度幅值界 (目标钳位+轨迹界)
		std::array<double, DOFs> max_acceleration;
		std::array<double, DOFs> max_jerk;
	};

	enum class UpdateResult : uint8_t
	{
		Ok,
		Hold,
	};

	enum LastError : int
	{
		NotInitialized = -1,
		NonFiniteTarget = 400,
		NonFiniteOutput = 401,
	};

	[[nodiscard]] bool init(double dt, const Limits & limits)
	{
		for (std::size_t i = 0; i < DOFs; ++i)
		{
			if (!std::isfinite(limits.max_velocity[i]) || limits.max_velocity[i] <= 0.0 || !std::isfinite(limits.max_acceleration[i]) || limits.max_acceleration[i] <= 0.0 ||
				!std::isfinite(limits.max_jerk[i]) || limits.max_jerk[i] <= 0.0 || limits.max_velocity[i] > 1e9 || limits.max_acceleration[i] > 1e9 || limits.max_jerk[i] > 1e9)
			{
				return false;
			}
		}
		if (!std::isfinite(dt) || dt <= 0.0)
		{
			return false;
		}
		otg_.delta_time = dt;
		lim_ = limits;
		in_.control_interface = ruckig::ControlInterface::Velocity;
		initialized_ = false;
		update_count_ = 0;
		error_count_ = 0;
		last_error_ = NotInitialized;
		return true;
	}

	// 重锚当前速度状态 (激活/错误恢复后; 加速度未知填 0)
	void reset(const std::array<double, DOFs> & current_velocity, const std::array<double, DOFs> & current_acceleration = {})
	{
		for (std::size_t i = 0; i < DOFs; ++i)
		{
			in_.current_velocity[i] = current_velocity[i];
			in_.current_acceleration[i] = current_acceleration[i];
			last_out_vel_[i] = current_velocity[i];
			in_.max_velocity[i] = lim_.max_velocity[i];
			in_.max_acceleration[i] = lim_.max_acceleration[i];
			in_.max_jerk[i] = lim_.max_jerk[i];
			in_.target_velocity[i] = current_velocity[i];   // 未接目标前 = 保持
		}
		otg_.reset();
		initialized_ = true;
	}

	// 每拍: target_velocity = 最新目标速度 (点流); out_vel = 本拍输出速度 (恒有效)。
	// Finished (到达目标速度) 与 Working 同为 Ok —— 稳态跟随即 Finished 循环。
	[[nodiscard]] UpdateResult update(const std::array<double, DOFs> & target_velocity, std::array<double, DOFs> & out_vel)
	{
		++update_count_;
		if (!initialized_)
		{
			hold(NotInitialized, out_vel);
			return UpdateResult::Hold;
		}
		std::array<double, DOFs> target = target_velocity;
		for (std::size_t i = 0; i < DOFs; ++i)
		{
			if (!std::isfinite(target[i]))
			{
				hold(NonFiniteTarget, out_vel);
				return UpdateResult::Hold;
			}
			target[i] = std::clamp(target[i], -lim_.max_velocity[i], lim_.max_velocity[i]);   // 幅值钳 (速度是有符号量)
			in_.target_velocity[i] = target[i];
		}
		const auto r = otg_.update(in_, out_);
		if (r != ruckig::Result::Working && r != ruckig::Result::Finished)
		{
			hold(static_cast<int>(r), out_vel);
			return UpdateResult::Hold;
		}
		for (std::size_t i = 0; i < DOFs; ++i)
		{
			if (!std::isfinite(out_.new_velocity[i]))
			{
				hold(NonFiniteOutput, out_vel);
				return UpdateResult::Hold;
			}
		}
		for (std::size_t i = 0; i < DOFs; ++i)
		{
			out_vel[i] = out_.new_velocity[i];
			last_out_vel_[i] = out_.new_velocity[i];
		}
		in_.current_velocity = out_.new_velocity;
		in_.current_acceleration = out_.new_acceleration;
		return UpdateResult::Ok;
	}

	[[nodiscard]] uint64_t updateCount() const {return update_count_;}
	[[nodiscard]] uint64_t errorCount() const {return error_count_;}
	[[nodiscard]] int lastError() const {return last_error_;}
	[[nodiscard]] std::array<double, DOFs> lastAcceleration() const {return out_.new_acceleration;}
	[[nodiscard]] bool isInitialized() const {return initialized_;}

private:
	void hold(int code, std::array<double, DOFs> & out_vel)
	{
		++error_count_;
		last_error_ = code;
		for (std::size_t i = 0; i < DOFs; ++i)
		{
			out_vel[i] = last_out_vel_[i];   // 契约: Hold 输出 = 上一拍安全保持速度
			in_.current_velocity[i] = last_out_vel_[i];
			in_.current_acceleration[i] = 0.0;
			in_.target_velocity[i] = last_out_vel_[i];
		}
		otg_.reset();
	}

	ruckig::Ruckig<DOFs> otg_{};
	ruckig::InputParameter<DOFs> in_;
	ruckig::OutputParameter<DOFs> out_;
	Limits lim_{};
	bool initialized_{false};
	std::array<double, DOFs> last_out_vel_{};
	uint64_t update_count_{0};
	uint64_t error_count_{0};
	int last_error_{NotInitialized};
};

}  // namespace unistackbot_common
#endif  // UNISTACKBOT_COMMON__OTG_STREAM_HPP_
