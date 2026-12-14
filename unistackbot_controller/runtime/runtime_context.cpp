#include "runtime/runtime_context.hpp"

#include <cstring>
#include <algorithm>
#include <cmath>

namespace unistackbot_controller
{
using unistackbot_algorithm::Admission;
using unistackbot_algorithm::AdmissionKind;
using unistackbot_algorithm::AlgorithmCommand;
using unistackbot_algorithm::AlgorithmConfig;
using unistackbot_algorithm::CycleInput;
using unistackbot_algorithm::CycleOutput;
using unistackbot_algorithm::DeactivateRequest;
using unistackbot_algorithm::EventOut;
using unistackbot_algorithm::ObservationView;

AlgorithmRuntime::~AlgorithmRuntime()
{
	running_.store(false);
	if (worker_.joinable()) worker_.join();
	if (plugin_raw_ && plugin_destroy_) plugin_destroy_();
}

bool AlgorithmRuntime::configureDirect(unistackbot_algorithm::ControlAlgorithm * owned,
	const AlgorithmConfig & config, std::string & why, RuntimeCapacityConfig capacity)
{
	// 直连构造 (共享注册库被他终端构建阻塞时的 A 专用验证路径; 所有权归 runtime)
	if (plugin_raw_ != nullptr || owned == nullptr)
	{
		why = "runtime 已 configure 或空插件";
		return false;
	}
	plugin_raw_ = owned;
	plugin_destroy_ = [owned]() { delete owned; };
	plugin_name_ = "direct";
	return configureCommon(config, why, capacity);
}

bool AlgorithmRuntime::configureCommon(const AlgorithmConfig & config, std::string & why, RuntimeCapacityConfig capacity) try
{
	resource_capacity_ = config.command_resources.count;
	ee_capacity_ = config.end_effectors.count;
	if ((capacity.resource_capacity && capacity.resource_capacity != resource_capacity_) ||
		(capacity.observation_capacity && capacity.observation_capacity != config.observation_bindings.count) ||
		(capacity.end_effector_capacity && capacity.end_effector_capacity != ee_capacity_) ||
		!std::isfinite(config.dt_s) || config.dt_s <= 0 ||
		(resource_capacity_ && !config.command_resources.data) ||
		(ee_capacity_ && !config.end_effectors.data) ||
		(config.observation_bindings.count && !config.observation_bindings.data)) {
		why = "invalid cycle time or configuration span";
		plugin_destroy_(); plugin_raw_ = nullptr; return false;
	}
	if (!capacity.interface_ref_capacity) capacity.interface_ref_capacity = resource_capacity_;
	for (auto n : {resource_capacity_, ee_capacity_, config.observation_bindings.count,
		capacity.interface_ref_capacity, capacity.command_queue_depth,
		capacity.max_plan_results_per_cycle, capacity.max_events_per_cycle})
	{
		if (n > capacity.safety_resource_guard || !capacity.command_queue_depth ||
			!resource_capacity_ || config.abi_version != unistackbot_algorithm::kAlgorithmAbiVersion)
		{
			why = "invalid ABI or configured capacity";
			plugin_destroy_();
			plugin_raw_ = nullptr;
			return false;
		}
	}
	obs_ch_.configure([&](ObservationSlot & s) { s.fields.resize(config.observation_bindings.count); });
	out_ch_.configure([&](OutputSlot & s) {
		s.refs.resize(capacity.interface_ref_capacity);
		s.plans.resize(capacity.max_plan_results_per_cycle);
		s.events.resize(capacity.max_events_per_cycle);
	});
	commands_.resize(capacity.command_queue_depth);
	receipts_.clear();
	receipts_.resize(capacity.command_queue_depth);
	for (auto & c : commands_) {
		c.names.reset(new unistackbot_algorithm::ResourceName[resource_capacity_]);
		c.values.resize(resource_capacity_);
		c.targets.resize(ee_capacity_);
		c.offsets.resize(ee_capacity_);
		c.direct_refs.resize(capacity.interface_ref_capacity);
	}
	ledger_.clear();
	ledger_.reserve(capacity.safety_resource_guard);
	head_.store(0); tail_.store(0);
	host_stop_tx_.store(0);
	last_epoch_.store(0);
	last_state_.store(unistackbot_algorithm::AlgorithmState::kReady);
	protection_latched_.store(false);
	dt_s_ = config.dt_s;
	const auto r = plugin_raw_->configure(config);
	if (r.code != unistackbot_algorithm::Status::kOk)
	{
		why = std::string("插件 configure 拒: ") + r.reason;
		plugin_destroy_();
		plugin_raw_ = nullptr;
		return false;
	}
	return true;
}

catch (const std::exception & e)
{
	plugin_destroy_();
	plugin_raw_ = nullptr;
	why = e.what();
	return false;
}

bool AlgorithmRuntime::activate(const ObservationView & anchor, std::string & why)
{
	if (plugin_raw_ == nullptr)
	{
		why = "未 configure";
		return false;
	}
	if (activated_.load(std::memory_order_acquire))
	{
		why = "已激活";
		return false;
	}
	auto & seed = obs_ch_.write();
	if (anchor.fields.count != seed.fields.size() || (anchor.fields.count && !anchor.fields.data)) {
		why = "anchor binding count mismatch";
		return false;
	}
	if (seed.fields.data() != anchor.fields.data && anchor.fields.count)
		std::copy_n(anchor.fields.data, anchor.fields.count, seed.fields.data());
	seed.meta = anchor;
	seed.meta.fields = {seed.fields.data(), seed.fields.size()};
	const auto r = plugin_raw_->activate(seed.meta);
	if (r.code != unistackbot_algorithm::Status::kOk)
	{
		why = std::string("插件 activate 拒: ") + r.reason;
		return false;
	}
	obs_ch_.publish();
	worker_exited_.store(false);
	running_.store(true, std::memory_order_release);
	worker_ = std::thread([this]() { workerMain(); });
	activated_.store(true, std::memory_order_release);
	return true;
}

bool AlgorithmRuntime::deactivate(const DeactivateRequest & request, std::string & why)
{
	if (!activated_.load(std::memory_order_acquire))
	{
		why = "未激活";
		return false;
	}
	// 停 worker 循环 (有界): worker 退出旗置位后 join 才零等待
	running_.store(false, std::memory_order_release);
	const auto deadline =
		std::chrono::steady_clock::now() + std::chrono::nanoseconds(request.phase_deadline_ns);
	while (!worker_exited_.load(std::memory_order_acquire))
	{
		if (std::chrono::steady_clock::now() >= deadline)
		{
			break;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(2));
	}
	if (worker_.joinable())
	{
		if (!worker_exited_.load(std::memory_order_acquire))
		{
			// 超时保留所有权: 不析构不冒充 (thread 保持 joinable, 宿主可再次 deactivate)
			why = "worker 线程未在 phase 预算内退出; 对象保留";
			return false;
		}
		worker_.join();
	}
	const auto r = plugin_raw_->deactivate(request);
	if (r.code != unistackbot_algorithm::Status::kOk)
	{
		why = std::string("插件 deactivate 异常: ") + r.detail;
		return false;
	}
	if (!r.threads_stopped || (request.allow_brake && !r.brake_state_reported))
	{
		// 插件侧停止未完成 → 同样保留所有权 (不销毁不冒充)
		why = "插件软停未在预算内完成; 对象保留";
		return false;
	}
	activated_.store(false, std::memory_order_release);
	plugin_destroy_();
	plugin_raw_ = nullptr;   // 全部收尾完成才归还
	return true;
}

bool AlgorithmRuntime::rtTakeOutput(CycleOutput & dst, std::uint64_t * stop_generation)
{
	const auto * slot = out_ch_.take();
	if (!slot) return false;
	if (stop_generation) *stop_generation = slot->stop_generation;
	dst = slot->meta;
	return true;
}

void AlgorithmRuntime::setHostStopTransaction(std::uint64_t tx_id)
{
	host_stop_tx_.store(tx_id, std::memory_order_release);
}

std::uint64_t AlgorithmRuntime::submitAsync(const AlgorithmCommand & cmd,
	std::uint64_t recovery_generation)
{
	std::lock_guard<std::mutex> lk(mailbox_mu_);
	const auto tail = tail_.load(std::memory_order_relaxed);
	if (!running_.load() || tail - head_.load(std::memory_order_acquire) >= commands_.size() ||
		cmd.joint_targets.count > resource_capacity_ || cmd.values.count > resource_capacity_ ||
		cmd.direct_refs.count > commands_.front().direct_refs.size() || (cmd.direct_refs.count && !cmd.direct_refs.data) ||
		cmd.ee_targets.count > ee_capacity_ || cmd.ee_offsets.count > ee_capacity_ ||
		(cmd.joint_targets.count && !cmd.joint_targets.data) || (cmd.values.count && !cmd.values.data) ||
		(cmd.ee_targets.count && !cmd.ee_targets.data) || (cmd.ee_offsets.count && !cmd.ee_offsets.data)) return 0;
	const auto ticket = ticket_counter_.load() + 1;
	auto & receipt = receipts_[ticket % receipts_.size()];
	if (receipt.ticket) return 0;
	ticket_counter_.store(ticket);
	receipt.ticket = ticket;
	receipt.ready = false;
	auto & entry = commands_[tail % commands_.size()];
	entry.assign(cmd);
	entry.ticket = ticket;
	entry.recovery_generation = recovery_generation;
	tail_.store(tail + 1, std::memory_order_release);
	return ticket;
}

bool AlgorithmRuntime::waitAdmission(std::uint64_t ticket, int timeout_ms, AdmissionMailbox & out)
{
	if (!ticket) {
		out.admission = {AdmissionKind::kRejected, unistackbot_algorithm::AdmissionReason::kCapacity, 0, false};
		return true;
	}
	std::unique_lock<std::mutex> lk(mailbox_mu_);
	if (receipts_.empty()) return false;
	auto & r = receipts_[ticket % receipts_.size()];
	if (r.ticket != ticket) return false;
	bool ready = mailbox_cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), [&]{ return r.ready; });
	if (ready) out = r.result;
	r.ticket = 0;
	return ready;
}

bool AlgorithmRuntime::queryReceipt(const unistackbot_algorithm::Uuid & request_id,
	PlanLedgerEntry & out) const
{
	std::lock_guard<std::mutex> lk(ledger_mu_);
	for (const auto & e : ledger_)
	{
		if (std::memcmp(e.request_id.bytes, request_id.bytes, sizeof(e.request_id.bytes)) == 0)
		{
			out = e;
			return true;
		}
	}
	return false;
}

void AlgorithmRuntime::workerMain()
{
	std::uint64_t stop_generation = 0;
	CycleInput input{};
	input.actual_dt_s = dt_s_;

	while (running_.load(std::memory_order_acquire))
	{
		const auto cycle_start = std::chrono::steady_clock::now();
		if (const auto * latest = obs_ch_.take()) input.observation = latest->meta;
		// ① 停止快路径优先 (不排在慢 submit 之后): 宿主停止旗 → 立即经唯一 submit(kStop)
		const std::uint64_t tx = host_stop_tx_.exchange(0, std::memory_order_acq_rel);
		if (tx != 0)
		{
			// 宿主生成的停止命令: 身份 = 事务号填充 (适配器拒全零 UUID——实测踩坑)
			AlgorithmCommand stop{};
			stop.type = unistackbot_algorithm::CommandType::kStop;
			for (int i = 0; i < 16; ++i)
			{
				stop.request_id.bytes[i] = static_cast<std::uint8_t>(
					0x70 + i);   // 宿主停止身份 (0x70 前缀, 与客户端 0xA0/0xC0 段区分)
			}
			stop.valid_for_ns = 1000000000ULL;
			stop.generated_ns = static_cast<std::uint64_t>(
				std::chrono::duration_cast<std::chrono::nanoseconds>(cycle_start.time_since_epoch())
					.count());
			const Admission a = plugin_raw_->submit(stop, input.observation);
			if (a.kind == AdmissionKind::kAccepted) stop_generation = tx;
		}
		// ② 命令队列排空 (有界: 每循环至多 8 条, 余量下循环续)
		for (int n = 0; n < 8; ++n)
		{
			const auto head = head_.load(std::memory_order_relaxed);
			if (head == tail_.load(std::memory_order_acquire))
			{
				break;
			}
			const auto & entry = commands_[head % commands_.size()];
			const auto ticket = entry.ticket;
			const bool resume = entry.cmd.type == unistackbot_algorithm::CommandType::kResume;
			Admission a{AdmissionKind::kRejected, unistackbot_algorithm::AdmissionReason::kSoftStop, 0, false};
			// Only /recover for this exact stop may resume. A queued client Resume
			// or a rejected plugin Stop must never reopen the command path.
			if (entry.recovery_generation == stop_generation &&
				(!stop_generation || (resume && !tx && input.observation.anchor_valid)))
				a = submitCommand(entry.cmd, input.observation);
			if (stop_generation && resume && a.kind == AdmissionKind::kAccepted) {
				// Discard the braking trajectory and re-anchor on the worker's latest snapshot.
				if (plugin_raw_->activate(input.observation).code == unistackbot_algorithm::Status::kOk)
					stop_generation = 0;
				else
					a = {AdmissionKind::kRejected, unistackbot_algorithm::AdmissionReason::kNotReady, 0, false};
			}
			head_.store(head + 1, std::memory_order_release);
			std::lock_guard<std::mutex> lk(mailbox_mu_);
			auto & r = receipts_[ticket % receipts_.size()];
			if (r.ticket != ticket) continue;
			r.result.admission = a;
			r.result.mode_epoch = last_epoch_.load() + (a.kind == AdmissionKind::kAccepted);
			r.ready = true;
			mailbox_cv_.notify_all();
		}
		// ③ 最新观测快照 (无新帧沿用旧值——RT 侧持续 publish 则每循环有新帧)
		input.stop_transaction_id = tx;   // 本拍若消费了宿主停止旗, 带入事务号供 echo 绑定
		// ④ 单一串行 step (同版快照进出)
		auto & slot = out_ch_.write();
		slot.prepare();
		slot.stop_generation = stop_generation;
		auto & out = slot.meta;
		const auto sr = plugin_raw_->step(input, out);
		if (!slot.valid() || sr == unistackbot_algorithm::StepResult::kFault)
		{
			latchProtection();
			// 故障: 状态置 Fault, 循环保 (插件自持安全语义), 不再外发新参考
			last_state_.store(unistackbot_algorithm::AlgorithmState::kFault,
				std::memory_order_release);
		}
		else
		{
			// ⑤ 输出发布 (RT 取) + 状态/代次缓存 + 账本 + 事件

			last_state_.store(out.state, std::memory_order_release);
			last_epoch_.store(out.output_epoch, std::memory_order_release);
			accountPlanResults(out);
			for (std::size_t i = 0; i < out.events.count; ++i)
			{
				if (event_cb_)
				{
					event_cb_(out.events[i]);
				}
				if (out.events[i].code == 5)
				{
					protection_latched_.store(true, std::memory_order_release);   // 内部失效停 → 保护锁存
				}
			}
			out_ch_.publish();
		}
		// ⑥ 节拍 (非 RT 线程 sleep; 相位漂移可容忍, 五方法串行是硬约束)
		const auto next = cycle_start + std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::duration<double>(dt_s_));
		std::this_thread::sleep_until(next);
	}
	worker_exited_.store(true, std::memory_order_release);
}

Admission AlgorithmRuntime::submitCommand(const AlgorithmCommand & command, const ObservationView & observation)
{
	using unistackbot_algorithm::CommandType;
	if (command.generated_ns > 0) {
		const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::steady_clock::now().time_since_epoch()).count();
		if (command.generated_ns > now || static_cast<std::uint64_t>(now - command.generated_ns) >= command.valid_for_ns)
			return {AdmissionKind::kRejected, unistackbot_algorithm::AdmissionReason::kExpired, 0, false};
	}
	const bool plan = command.type == CommandType::kJointPlan || command.type == CommandType::kCartesianPlan ||
		command.type == CommandType::kCartesianPlanOffset;
	if (!plan) return plugin_raw_->submit(command, observation);

	// Only the worker inserts entries. Reserve room before allowing a new plan to execute.
	PlanLedgerEntry entry;
	const bool known = queryReceipt(command.request_id, entry);
	if (!known && ledger_.size() == ledger_.capacity())
		return {AdmissionKind::kRejected, unistackbot_algorithm::AdmissionReason::kCapacity, 0, false};

	const Admission admission = plugin_raw_->submit(command, observation);
	if (!known && admission.kind == AdmissionKind::kAccepted) {
		entry.request_id = command.request_id;
		entry.module_sequence = admission.module_sequence;
		entry.state = 2;
		std::lock_guard<std::mutex> lock(ledger_mu_);
		ledger_.push_back(entry);
	}
	return admission;
}

void AlgorithmRuntime::accountPlanResults(CycleOutput & out)
{
	for (std::size_t i = 0; i < out.plan_results.count; ++i) {
		const auto & delivery = out.plan_results[i];
		PlanLedgerEntry completed;
		completed.request_id = delivery.request_id;
		completed.module_sequence = delivery.module_sequence;
		completed.final_state = delivery;
		completed.state = 4;
		completed.completed_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::steady_clock::now().time_since_epoch()).count();
		std::lock_guard<std::mutex> lock(ledger_mu_);
		auto it = std::find_if(ledger_.begin(), ledger_.end(), [&](const auto & entry) {
			return std::memcmp(entry.request_id.bytes, delivery.request_id.bytes, sizeof(delivery.request_id.bytes)) == 0;
		});
		if (it != ledger_.end()) *it = completed;
		else if (ledger_.size() < ledger_.capacity()) ledger_.push_back(completed);
		else { latchProtection(); return; }
	}
	if (plan_cb_) {
		for (std::size_t i = 0; i < out.plan_results.count; ++i) {
			PlanLedgerEntry entry;
			if (queryReceipt(out.plan_results[i].request_id, entry)) plan_cb_(entry);
		}
	}
}

}  // namespace unistackbot_controller
