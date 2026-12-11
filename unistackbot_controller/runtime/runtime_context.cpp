#include "unistackbot_controller/runtime/runtime_context.hpp"

#include <cstring>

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
	// 收尾兜底: 有界收线程; 超时不销毁插件 (所有权保留, 不阻塞进程退出路径)
	if (running_.load(std::memory_order_acquire))
	{
		running_.store(false, std::memory_order_release);
		if (worker_.joinable())
		{
			worker_.join();
		}
	}
}

pluginlib::ClassLoader<unistackbot_algorithm::ControlAlgorithm> &
AlgorithmRuntime::loader()
{
	// 进程级单例 (Humble 构造即 dlopen 全部插件库; 创建成本一次性)。
	// **故意泄漏**: 静态析构期 dlclose 插件 dso 会让其余静态对象 (spdlog sink 等)
	// 悬挂跨 dso 段错误 (实测 SIGSEGV @ _M_release this=0x301)——loader 永不销毁,
	// 插件 dso 保留至进程退出, 析构在映射内完成。
	static auto * loader_instance =
		new pluginlib::ClassLoader<unistackbot_algorithm::ControlAlgorithm>(
			"unistackbot_algorithm", "unistackbot_algorithm::ControlAlgorithm");
	return *loader_instance;
}

bool AlgorithmRuntime::configure(const std::string & plugin_name,
	const AlgorithmConfig & config, std::string & why)
{
	if (plugin_raw_ != nullptr)
	{
		why = "runtime 已 configure (重复配置拒)";
		return false;
	}
	try
	{
		// 闭包持有 pluginlib::UniquePtr 本体 (销毁走其自带删除器)
		auto up = loader().createUniqueInstance(plugin_name);
		plugin_raw_ = up.get();
		auto held = std::make_shared<unistackbot_plugin::UniquePtrBox>(std::move(up));
		plugin_destroy_ = [held]() { held->ptr.reset(); };
		via_loader_ = true;
	}
	catch (const std::exception & e)
	{
		why = "插件创建失败 '" + plugin_name + "': " + e.what();
		return false;
	}
	plugin_name_ = plugin_name;
	return configureCommon(config, why);
}

bool AlgorithmRuntime::configureDirect(unistackbot_algorithm::ControlAlgorithm * owned,
	const AlgorithmConfig & config, std::string & why)
{
	// 直连构造 (共享注册库被他终端构建阻塞时的 A 专用验证路径; 所有权归 runtime)
	if (plugin_raw_ != nullptr || owned == nullptr)
	{
		why = "runtime 已 configure 或空插件";
		return false;
	}
	plugin_raw_ = owned;
	plugin_destroy_ = [owned]() { delete owned; };
	via_loader_ = false;
	plugin_name_ = "direct";
	return configureCommon(config, why);
}

bool AlgorithmRuntime::configureCommon(const AlgorithmConfig & config, std::string & why)
{
	dt_s_ = config.dt_s;
	const auto r = plugin_raw_->configure(config);
	if (r.code != unistackbot_algorithm::Status::kOk)
	{
		why = std::string("插件 configure 拒: ") + r.reason;
		plugin_destroy_();
		plugin_raw_ = nullptr;
		return false;
	}
	// 交换通道装配期定容: n_ = **每帧元素数** (本运行时每帧恰 1 个快照; publish/read
	// 尺寸契约 n==n_ 否则静默丢弃——实测踩坑)。cmd_q_ 编译期容量, 无需 init。
	obs_ch_.init(1, ObservationView{});
	out_ch_.init(1, CycleOutput{});
	return true;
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
	const auto r = plugin_raw_->activate(anchor);
	if (r.code != unistackbot_algorithm::Status::kOk)
	{
		why = std::string("插件 activate 拒: ") + r.reason;
		return false;
	}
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
	activated_.store(false, std::memory_order_release);
	if (r.code != unistackbot_algorithm::Status::kOk)
	{
		why = std::string("插件 deactivate 异常: ") + r.detail;
		return false;
	}
	if (request.allow_brake && !r.brake_state_reported)
	{
		// 插件侧停止未完成 → 同样保留所有权 (不销毁不冒充)
		why = "插件软停未在预算内完成; 对象保留";
		return false;
	}
	plugin_destroy_();
	plugin_raw_ = nullptr;   // 全部收尾完成才归还
	return true;
}

void AlgorithmRuntime::rtPushObservation(const ObservationView & view)
{
	obs_ch_.publish(&view, 1);
}

bool AlgorithmRuntime::rtTakeOutput(CycleOutput & dst)
{
	std::uint64_t seq = 0;
	return out_ch_.read(&dst, 1, seq);
}

void AlgorithmRuntime::setHostStopTransaction(std::uint64_t tx_id)
{
	host_stop_tx_.store(tx_id, std::memory_order_release);
}

std::uint64_t AlgorithmRuntime::submitAsync(const AlgorithmCommand & cmd)
{
	const std::uint64_t ticket = ++ticket_counter_;
	RuntimeCommand entry;
	entry.cmd = cmd;
	entry.ticket = ticket;
	if (!cmd_q_.push(entry))
	{
		// 队列满: 直接拒 (信箱给拒绝结果, 不静默丢)
		std::lock_guard<std::mutex> lk(mailbox_mu_);
		AdmissionMailbox & m = mailboxes_[ticket];
		m.admission.kind = AdmissionKind::kRejected;
		m.admission.reason = unistackbot_algorithm::AdmissionReason::kCapacity;
		m.detail = "command queue full";
		mailbox_cv_.notify_all();
	}
	return ticket;
}

bool AlgorithmRuntime::waitAdmission(std::uint64_t ticket, int timeout_ms, AdmissionMailbox & out)
{
	std::unique_lock<std::mutex> lk(mailbox_mu_);
	const bool ok = mailbox_cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), [&] {
		return mailboxes_.count(ticket) != 0;
	});
	if (!ok)
	{
		return false;
	}
	out = mailboxes_[ticket];
	mailboxes_.erase(ticket);
	return true;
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
	CycleInput input{};
	input.actual_dt_s = dt_s_;
	CycleOutput out{};
	while (running_.load(std::memory_order_acquire))
	{
		const auto cycle_start = std::chrono::steady_clock::now();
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
			(void)a;   // epoch 权威值随下一拍 output_epoch 交付 (适配器受理自增)
		}
		// ② 命令队列排空 (有界: 每循环至多 8 条, 余量下循环续)
		for (int n = 0; n < 8; ++n)
		{
			RuntimeCommand entry;
			if (!cmd_q_.pop(entry))
			{
				break;
			}
			const Admission a = plugin_raw_->submit(entry.cmd, input.observation);
			std::lock_guard<std::mutex> lk(mailbox_mu_);
			AdmissionMailbox & m = mailboxes_[entry.ticket];
			m.admission = a;
			if (a.kind == AdmissionKind::kAccepted)
			{
				m.mode_epoch = last_epoch_.load(std::memory_order_acquire) + 1;   // 适配器受理恰 +1
			}
			m.detail = "ok";
			mailbox_cv_.notify_all();
		}
		// ③ 最新观测快照 (无新帧沿用旧值——RT 侧持续 publish 则每循环有新帧)
		ObservationView view{};
		std::uint64_t oseq = 0;
		if (obs_ch_.read(&view, 1, oseq))
		{
			input.observation = view;
		}
		input.stop_transaction_id = tx;   // 本拍若消费了宿主停止旗, 带入事务号供 echo 绑定
		// ④ 单一串行 step (同版快照进出)
		out = CycleOutput{};
		const auto sr = plugin_raw_->step(input, out);
		if (sr == unistackbot_algorithm::StepResult::kFault)
		{
			// 故障: 状态置 Fault, 循环保 (插件自持安全语义), 不再外发新参考
			last_state_.store(unistackbot_algorithm::AlgorithmState::kFault,
				std::memory_order_release);
		}
		else
		{
			// ⑤ 输出发布 (RT 取) + 状态/代次缓存 + 账本 + 事件
			(void)out_ch_.publish(&out, 1);
			last_state_.store(out.state, std::memory_order_release);
			last_epoch_.store(out.output_epoch, std::memory_order_release);
			accountPlanResults(out);
			for (std::size_t i = 0; i < out.event_count; ++i)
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
		}
		// ⑥ 节拍 (非 RT 线程 sleep; 相位漂移可容忍, 五方法串行是硬约束)
		const auto next = cycle_start + std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::duration<double>(dt_s_));
		std::this_thread::sleep_until(next);
	}
	worker_exited_.store(true, std::memory_order_release);
}

void AlgorithmRuntime::accountPlanResults(CycleOutput & out)
{
	for (std::size_t i = 0; i < out.plan_result_count; ++i)
	{
		const auto & d = out.plan_results[i];
		std::lock_guard<std::mutex> lk(ledger_mu_);
		bool found = false;
		for (auto & e : ledger_)
		{
			if (std::memcmp(e.request_id.bytes, d.request_id.bytes, sizeof(e.request_id.bytes)) == 0)
			{
				e.final_state = d;
				e.state = 4;   // Completed (终态入账)
				e.completed_ns = static_cast<std::uint64_t>(
					std::chrono::duration_cast<std::chrono::nanoseconds>(
						std::chrono::steady_clock::now().time_since_epoch()).count());
				found = true;
				break;
			}
		}
		if (!found)
		{
			PlanLedgerEntry e;
			e.request_id = d.request_id;
			e.module_sequence = d.module_sequence;
			e.final_state = d;
			e.state = 4;
			e.completed_ns = static_cast<std::uint64_t>(
				std::chrono::duration_cast<std::chrono::nanoseconds>(
					std::chrono::steady_clock::now().time_since_epoch()).count());
			ledger_.push_back(e);
		}
	}
	// 终态先入账后通知 (账本更新完成才回调)
	if (out.plan_result_count != 0 && plan_cb_)
	{
		std::lock_guard<std::mutex> lk(ledger_mu_);
		for (std::size_t i = 0; i < out.plan_result_count; ++i)
		{
			for (const auto & e : ledger_)
			{
				if (std::memcmp(e.request_id.bytes, out.plan_results[i].request_id.bytes,
						sizeof(e.request_id.bytes)) == 0)
				{
					plan_cb_(e);
					break;
				}
			}
		}
	}
}

}  // namespace unistackbot_controller
