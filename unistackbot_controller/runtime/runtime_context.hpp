#ifndef UNISTACKBOT_CONTROLLER__RUNTIME__RUNTIME_CONTEXT_HPP_
#define UNISTACKBOT_CONTROLLER__RUNTIME__RUNTIME_CONTEXT_HPP_

// async_worker exchanges borrowed frames through common SPSC slots.
// inline_rt runs the same cycle synchronously, with exclusive caller ownership.
// Lifecycle calls are serialized by the owner. A failed drain retains the plugin.
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "runtime/slot_arena.hpp"
#include "unistackbot_algorithm/control/algorithm.hpp"
#include "unistackbot_algorithm/control/contract_version.hpp"

namespace unistackbot_controller
{

// Zero timestamp is reserved for internal control transactions.
inline bool commandFresh(const unistackbot_algorithm::AlgorithmCommand & command)
{
	if (command.generated_ns > 0) {
		const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::steady_clock::now().time_since_epoch()).count();
		if (command.generated_ns > now || static_cast<std::uint64_t>(now - command.generated_ns) >= command.valid_for_ns)
			return false;
	}
	return true;
}

// 受理结果信箱 (服务线程等待; 非 RT)
struct AdmissionMailbox
{
	unistackbot_algorithm::Admission admission;
	std::uint64_t mode_epoch = 0;
	std::string detail;
};

// 计划账本条目 (终态先入账, 后通知)
struct PlanLedgerEntry
{
	unistackbot_algorithm::Uuid request_id{};
	std::uint64_t module_sequence = 0;
	std::uint8_t state = 0;   // 0 Pending / 2 Active / 4 Completed / 3 Rejected
	unistackbot_algorithm::PlanResultDelivery final_state{};
	std::uint64_t completed_ns = 0;
};

class AlgorithmRuntime
{
public:
	using EventCallback = std::function<void(const unistackbot_algorithm::EventOut &)>;
	using PlanNotifyCallback = std::function<void(const PlanLedgerEntry &)>;

	AlgorithmRuntime() = default;
	~AlgorithmRuntime();

	AlgorithmRuntime(const AlgorithmRuntime &) = delete;
	AlgorithmRuntime & operator=(const AlgorithmRuntime &) = delete;

	// ── 非 RT 生命周期 (宿主回调上下文) ──
	[[nodiscard]] bool configureOwned(std::string name,
		std::shared_ptr<unistackbot_algorithm::ControlAlgorithm> owned,
		const unistackbot_algorithm::AlgorithmConfig & config, std::string & why, RuntimeCapacityConfig capacity = {});
	[[nodiscard]] bool configureDirect(unistackbot_algorithm::ControlAlgorithm * owned,
		const unistackbot_algorithm::AlgorithmConfig & config, std::string & why, RuntimeCapacityConfig capacity = {});
	// 锚定观测，仅异步模式启动 worker
	[[nodiscard]] bool activate(const unistackbot_algorithm::ObservationView & anchor,
		std::string & why);
	// 有界停用: 关闭入口，等待在途调用退出后执行 deactivate。 超时**保留所有权**返 false
	[[nodiscard]] bool deactivate(const unistackbot_algorithm::DeactivateRequest & request,
		std::string & why);

	// ── RT 侧 (update; 无锁) ──
	ObservationSlot & observationSlot() { return obs_ch_.writeSlot(); }
	void rtPublishObservation() { obs_ch_.publishSlot(); }
	// Returned spans are borrowed until the next inline call or deactivation.
	[[nodiscard]] bool rtStepInline(const unistackbot_algorithm::ObservationView & obs,
		unistackbot_algorithm::CycleOutput & out, std::uint64_t * stop_generation = nullptr,
		std::uint64_t * step_exec_ns = nullptr);
	void latchProtection() { protection_latched_.store(true); }
	void clearProtection() { protection_latched_.store(false); }
	// 取最新参考帧; 无新帧返回 false 且不触碰 dst
	[[nodiscard]] bool rtTakeOutput(unistackbot_algorithm::CycleOutput & dst, std::uint64_t * stop_generation = nullptr);

	// ── I/O 侧 (宿主 ROS 回调线程; 非 RT) ──
	// A concurrent emergency request always takes precedence over a watchdog stop.
	void requestWatchdogStop(std::uint64_t id) {
		std::uint64_t empty = 0;
		host_stop_tx_.compare_exchange_strong(empty, id);
	}
	void setHostStopTransaction(std::uint64_t tx_id);   // 停止快路径，每拍优先消费
	std::uint64_t submitAsync(const unistackbot_algorithm::AlgorithmCommand & cmd,
		std::uint64_t recovery_generation = 0);   // 返回 ticket
	// 受理阻塞等待 (有界; 超时返 false, ticket 作废不重试)
	[[nodiscard]] bool waitAdmission(std::uint64_t ticket, int timeout_ms, AdmissionMailbox & out);

	// ── 观测/账本 (宿主状态发布与查询) ──
	[[nodiscard]] unistackbot_algorithm::AlgorithmState lastState() const
	{
		return last_state_.load(std::memory_order_acquire);
	}
	[[nodiscard]] std::uint64_t lastEpoch() const { return last_epoch_.load(std::memory_order_acquire); }
	[[nodiscard]] bool protectionLatched() const
	{
		return protection_latched_.load(std::memory_order_acquire);
	}
	[[nodiscard]] bool activated() const { return activated_.load(std::memory_order_acquire); }
	[[nodiscard]] bool configured() const { return plugin_raw_ != nullptr; }
	[[nodiscard]] const std::string & pluginName() const { return plugin_name_; }

	void setEventCallback(EventCallback cb) { event_cb_ = std::move(cb); }
	void setPlanNotifyCallback(PlanNotifyCallback cb) { plan_cb_ = std::move(cb); }
	// 终态查询 (账本权威; 不重新执行)
	[[nodiscard]] bool queryReceipt(const unistackbot_algorithm::Uuid & request_id,
		PlanLedgerEntry & out) const;

private:
	void workerMain();
	bool stepCycle(const unistackbot_algorithm::ObservationView &, OutputSlot &, std::uint64_t start_ns);
	bool inline_mode_ = false, stop_accepted_ = false;
	std::uint64_t budget_ns_ = 0, previous_ns_ = 0, stop_generation_ = 0;
	unistackbot_algorithm::AlgorithmCapabilities capabilities_{};
	// Closing and claiming the gate are mutually ordered by a single atomic.
	static constexpr unsigned busy = 1, closed = 2;
	std::atomic<unsigned> inline_gate_{closed};
	unistackbot_algorithm::Admission submitCommand(const unistackbot_algorithm::AlgorithmCommand & command,
		const unistackbot_algorithm::ObservationView & observation);
	void accountPlanResults(unistackbot_algorithm::CycleOutput & out);
	bool configureCommon(const unistackbot_algorithm::AlgorithmConfig & config, std::string & why, RuntimeCapacityConfig capacity = {});

	std::string plugin_name_;
	std::shared_ptr<unistackbot_algorithm::ControlAlgorithm> plugin_raw_;
	double dt_s_ = 0.002;

	// worker 线程与生命周期
	std::thread worker_;
	std::atomic<bool> running_{false};
	std::atomic<bool> activated_{false};
	std::atomic<bool> worker_exited_{false};
	std::uint64_t ticket_counter_ = 0;  // serialized by mailbox_mu_

	// RT ↔ worker 交换 (装配期定容 = 1 槽最新语义; 槽所有权交接组件)
	unistackbot_common::SpscSlotExchange<ObservationSlot> obs_ch_;
	unistackbot_common::SpscSlotExchange<OutputSlot> out_ch_;
	unistackbot_common::SpscSlotQueue<CommandSlot> commands_;
	std::size_t resource_capacity_ = 0, ee_capacity_ = 0;
	struct Receipt {
		std::uint64_t ticket = 0;  // accessed only under the I/O mutex
		std::atomic<bool> ready{true};
		AdmissionMailbox result;
	};
	static_assert(std::atomic<bool>::is_always_lock_free && std::atomic<std::uint64_t>::is_always_lock_free);
	std::unique_ptr<Receipt[]> receipts_;
	std::atomic<std::uint64_t> host_stop_tx_{0};

	// Serialize I/O producers and ticket owners only. The cycle never locks.
	std::mutex mailbox_mu_;

	// 计划账本 (worker 写, 查询读; 非 RT 互斥)
	mutable std::mutex ledger_mu_;
	std::vector<PlanLedgerEntry> ledger_;

	EventCallback event_cb_;
	PlanNotifyCallback plan_cb_;

	std::atomic<unistackbot_algorithm::AlgorithmState> last_state_{
		unistackbot_algorithm::AlgorithmState::kReady};
	std::atomic<std::uint64_t> last_epoch_{0};
	std::atomic<bool> protection_latched_{false};
};

}  // namespace unistackbot_controller

#endif  // UNISTACKBOT_CONTROLLER__RUNTIME__RUNTIME_CONTEXT_HPP_
