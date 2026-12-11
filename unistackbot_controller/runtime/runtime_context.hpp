#ifndef UNISTACKBOT_CONTROLLER__RUNTIME__RUNTIME_CONTEXT_HPP_
#define UNISTACKBOT_CONTROLLER__RUNTIME__RUNTIME_CONTEXT_HPP_

/*
 * AlgorithmRuntime —— ControlAlgorithm 插件的进程级运行时 (D3-PAR-A, R1)。
 * 单一非 RT 执行线程串行调用五方法 (契约 D0-R2); RT 只交接快照:
 *   RT → worker: ObservationView (SpscExchangeBuffer, 槽所有权交接)
 *   worker → RT: CycleOutput  (SpscExchangeBuffer)
 *   I/O  → worker: 命令队列 (SpscRing) + 停止快路径 (原子旗, 不排在慢 submit 之后)
 *
 * 生命周期: configure/activate/deactivate 全在非 RT 上下文 (宿主回调);
 * deactivate 有界等待, 超时**保留对象所有权** (不析构不冒充线程已停)。
 * 计划终态先入账本再通知 (notify 回调); 内部失效停事件经 event 回调交付宿主
 * (宿主转保护状态), 本层不伪造停止事务确认。
 *
 * 进程级 ClassLoader 单例: 全进程一份 (Humble 构造即 dlopen 全部插件库,
 * 基线读取须在 create 之前——D1 T5 坑档)。
 */
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "pluginlib/class_loader.hpp"
#include "sp_latest/spsc_exchange_buffer.hpp"
#include "sp_ring/sp_ring.hpp"
#include "unistackbot_algorithm/control/algorithm.hpp"
#include "unistackbot_algorithm/control/contract_version.hpp"

// pluginlib::UniquePtr 的可拷贝持有盒 (std::function 闭包要求拷贝构造)
namespace unistackbot_plugin
{
struct UniquePtrBox
{
	explicit UniquePtrBox(pluginlib::UniquePtr<unistackbot_algorithm::ControlAlgorithm> && p)
		: ptr(std::move(p))
	{
	}
	pluginlib::UniquePtr<unistackbot_algorithm::ControlAlgorithm> ptr;
};
}  // namespace unistackbot_plugin

namespace unistackbot_controller
{

// 命令队列条目 (ticket = 受理回执信箱键)
struct RuntimeCommand
{
	unistackbot_algorithm::AlgorithmCommand cmd;
	std::uint64_t ticket = 0;
};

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
	// 进程级加载器创建 + 插件 create + configure; 失败清理并返 false (why 带原因)
	[[nodiscard]] bool configure(const std::string & plugin_name,
		const unistackbot_algorithm::AlgorithmConfig & config, std::string & why);
	// 直连构造 (绕过 pluginlib; 共享注册库被他终端构建阻塞时的测试/A专用路径,
	// 所有权仍归 runtime)
	[[nodiscard]] bool configureDirect(unistackbot_algorithm::ControlAlgorithm * owned,
		const unistackbot_algorithm::AlgorithmConfig & config, std::string & why);
	// 启动 worker 线程并 activate (锚定观测); 线程名/优先级由宿主 OS 层自理
	[[nodiscard]] bool activate(const unistackbot_algorithm::ObservationView & anchor,
		std::string & why);
	// 有界停用: 停旗 → 等 worker 收敛 → deactivate; 超时**保留所有权**返 false
	[[nodiscard]] bool deactivate(const unistackbot_algorithm::DeactivateRequest & request,
		std::string & why);

	// ── RT 侧 (update; 无锁) ──
	void rtPushObservation(const unistackbot_algorithm::ObservationView & view);
	// 取最新参考帧; 无新帧返回 false 且不触碰 dst
	[[nodiscard]] bool rtTakeOutput(unistackbot_algorithm::CycleOutput & dst);

	// ── I/O 侧 (宿主 ROS 回调线程; 非 RT) ──
	void setHostStopTransaction(std::uint64_t tx_id);   // 停止快路径: worker 循环顶优先消费
	std::uint64_t submitAsync(const unistackbot_algorithm::AlgorithmCommand & cmd);   // 返回 ticket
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
	void drainCommandsLocked();
	void accountPlanResults(unistackbot_algorithm::CycleOutput & out);
	bool configureCommon(const unistackbot_algorithm::AlgorithmConfig & config, std::string & why);

	static pluginlib::ClassLoader<unistackbot_algorithm::ControlAlgorithm> &
	loader();   // 进程级单例 (故意泄漏: 静态析构期 dlclose 会让其余静态对象悬挂跨 dso)

	std::string plugin_name_;
	// 持有形态: 裸指针 + 销毁闭包 (pluginlib 路径闭包持有 UniquePtr 本体;
	// 直连路径闭包 delete——两路径统一 plugin_-> 调用面)
	unistackbot_algorithm::ControlAlgorithm * plugin_raw_ = nullptr;
	std::function<void()> plugin_destroy_;
	bool via_loader_ = false;
	double dt_s_ = 0.002;

	// worker 线程与生命周期
	std::thread worker_;
	std::atomic<bool> running_{false};
	std::atomic<bool> activated_{false};
	std::atomic<bool> worker_exited_{false};
	std::atomic<std::uint64_t> ticket_counter_{0};

	// RT ↔ worker 交换 (装配期定容 = 1 槽最新语义; 槽所有权交接组件)
	unistackbot_common::SpscExchangeBuffer<unistackbot_algorithm::ObservationView> obs_ch_;
	unistackbot_common::SpscExchangeBuffer<unistackbot_algorithm::CycleOutput> out_ch_;

	// I/O → worker 命令队列 + 停止快路径
	unistackbot_common::SpscRing<RuntimeCommand, 16> cmd_q_;   // 编译期容量 (2 的幂)
	std::atomic<std::uint64_t> host_stop_tx_{0};

	// 受理信箱 (服务线程 ↔ worker; 非 RT)
	std::mutex mailbox_mu_;
	std::condition_variable mailbox_cv_;
	std::unordered_map<std::uint64_t, AdmissionMailbox> mailboxes_;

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
