#ifndef UNISTACKBOT_CONTROLLER__ALGORITHM_HOST__ALGORITHM_HOST_CONTROLLER_HPP_
#define UNISTACKBOT_CONTROLLER__ALGORITHM_HOST__ALGORITHM_HOST_CONTROLLER_HPP_

/*
 * AlgorithmHost —— 通用算法运行宿主 (D3-PAR-A, H1; ros2_control 控制器形态)。
 * 命名分层 (用户裁决): 本类 = 通用运行宿主, 不含任何机型/算法知识——
 * 加载哪个 ControlAlgorithm 插件、认领哪些资源, 全部由参数与 URDF 声明;
 * MOS 装配 arms_host/torso_host 两实例 (14 臂轴 / 1 腰轴), 同一宿主类型同一基类。
 *
 * 参数 → 契约映射 (宿主参数映射说明 = docs/architecture/reports/D3-PAR-A_report.md §2):
 *   参数键 = B launch 交付格式 (d3_b_debug.launch.py build_host_params 同源):
 *   algorithm            → pluginlib 名 (arm_controller_adapter | joint_position_adapter | …)
 *   model_path / private_config_path / dt_s → AlgorithmConfig 同名字段
 *   command_resources[]  → AlgorithmConfig.command_resources (认领序)
 *   end_frames[]         → AlgorithmConfig.end_effectors (双臂适配要求恰 2 = vendor 控制帧)
 *   observation_bindings.{resource,kind,unit}[] 平行数组 → observation_bindings
 *                         (kind: position|velocity; unit: rad|metre|metre_per_s|nm…)
 *
 * RT update 通过三槽交接快照或在 inline_rt 下同步步进。
 * runtime 参考帧 → 命令接口 (按 resource_index 对位)。
 * 非 RT: ~/command 点流 (SubmitCommand 语义同一受理处理器), ~/submit_command,
 * ~/command_receipt (账本查询), ~/recover (唯一恢复入口), ~/state 默认 50 Hz。
 * 内部失效停事件 → 宿主保护锁存 (ControlState.protection_latched), 不伪造停止事务确认;
 * recover = 唯一清保护 + kResume 入口 (普通恢复不越过宿主 Recover)。
 */
#include <memory>
#include "flight_recorder/flight_recorder.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_msgs/msg/bool.hpp"
#include "unistackbot_interface/srv/emergency_stop.hpp"
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "realtime_tools/realtime_publisher.hpp"

#include "unistackbot_interface/msg/command.hpp"
#include "unistackbot_interface/msg/control_state.hpp"
#include "unistackbot_interface/srv/command_receipt.hpp"
#include "unistackbot_interface/srv/recover.hpp"
#include "unistackbot_interface/srv/submit_command.hpp"
#include "runtime/runtime_context.hpp"

namespace unistackbot_controller
{

class AlgorithmHost final : public controller_interface::ControllerInterface
{
public:
	[[nodiscard]] controller_interface::CallbackReturn on_init() override;
	[[nodiscard]] controller_interface::CallbackReturn on_configure(
		const rclcpp_lifecycle::State & previous_state) override;
	[[nodiscard]] controller_interface::CallbackReturn on_activate(
		const rclcpp_lifecycle::State & previous_state) override;
	[[nodiscard]] controller_interface::CallbackReturn on_deactivate(
		const rclcpp_lifecycle::State & previous_state) override;
	[[nodiscard]] controller_interface::InterfaceConfiguration command_interface_configuration()
		const override;
	[[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration()
		const override;
	controller_interface::return_type update(const rclcpp::Time & time,
		const rclcpp::Duration & period) override;

private:
	// 参数装配 (on_init)
	std::string algorithm_name_;
	std::string model_path_;
	std::string private_config_path_;
	double dt_s_ = 0.002;
	std::vector<std::string> joints_;              // 命令资源 (参数键 command_resources)
	std::vector<std::string> obs_res_, obs_kind_, obs_unit_;   // 观测绑定平行数组
	std::vector<std::string> ee_frames_;
	RuntimeCapacityConfig capacity_;
	static constexpr std::uint64_t kOverrunStop = UINT64_MAX;
	bool latch_hold_ = true;
	std::uint64_t overrun_limit_ = 3, reported_overruns_ = 0;
	std::atomic<std::uint64_t> overrun_count_{0}, consecutive_overruns_{0};
	std::atomic<std::uint64_t> last_overrun_wall_ns_{0}, last_overrun_cpu_ns_{0};
	std::atomic<bool> overrun_latched_{false};
	std::uint64_t inline_exec_ns_ = 0;
	std::uint64_t stopGeneration() const {
		const auto stop = estop_generation_.load();
		return stop ? stop : (overrun_latched_.load() ? kOverrunStop : 0);
	}
	std::vector<std::string> obs_interfaces_;
	std::string health_mode_;
	bool strict_health_ = true;
	std::vector<std::array<int, 3>> routes_;
	std::vector<std::size_t> loan_indices_;
	CommandSlot io_storage_;
	std::string command_iface_ = "position";

	// 接口引用 (on_configure 后定址; update 直用)
	std::vector<std::string> cmd_iface_names_;
	std::vector<std::reference_wrapper<const hardware_interface::LoanedStateInterface>> state_refs_;
	std::vector<std::string> state_ref_names_;
	std::vector<long> obs_row_state_idx_;   // 绑定行 → 状态接口索引 (on_activate 计算)
	std::vector<long> obs_row_valid_idx_;   // [RC-02] 绑定行 → feedback_valid 接口索引 (-1=无)
	std::vector<long> obs_row_stamp_idx_;   // [RC-02] 绑定行 → feedback_stamp 接口索引 (-1=无)
	std::vector<std::string> obs_names_;   // 观测绑定序 (ControlState.observation_names 同源)

	// 运行时 + I/O
	std::unique_ptr<AlgorithmRuntime> runtime_;
	rclcpp::Subscription<unistackbot_interface::msg::Command>::SharedPtr cmd_sub_;
	rclcpp::Service<unistackbot_interface::srv::SubmitCommand>::SharedPtr submit_srv_;
	rclcpp::Service<unistackbot_interface::srv::CommandReceipt>::SharedPtr receipt_srv_;
	rclcpp::Service<unistackbot_interface::srv::Recover>::SharedPtr recover_srv_;
	using StatePublisher = realtime_tools::RealtimePublisher<unistackbot_interface::msg::ControlState>;
	std::shared_ptr<StatePublisher> state_pub_;
	rclcpp::TimerBase::SharedPtr state_timer_;

	// RT↔宿主缓存
	std::vector<double> last_refs_;      // 命令接口序的参考值
	bool refs_valid_ = false;
	std::atomic<bool> anchored_ = false;
	struct TelemetryField {
		std::atomic<double> value{0.};
		std::atomic<bool> valid{false};
		std::atomic<std::uint64_t> stamp{0};
	};
	std::unique_ptr<TelemetryField[]> telemetry_;
	std::mutex lifecycle_io_;
	bool configureFlight();
	void recordFlight(std::uint64_t start, std::uint64_t generation);
	std::shared_ptr<unistackbot_common::flight::FlightRecorder> flight_;
	std::vector<double> flight_obs_;
	std::vector<std::uint8_t> flight_valid_;
	std::uint64_t previous_start_ = 0;
	std::atomic<std::uint64_t> estop_edges_{0};
	std::uint64_t recorded_estop_edge_ = 0;
	bool previous_protection_ = false;
	rclcpp::CallbackGroup::SharedPtr dump_group_;
	rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr dump_service_;
	std::uint64_t observation_snapshot_counter_ = 0;

	// ── 内部 ──
	controller_interface::CallbackReturn configureRuntime();
	void setupIo();
	using EmergencyStop = unistackbot_interface::srv::EmergencyStop;
	rclcpp::Service<EmergencyStop>::SharedPtr estop_service_;
	rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_subscription_;
	std::string estop_topic_;
	std::vector<std::string> estop_policies_;
	enum class EstopPolicy : std::uint8_t { HoldPosition, ZeroVelocity, ZeroEffort, Delegate };
	std::vector<EstopPolicy> policies_;
	std::vector<long> position_indices_, health_indices_, stamp_indices_;
	std::vector<double> estop_hold_refs_;
	bool delegated_ = false;
	std::atomic<bool> estop_active_{false};
	// Zero means released. The generation also fences in-flight worker output.
	std::atomic<std::uint64_t> estop_generation_{0};
	std::uint64_t next_generation_ = 0, captured_generation_ = 0;
	std::atomic<std::uint8_t> stop_phase_state_{0};
	void captureStop(std::uint64_t generation);
	double state_publish_rate_hz_ = 50;
	std::uint64_t stream_ttl_ns_ = 500000000;
	bool handleEmergencyStop(bool enable, std::string & message);
	void onEmergencyStopTopic(bool active);
	void handleCommand(const unistackbot_interface::msg::Command::SharedPtr msg);
	bool handleSubmit(const unistackbot_interface::msg::Command & cmd,
		unistackbot_interface::srv::SubmitCommand::Response & res);
	bool buildAlgorithmCommand(const unistackbot_interface::msg::Command & msg,
		unistackbot_algorithm::AlgorithmCommand & out);
	[[nodiscard]] bool buildObservationView(unistackbot_algorithm::ObservationView & view);
	void publishState();
};

}  // namespace unistackbot_controller

#endif  // UNISTACKBOT_CONTROLLER__ALGORITHM_HOST__ALGORITHM_HOST_CONTROLLER_HPP_
