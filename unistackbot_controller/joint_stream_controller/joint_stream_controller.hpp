#ifndef UNISTACKBOT_CONTROLLER__JOINT_STREAM_CONTROLLER_HPP_
#define UNISTACKBOT_CONTROLLER__JOINT_STREAM_CONTROLLER_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "sp_latest/spsc_exchange_buffer.hpp"   // D1 FIX-4b
#include "unistackbot_interface/msg/joint_command.hpp"

#include "ruckig/otg_stream.hpp"

namespace unistackbot_controller
{
/*
 * JointStreamController (2026-09-18): 关节级 topic 流式控制器 —— 取代 JTC action 层。
 *
 * 对外契约:
 *   ~/command  unistackbot_interface/JointCommand (reliable+KeepLast(1), 点流语义)
 *   插值可配置: interpolation = hold | ruckig
 *     hold   保持上一命令 (上层=500Hz 平滑流时的正解)
 *     ruckig OtgStream 点流整形 (慢上层 10-100Hz 的率失配填充, v/a/j 全受限)
 *   安全层 (与 CM 控制器同款): NaN 门 → 限位 clamp → 步长饱和 (URDF max_velocity/update_rate)
 *
 * 模式: 仿真链 (position 命令接口) 仅 CSP 生效; CSV/CST/MIT → Hold + 单次 WARN
 * (真机 MIT 硬件接口接入时启用)。
 *
 * 与 JTC 的关系: JTC 已从双链移除 (2026-09-18 裁决: action 层不必要, topic 性能优);
 * 轨迹插值/容差语义由 "上层流式 + 本控制器插值档" 承接。
 *
 * 关节集合: <ros2_control> 全部 position 命令关节 (含 gripper; mimic 关节归硬件层)。
 * 实例每线程一份; update 在 CM 的 RT 线程。
 */
class JointStreamController : public controller_interface::ControllerInterface
{
public:
	[[nodiscard]] controller_interface::CallbackReturn on_init() override;
	[[nodiscard]] controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
	[[nodiscard]] controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
	[[nodiscard]] controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
	[[nodiscard]] controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

	[[nodiscard]] controller_interface::InterfaceConfiguration command_interface_configuration()
	const override;
	[[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration()
	const override;

	controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
	enum class Interpolation : uint8_t
	{
		HOLD = 0,
		RUCKIG = 1,
	};

	// 命令消毒: NaN 门 → 限位 clamp; 返回 false = NaN (整拍保持)
	bool sanitize(std::vector<double> & q) const;

	// 观测面: 当拍应用命令 (cmd_) 发布; tryPublish 非阻塞 (拿不到锁跳拍)
	void publishApplied();

	// 值通道快照 (DynamicSpLatest, 装配期定容=关节数): 回调线程做名映射 → 接口序
	// position vector → publish; RT 侧 readFill 零分配。JointCommand rosidl 非 POD,
	// 快照即翻译层 (元素 double trivially copyable)
	rclcpp::Subscription<unistackbot_interface::msg::JointCommand>::SharedPtr cmd_sub_;
	unistackbot_common::SpscExchangeBuffer<double> rt_cmd_;
	uint64_t cmd_seq_{0};
	std::vector<double> cmd_mapped_;       // 回调线程: 名映射后接口序 position (装配期定容)
	std::vector<double> cmd_rt_;           // RT 侧: readFill 接收缓冲 (装配期定容)
	std::vector<double> tgt_scratch_;      // RT 循环 scratch (activate 期定容; 零分配: update
	                                       // 内禁止 vector 构造, 2026-10-21 二轮审查 RT 纪律)
	std::vector<double> out_scratch_;      // OTG 输出 scratch (同上)
	std::atomic<uint64_t> cmd_seq_pub_{0};   // 回调线程产序号 (唯一写者)

	// ---- 关节表 (on_configure 定容) ----
	std::vector<std::string> joint_names_;
	std::vector<double> q_min_, q_max_, vmax_;   // URDF ros2_control 限位 + 速度限
	std::vector<double> step_limits_;            // hold 档: 单拍步长上限 (max_velocity/hz)
	std::vector<double> cmd_;                    // 上一拍输出 (关节序 = 接口序)
	std::vector<double> target_;                 // 已采纳目标 (hold/ruckig 每周期朝它推进)

	// ---- 断流语义 (2026-10-10 统一, 用户裁决) ----
	// 无专门机制: ~/command 停发 = 最后一帧即当前目标, 总线节拍照常下发,
	// 臂收敛到它保持; 长静默后恢复的大跳变与任何大跳变同源, 由通用超限
	// 防线兜底 (ruckig v/a/j 界 + hold 档步长饱和 + 限位 clamp)。总线真死
	// 由驱动器看门狗兜底 (安全终点) —— 控制器不感知"流"的存在。

	// ---- 插值 ----
	Interpolation interpolation_{Interpolation::HOLD};
	unistackbot_common::OtgStreamDyn otg_;
	double max_acceleration_{5.0};
	double max_jerk_{20.0};
	bool otg_ready_{false};
	bool rate_calibrated_{false};     // update_rate 校准 (16 拍中位数; Humble 坑见 cpp)
	static constexpr uint32_t kPeriodSamples = 16u;
	double period_samples_[kPeriodSamples] = {0};
	uint32_t period_n_{0};

	// ---- 观测 ----
	uint64_t dropped_mode_{0};       // 非 CSP 模式拒绝计数
	uint64_t hold_run_{0};           // ruckig 连续 Hold 拍数 (遥测: 冻结检测)
	uint32_t diag_div_{0};           // 采纳/推进遥测分频
	uint64_t hold_total_{0};         // Hold 累计拍数
	uint64_t dropped_len_{0};        // 关节数不匹配拒绝计数

	// ---- 应用命令观测面 (~/applied_command, 2026-09-29; 默认关) ----
	// 录包诊断: 50Hz 上层 ~/command vs 500Hz 插值后下发 vs /joint_states 反馈三层对账。
	// 架构 (ROS I/O 纪律①): RT 侧 RealtimePublisher tryPublish = trylock 非阻塞,
	// 拿不到锁跳本拍 (观测流丢拍可接受), 序列化/DDS 在官方后台线程;
	// 消息预分配复用 (names/configure 期预填), 热路径只写 position 值 —— 零分配。
	bool observe_applied_{false};
	std::shared_ptr<realtime_tools::RealtimePublisher<
		unistackbot_interface::msg::JointCommand>> rt_applied_;
	unistackbot_interface::msg::JointCommand applied_msg_;   // 复用载体 (勿在 RT 内重建)

};

}  // namespace unistackbot_controller
#endif  // UNISTACKBOT_CONTROLLER__JOINT_STREAM_CONTROLLER_HPP_
