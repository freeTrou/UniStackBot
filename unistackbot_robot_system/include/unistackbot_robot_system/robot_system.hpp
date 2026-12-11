#ifndef UNISTACKBOT_ROBOT_SYSTEM__ROBOT_SYSTEM_HPP_
#define UNISTACKBOT_ROBOT_SYSTEM__ROBOT_SYSTEM_HPP_
/*
 * RobotSystem —— 通用总线 SystemInterface 适配器 (2026-11-02 组合根, 独立包 robot_system):
 * "全工程唯一碰 ROS 的总线路径" (master_base.hpp 契约) 的**单数**实现——一条代码服务
 * 所有 MasterBase 总线, 总线差异全部住配置与总线包。
 *
 * 组合根模式: bringup 知道所有部件——本类的 registerKnownBuses() 链接各总线包的
 * 工厂注册 (加总线 = 加一行); 总线包保持零 ROS 纯骨架, 不反向依赖 bringup。
 *
 * URDF <param> (机型侧声明, 适配器零机型知识):
 *   bus          (必填) 总线名 = createMaster 工厂 key (udp | serial | canfd | ...)
 *   endpoint     (必填) 总线端点, 格式由总线解释 (串口=路径 / CAN=接口名 / UDP=ip:port[:bind])
 *   rate_hz      总线拍频 (默认 500)
 *   protocol     段级协议名 (默认空 → 主站自行校验; 节点级可覆写)
 *   statemachine 段级状态机名 (同上)
 *   board_ctrl_words 每总线模式字 (聚合板总线; "0x04,0x04,0x04,0x00" 逗号十六进制;
 *                  0x00=未配置→该总线永不开放运动——bus4 待现场即此态)
 *   board_feedback_timeout_s 反馈新鲜度上限秒 (默认 0.5)
 *
 * 逐关节 <param> (槽位表 = 装配层; 缺失 → kUnused 空槽只读):
 *   slot_kind        arm_head | wheel_drive | steer | lift
 *   slot_bus / slot_motor  物理槽地址 (kind 须与通道匹配, 重复槽 start 拒)
 *   slot_direction   ±1 (TX/RX 共用; HAL yaml 词表)
 *   slot_rx_extra_sign ±1 (bus4 轮槽 0/3 RX 反号; 缺省 1)
 *   slot_pcl_kp / slot_pcl_kd  PCL 增益 (vendor 单位; 主站注入帧面, 单一来源)
 *   motion           true|false 运动权限 (profile 层; 缺省 false = 安全缺省。
 *                    非权限轴: arm 类 = 实测位锚定保持 (禁用≠断电), 其余 = kStop 零占位)
 *
 * board_layout_file (D3-B 装配接缝, 可选): 物理整板槽位库存 yaml (全部已安装电机,
 *   不伪装 kUnused)。设置时节点表 = 库存全集 (帧布局/禁用门控不变), URDF joint =
 *   逻辑导出子集——逐名必须 ∈ 库存, URDF 声明了 slot param 时与库存逐字段对账,
 *   不一致拒启 (双源漂移防线)。缺省 = 旧行为 (URDF joint 即物理库存)。
 *
 * 节点表 = URDF joint 声明序 (槽位 = 序号; state-only 关节 = 只读节点);
 * board_layout_file 模式下节点表 = 库存序, 导出面仍按 URDF 声明序 (logical_phys_ 映射)。
 * write() 门控 (§4 硬件资源适配): 只向 motion=true 关节转发命令值; 禁用轴不把
 * 未知零值当目标 (首帧反馈前 kStop, 之后实测位锚定)。
 */
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "unistackbot_bus/master_base.hpp"

namespace unistackbot_robot_system
{

class RobotSystem : public hardware_interface::SystemInterface
{
public:
	RCLCPP_SHARED_PTR_DEFINITIONS(RobotSystem)

	[[nodiscard]] hardware_interface::CallbackReturn on_init(
		const hardware_interface::HardwareInfo & info) override;
	[[nodiscard]] hardware_interface::CallbackReturn on_configure(
		const rclcpp_lifecycle::State & previous_state) override;
	[[nodiscard]] hardware_interface::CallbackReturn on_activate(
		const rclcpp_lifecycle::State & previous_state) override;
	[[nodiscard]] hardware_interface::CallbackReturn on_deactivate(
		const rclcpp_lifecycle::State & previous_state) override;

	[[nodiscard]] std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
	[[nodiscard]] std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

	[[nodiscard]] hardware_interface::return_type read(
		const rclcpp::Time & time, const rclcpp::Duration & period) override;
	[[nodiscard]] hardware_interface::return_type write(
		const rclcpp::Time & time, const rclcpp::Duration & period) override;

	// 组合根: 链接全部已知总线的工厂注册 (加总线 = 加一行; 本地节点 cpp 内实现)
	static void registerKnownBuses();

private:
	std::unique_ptr<unistackbot_bus::MasterBase> master_;
	std::vector<unistackbot_bus::NodeSnapshot> snap_;
	double wait_ready_s_{0.0};   // >0: on_activate 等总线 state() 离开 kUnknown + 发使能意图; 0=不等
	std::vector<unistackbot_protocol::NodeCommand> cmd_tx_;
	std::vector<double> cmd_pos_;
	std::vector<double> state_pos_;
	std::vector<double> state_vel_;
	std::vector<double> state_eff_;
	std::vector<double> valid_;
	std::vector<double> stamp_;   // 源时间 (单调秒, double 载体)   // D2: 反馈有效伴生量 (1/0; 失鲜撤销旧值冒充)
	std::vector<std::string> joint_names_;
	// D3-B: 逻辑导出面 (URDF 声明序; board_layout_file 模式 = 物理库存的子集)。
	// 缺省模式 = 恒等映射 (URDF joint 即物理节点), 行为与旧版逐字节一致。
	std::vector<std::string> logical_names_;
	std::vector<std::size_t> logical_phys_;
	std::vector<bool> motion_;     // 运动权限 (URDF param; 缺省 false 安全缺省)
	std::vector<bool> anchor_ok_;  // 已见首帧反馈 (实测位锚定可用; 禁"未知零值当目标")
	std::vector<bool> seeded_;     // A批 R1: 首份有效快照已播种命令锚点 (=实测位)
	std::vector<bool> arm_kind_;   // 槽类 = arm_head (禁用轴锚定保持策略适用)
	std::vector<double> cruise_;   // max_velocity (URDF; PCL tar_vel 候选, 语义待实机确认)
};

}  // namespace unistackbot_robot_system
#endif  // UNISTACKBOT_ROBOT_SYSTEM__ROBOT_SYSTEM_HPP_
