/*
 * joint_position_adapter 的 pluginlib 注册 (D3-B; 唯一 ControlAlgorithm 契约体系,
 * 不实现第二种 loader)。实现住 control_plugins/joint_position_adapter.hpp
 * (框架仓参考实现, 零 MOS 依赖); 注册库独立于 mos_arm_plugins 的 MOS_ARM_PREFIX
 * 组合门 (纯仓内编译恒可用)。
 */
#include "joint_position_adapter.hpp"

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(unistackbot_algorithm::JointPositionAdapter,
	unistackbot_algorithm::ControlAlgorithm)
