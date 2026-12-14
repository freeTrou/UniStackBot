/*
 * joint_position_adapter 的 pluginlib 注册 (D3-B; 唯一 ControlAlgorithm 契约体系,
 * 不实现第二种 loader)。实现住 control_plugins/joint_position_adapter.hpp
 * 框架参考实现随本包构建。
 */
#include "joint_position_adapter.hpp"

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(unistackbot_algorithm::JointPositionAdapter,
	unistackbot_algorithm::ControlAlgorithm)

#include "external_algorithm_adapter.hpp"
PLUGINLIB_EXPORT_CLASS(unistackbot_algorithm::ExternalAlgorithmAdapter, unistackbot_algorithm::ControlAlgorithm)
