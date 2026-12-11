/*
 * ControlAlgorithm 实现的 pluginlib 注册库 (框架侧薄壳; 维护者交付版 2026-11-05)。
 * 适配实现已归仓 arm_controller/adapters/robot_control (ArmControllerAdapter)——
 * 本 TU 只做 pluginlib 注册, 消费 MOS_ARM_PREFIX 安装的 robot_control_adapter 产物;
 * 未组合时空注册库 (不冒充已装载)。
 */
#include "pluginlib/class_list_macros.hpp"

#ifdef UNISTACKBOT_HAS_MOS_ARM
  #include "adapters/robot_control/arm_controller_adapter.hpp"
  PLUGINLIB_EXPORT_CLASS(unistackbot_algorithm::ArmControllerAdapter, unistackbot_algorithm::ControlAlgorithm)
#endif
