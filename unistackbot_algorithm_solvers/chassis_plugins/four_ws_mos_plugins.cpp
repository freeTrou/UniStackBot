// 底盘解算器插件注册库 (ChassisSolver 契约; ik_plugins/whole_body_plugins 同款缝)
// four_ws_mos 需 MOS_DEPS 组合环境 (UNISTACKBOT_HAS_MOS_CHASSIS), 无环境时本库
// 只有哨兵位——注册表里该名缺位, 控制器装载报"未注册"并列出已注册项。
#include "pluginlib/class_list_macros.hpp"

#ifdef UNISTACKBOT_HAS_MOS_CHASSIS
  #include "chassis/four_ws_mos.hpp"
  PLUGINLIB_EXPORT_CLASS(unistackbot_algorithm::FourWsMos, unistackbot_algorithm::ChassisSolver)
#endif
