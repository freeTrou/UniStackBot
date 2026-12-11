#include "pluginlib/class_list_macros.hpp"

#ifdef UNISTACKBOT_HAS_MOS_WBC
  #include "whole_body/upper_body_hqp_mos.hpp"   // 仓库组合: mos WBC 经适配层重宿主
  PLUGINLIB_EXPORT_CLASS(UpperBodyHqpMos, unistackbot_algorithm::WholeBodySolver)
#endif
