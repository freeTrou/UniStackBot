/*
 * supervisor_node —— 编排层诊断可执行入口 (逻辑类化至 supervisor_node.hpp, 2026-11-02;
 * 完整档案: 三错误域/worst-of 聚合/操作态挂起——见本文件 git 历史或 hpp 引注)
 */
#include "unistackbot_bringup/supervisor_node.hpp"

int main(int argc, char ** argv)
{
	rclcpp::init(argc, argv);
	auto runner = std::make_shared<unistackbot_bringup::SupervisorRunner>();
	rclcpp::spin(runner->node());
	rclcpp::shutdown();
	return 0;
}
