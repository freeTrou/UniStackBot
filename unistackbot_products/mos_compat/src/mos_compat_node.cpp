#include "mos_compat/mos_compat_node.hpp"

int main(int argc, char ** argv)
{
	rclcpp::init(argc, argv);
	// 多线程执行器: /sdk 服务回调内同步等待 CM 客户端响应 (svc_group 与默认组各占一线程)
	// 注意: 执行器持 weak_ptr, 节点 shared_ptr 须在本作用域保活 (临时量传参即析构=空转)
	rclcpp::executors::MultiThreadedExecutor exec;
	auto node = std::make_shared<mos_compat::MosCompatNode>();
	exec.add_node(node);
	exec.spin();
	rclcpp::shutdown();
	return 0;
}
