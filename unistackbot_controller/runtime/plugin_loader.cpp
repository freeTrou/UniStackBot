#include "runtime/plugin_loader.hpp"
#include "pluginlib/class_loader.hpp"

namespace unistackbot_controller
{
static pluginlib::ClassLoader<unistackbot_algorithm::ControlAlgorithm> &
loader()
{
	// 进程级单例 (Humble 构造即 dlopen 全部插件库; 创建成本一次性)。
	// **故意泄漏**: 静态析构期 dlclose 插件 dso 会让其余静态对象 (spdlog sink 等)
	// 悬挂跨 dso 段错误 (实测 SIGSEGV @ _M_release this=0x301)——loader 永不销毁,
	// 插件 dso 保留至进程退出, 析构在映射内完成。
	static auto * loader_instance =
		new pluginlib::ClassLoader<unistackbot_algorithm::ControlAlgorithm>(
			"unistackbot_algorithm", "unistackbot_algorithm::ControlAlgorithm");
	return *loader_instance;
}

bool configurePlugin(AlgorithmRuntime & runtime, const std::string & plugin_name,
	const unistackbot_algorithm::AlgorithmConfig & config, std::string & why, RuntimeCapacityConfig capacity)
{
	if (runtime.configured())
	{
		why = "runtime 已 configure (重复配置拒)";
		return false;
	}
	try
	{
		return runtime.configureOwned(plugin_name, loader().createSharedInstance(plugin_name), config, why, capacity);
	}
	catch (const std::exception & e)
	{
		why = "插件创建失败 '" + plugin_name + "': " + e.what();
		return false;
	}
}
}
