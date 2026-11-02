/*
 * machine_main —— 产品级单进程整机主程序 (2026-11-02, 用户裁决: 集成到一个程序, 代码分仓不动)
 *
 * 组合 (一进程四域): controller_manager(含 RobotSystem 总线+全部控制器插件——ros2_control
 * 天然单进程) + robot_state_publisher + supervisor + /sdk 网关。启动期 spawner 进程由
 * 进程内 boot 序列替代 (同款 CM 服务调用, 本地发)。
 *
 * 线程模型 (与官方 ros2_control_node 对齐):
 *   cm 线程  = 单线程执行器 (CM 的 RT 定时器与 CM 服务串行——官方形态)
 *   aux 线程 = 多线程执行器 (RSP/supervisor/网关/boot)
 *
 * 安全模型: 单进程崩溃域 = 板侧保护兜底 (总线看门狗/限流, mos 同款) + systemd Restart。
 *
 * 用法 (参数全部住机型 yaml, 全局 --params-file 一次喂全):
 *   ros2 run mos_compat machine_main --ros-args --params-file <mos_p20_controllers.yaml>
 * yaml 增段 machine_main: xacro (绝对或 unistackbot_description 相对) / xacro_args
 * (backend 切换: ["backend:=udp_board", "board_ip:=..."]) / active_controllers / inactive_controllers。
 */
#include <chrono>
#include <cstdio>
#include <unistd.h>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include "realtime_tools/realtime_helpers.hpp"
#include <controller_manager/controller_manager.hpp>
#include <robot_state_publisher/robot_state_publisher.hpp>
#include <rclcpp/rclcpp.hpp>

#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "controller_manager_msgs/srv/configure_controller.hpp"
#include "controller_manager_msgs/srv/load_controller.hpp"

#include "mos_compat/mos_compat_node.hpp"
#include "unistackbot_bringup/supervisor_node.hpp"

namespace
{

// xacro 展开 (子进程捕获 stdout)
[[nodiscard]] bool runXacro(const std::string & xacro, const std::vector<std::string> & args,
	std::string & urdf_out)
{
	std::string cmd = "xacro " + xacro;
	for (const auto & a : args)
	{
		cmd += " " + a;
	}
	FILE * f = popen(cmd.c_str(), "r");
	if (f == nullptr)
	{
		return false;
	}
	char buf[4096];
	while (fgets(buf, sizeof(buf), f) != nullptr)
	{
		urdf_out += buf;
	}
	const int rc = pclose(f);
	return rc == 0 && !urdf_out.empty();
}

// 机型 yaml 迷你扫描 (init 前取 machine_main 段; 受控格式 fail-fast——
// rcl 参数面在 init 后才可用, 而 robot_description 须全局注入 = 只能先于 init 解析)
struct MiniBootCfg
{
	std::string xacro;
	std::vector<std::string> xacro_args;
};

[[nodiscard]] bool scanMini(const std::string & yaml_path, MiniBootCfg & out)
{
	FILE * f = fopen(yaml_path.c_str(), "r");
	if (f == nullptr)
	{
		return false;
	}
	char line[1024];
	bool in_mm = false;
	bool in_params = false;
	bool saw_section = false;
	while (fgets(line, sizeof(line), f) != nullptr)
	{
		std::string l(line);
		if (!l.empty() && l.back() == '\n') { l.pop_back(); }
		if (l.rfind("machine_main:", 0) == 0) { in_mm = true; in_params = false; saw_section = true; continue; }
		if (!l.empty() && l[0] != ' ' && l[0] != '#') { in_mm = false; in_params = false; continue; }
		if (!in_mm) { continue; }
		if (l.rfind("  ros__parameters:", 0) == 0) { in_params = true; continue; }
		if (!in_params) { continue; }
		const auto key_start = l.find_first_not_of(' ');
		const auto kv = l.find(": ", key_start);
		if (kv == std::string::npos) { continue; }
		const std::string key = l.substr(key_start, kv - key_start);
		std::string val = l.substr(kv + 2);
		const auto hash = val.find(" #");
		if (hash != std::string::npos) { val = val.substr(0, hash); }
		while (!val.empty() && (val.back() == ' ')) { val.pop_back(); }
		if (key == "xacro" && !val.empty()) { out.xacro = val; }
		if (key == "xacro_args" && val.size() >= 2 && val.front() == '[' && val.back() == ']')
		{
			std::string item;
			const std::string body = val.substr(1, val.size() - 2);
			for (const char c : body)
			{
				if (c == ',') { if (!item.empty()) { out.xacro_args.push_back(item); } item.clear(); }
				else if (c != ' ' && c != '"') { item += c; }
			}
			if (!item.empty()) { out.xacro_args.push_back(item); }
		}
	}
	fclose(f);
	return saw_section;
}

// 相对路径 → unistackbot_description share 下绝对路径
[[nodiscard]] std::string resolveXacro(const std::string & p)
{
	if (!p.empty() && p[0] == '/')
	{
		return p;
	}
	try
	{
		return ament_index_cpp::get_package_share_directory("unistackbot_description") + "/" + p;
	}
	catch (const std::exception &)
	{
		return p;
	}
}

class BootNode : public rclcpp::Node
{
public:
	BootNode() : Node("machine_boot")
	{
		load_ = create_client<controller_manager_msgs::srv::LoadController>(
			"/controller_manager/load_controller");
		configure_ = create_client<controller_manager_msgs::srv::ConfigureController>(
			"/controller_manager/configure_controller");
		switch_ = create_client<controller_manager_msgs::srv::SwitchController>(
			"/controller_manager/switch_controller");
	}

	// 经瞬态 spawner 子进程装载 (launch 同款命令; 稳态单进程, 启动期 helper 即退)——
	// 直接服务法在自组 CM 上 switch 挂起 (Humble 单线程执行器上 service 等待与 update 同线程)
	[[nodiscard]] bool spawnControllers(const std::vector<std::string> & names, bool inactive)
	{
		if (names.empty()) { return true; }
		std::string cmd = "ros2 run controller_manager spawner";
		for (const auto & n : names)
		{
			cmd += " " + n;
		}
		cmd += " --controller-manager /controller_manager --service-call-timeout 30";
		if (inactive)
		{
			cmd += " --inactive";
		}
		const int rc = std::system(cmd.c_str());
		return rc == 0;
	}

	[[nodiscard]] bool waitCmReady(int timeout_s = 30)
	{
		return load_->wait_for_service(std::chrono::seconds(timeout_s));
	}

private:
	template<typename SrvT>
	[[nodiscard]] bool call(rclcpp::Client<SrvT> & cli, typename SrvT::Request::SharedPtr req)
	{
		auto fut = cli.async_send_request(req);
		if (fut.wait_for(std::chrono::seconds(20)) != std::future_status::ready)
		{
			RCLCPP_ERROR(get_logger(), "boot: 20s 无响应");
			return false;
		}
		return fut.get()->ok;
	}

	rclcpp::Client<controller_manager_msgs::srv::LoadController>::SharedPtr load_;
	rclcpp::Client<controller_manager_msgs::srv::ConfigureController>::SharedPtr configure_;
	rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr switch_;
};

}   // namespace

int main(int argc, char ** argv)
{
	// ---- 0. 参数文件定位 (命令行 --params-file; 供预扫描与后续全局注入) ----
	// 全部 --params-file 逐个扫描、后文件覆盖先文件 (rcl 同款顺序语义; 多文件部署如
	// 机型 yaml + 部署覆盖文件: xacro_args 可在后者覆写切 backend)
	std::vector<std::string> yaml_paths;
	for (int i = 1; i + 1 < argc; ++i)
	{
		if (std::string(argv[i]) == "--params-file")
		{
			yaml_paths.push_back(argv[i + 1]);
		}
	}
	MiniBootCfg mini;
	bool have_section = false;
	for (const auto & yp : yaml_paths)
	{
		MiniBootCfg part;
		if (!scanMini(yp, part))
		{
			continue;
		}
		have_section = true;
		if (!part.xacro.empty()) { mini.xacro = part.xacro; }
		if (!part.xacro_args.empty()) { mini.xacro_args = part.xacro_args; }   // 字段级覆盖
	}
	if (!have_section || mini.xacro.empty())
	{
		fprintf(stderr, "machine_main: 预扫描失败 (须 --params-file <机型 yaml>, 含 machine_main 段)\n");
		return 1;
	}
	std::string urdf;
	if (!runXacro(resolveXacro(mini.xacro), mini.xacro_args, urdf))
	{
		fprintf(stderr, "machine_main: xacro 展开失败: %s\n", mini.xacro.c_str());
		return 1;
	}
	// 全局参数注入 robot_description: 临时 yaml /** 通配 (rcl -p 规则解析器拒带空格/
	// XML 值, 实锤; /** 通配 = 进程内全部节点含控制器子节点可见, parameter_overrides
	// 只落 CM 本节点——控制器拿不到)
	const std::string tmp_yaml = "/tmp/machine_main_params_" + std::to_string(getpid()) + ".yaml";
	{
		FILE * f = fopen(tmp_yaml.c_str(), "w");
		if (f == nullptr)
		{
			fprintf(stderr, "machine_main: 临时参数文件写失败\n");
			return 1;
		}
		fprintf(f, "/**:\n  ros__parameters:\n    robot_description: |\n      ");
		for (const char c : urdf)
		{
			fputc(c, f);
			if (c == '\n') { fputs("      ", f); }   // 块字面量每行缩进于键 (首行同)
		}
		fclose(f);
	}
	std::vector<std::string> arg_store;
	for (int i = 0; i < argc; ++i)
	{
		arg_store.emplace_back(argv[i]);
	}
	arg_store.push_back("--ros-args");
	arg_store.push_back("--params-file");
	arg_store.push_back(tmp_yaml);
	std::vector<char *> argv2;
	argv2.reserve(arg_store.size());
	for (auto & a : arg_store)
	{
		argv2.push_back(a.data());
	}
	rclcpp::init(static_cast<int>(argv2.size()), argv2.data());

	// ---- 引导参数 (rcl 面复核——active/inactive 只住 yaml, 预扫描外) ----
	auto boot_params = std::make_shared<rclcpp::Node>("machine_main");
	const auto active_list = boot_params->declare_parameter<std::vector<std::string>>(
		"active_controllers", std::vector<std::string>{});
	const auto inactive_list = boot_params->declare_parameter<std::vector<std::string>>(
		"inactive_controllers", std::vector<std::string>{});
	if (active_list.empty())
	{
		fprintf(stderr, "machine_main: 缺 active_controllers\n");
		rclcpp::shutdown();
		return 1;
	}

	rclcpp::NodeOptions cm_opts;
	cm_opts.allow_undeclared_parameters(true).automatically_declare_parameters_from_overrides(true);

	// ---- 域 1: controller_manager (官方 ros2_control_node 形态复刻:
	// MultiThreadedExecutor 承载服务, 控制环独立线程调 cm->update + clock.sleep_until;
	// 官方二进制 strings 实证 MultiThreadedExecutor) ----
	auto cm_exec = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
	auto cm = std::make_shared<controller_manager::ControllerManager>(cm_exec, "controller_manager", "", cm_opts);
	cm_exec->add_node(cm);
	std::thread cm_thread([&]()
	{
		// RT 调优 (官方 ros2_control_node 同款, 参数住机型 yaml controller_manager 段):
		// thread_priority/cpu_affinity/lock_memory——真机线程纪律, 非 root 时 FIFO 失败仅告警
		const int prio = static_cast<int>(cm->get_parameter_or<int64_t>("thread_priority", 80));
		const int cpu = static_cast<int>(cm->get_parameter_or<int64_t>("cpu_affinity", -1));
		if (cpu >= 0 && !realtime_tools::set_current_thread_affinity(cpu).first)
		{
			fprintf(stderr, "machine_main: CM 线程绑核 %d 失败 (非 root?)\n", cpu);
		}
		if (!realtime_tools::configure_sched_fifo(prio))
		{
			fprintf(stderr, "machine_main: CM 线程 FIFO(%d) 失败 (保险丝语义, 继续跑)\n", prio);
		}
		if (cm->get_parameter_or<bool>("lock_memory", false) && !realtime_tools::lock_memory().first)
		{
			fprintf(stderr, "machine_main: lock_memory 失败 (三档纪律保险丝档)\n");
		}
		const int hz = cm->get_update_rate();
		const rclcpp::Duration period = rclcpp::Duration::from_seconds(1.0 / std::max(hz, 1));
		while (rclcpp::ok())
		{
			const rclcpp::Time now = cm->now();
			cm->read(now, period);     // Humble: read/update/write 三步分立 (只调 update
			cm->update(now, period);   // = 控制器跑硬件不动, 实锤; 官方节点三连调)
			cm->write(now, period);
			std::this_thread::sleep_for(std::chrono::nanoseconds(period.nanoseconds()));
		}
	});

	// ---- 域 2/3/4: RSP + supervisor + /sdk 网关 (并入同一多线程执行器) ----
	rclcpp::NodeOptions rsp_opts;   // robot_description 经全局参数文件已注入
	auto rsp = std::make_shared<robot_state_publisher::RobotStatePublisher>(rsp_opts);
	cm_exec->add_node(rsp);
	auto supervisor = std::make_shared<unistackbot_bringup::SupervisorRunner>();
	cm_exec->add_node(supervisor->node());
	auto gateway = std::make_shared<mos_compat::MosCompatNode>();
	cm_exec->add_node(gateway);
	auto boot = std::make_shared<BootNode>();
	cm_exec->add_node(boot);
	std::thread aux_thread([&]() { cm_exec->spin(); });   // 与 CM 同执行器 (官方形态)

	// ---- boot 序列 (瞬态 spawner; 先 inactive 组后 active 组, launch 时序同款) ----
	int failures = 0;
	if (!boot->waitCmReady())
	{
		fprintf(stderr, "machine_main: controller_manager 30s 未就绪\n");
		rclcpp::shutdown();
		cm_thread.join();
		aux_thread.join();
		return 1;
	}
	if (!boot->spawnControllers(inactive_list, true))
	{
		fprintf(stderr, "machine_main: inactive 组装载失败\n");
		++failures;
	}
	if (!boot->spawnControllers(active_list, false))
	{
		fprintf(stderr, "machine_main: active 组激活失败\n");
		++failures;
	}
	printf("machine_main: 整机就绪 (单进程; active=%zu inactive=%zu 失败=%d)\n",
		active_list.size(), inactive_list.size(), failures);

	// ---- 稳态: 等 SIGINT (rclcpp 信号句柄翻转 ok()) ----
	while (rclcpp::ok())
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
	}
	rclcpp::shutdown();
	cm_thread.join();
	aux_thread.join();
	return 0;
}
