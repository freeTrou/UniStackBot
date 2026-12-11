#include "ee_state_broadcaster/ee_state_broadcaster.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "rclcpp/logging.hpp"
#include "ulog/ulog.hpp"

namespace unistackbot_controller
{

static constexpr char kPluginName[] = "ee_state_broadcaster";

controller_interface::CallbackReturn EeStateBroadcaster::on_init()
{
	auto_declare<std::string>("base_link", "");
	auto_declare<std::string>("tip_link", "");
	// publish_hz 不走 auto_declare<double>: yaml 写整数时 override 已按 int64 auto-declare,
	// get_value<double> 抛异常且 Humble CM 不 catch → 进程终止 (2026-10-20 审查 A1)
	if (!get_node()->has_parameter("publish_hz"))
	{
		get_node()->declare_parameter<double>("publish_hz", publish_hz_);
	}
	// Humble: controller_manager 把自身 robot_description 以参数覆盖注入控制器节点
	auto_declare<std::string>("robot_description", "");
	auto_declare<bool>("publish_feedback_health", false);   // D2 (EEB 批): 默认关
	return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn EeStateBroadcaster::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
	unistackbot_common::ulog_init_console();   // 幂等 + 引用计数, 首配生效 (收拢自 6 份逐字拷贝)

	base_link_ = get_node()->get_parameter("base_link").as_string();
	tip_link_ = get_node()->get_parameter("tip_link").as_string();
	const auto prm = get_node()->get_parameter("publish_hz");
	if (prm.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
	{
		publish_hz_ = static_cast<double>(prm.as_int());   // yaml 整数容错 (A1)
	}
	else if (prm.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
	{
		publish_hz_ = prm.as_double();
	}
	else
	{
		ULOG_ERROR("%s: publish_hz 类型非法 (需数值)", kPluginName);
		return controller_interface::CallbackReturn::ERROR;
	}
	if (base_link_.empty() || tip_link_.empty())
	{
		ULOG_ERROR("%s: base_link/tip_link 未配置 (yaml 需给)", kPluginName);
		return controller_interface::CallbackReturn::ERROR;
	}
	if (publish_hz_ <= 0.0)
	{
		ULOG_ERROR("%s: publish_hz 非法 (%.1f)", kPluginName, publish_hz_);
		return controller_interface::CallbackReturn::ERROR;
	}

	std::string urdf;
	if (!get_node()->get_parameter("robot_description", urdf) || urdf.empty())
	{
		ULOG_ERROR("%s: robot_description 未注入", kPluginName);
		return controller_interface::CallbackReturn::ERROR;
	}
	auto fk = std::make_unique<UrdfFk>();
	std::string msg;
	if (!fk->init(urdf, base_link_, tip_link_, msg))
	{
		ULOG_ERROR("%s: FK init 失败: %s", kPluginName, msg.c_str());
		return controller_interface::CallbackReturn::ERROR;
	}
	fk_ = std::move(fk);
	health_enabled_ = get_node()->get_parameter("publish_feedback_health").as_bool();   // D2 (EEB 批)

	pub_ = std::make_shared<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>>(get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
			"/ee_state", rclcpp::QoS(10)));   // 顶层标准位 (2026-10-12 接口定名, 与 /joint_states
	// 对仗; JSB 先例: 框架认定的标准位优先于节点命名空间。多实例 (双臂各一 EEB) 时
	// 需加 use_local_topics 类参数 —— 单实例期从简。状态流: 默认 reliable 即可 (50Hz 小包)
	ULOG_INFO("%s: 配置完成 (%s -> %s @%.0fHz)", kPluginName, base_link_.c_str(), tip_link_.c_str(), publish_hz_);
	return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration EeStateBroadcaster::command_interface_configuration()
const
{
	// 只读控制器: 不认领任何命令接口 (与 JS/CM 自由共存)
	controller_interface::InterfaceConfiguration conf;
	conf.type = controller_interface::interface_configuration_type::NONE;
	return conf;
}

controller_interface::InterfaceConfiguration EeStateBroadcaster::state_interface_configuration()
const
{
	// 认领 FK 链关节的 position 状态接口 (与 JSB 同款共享语义)
	controller_interface::InterfaceConfiguration conf;
	conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
	if (fk_)
	{
		for (const auto & name : fk_->jointNames())
		{
			// D2 (EEB 批): 健康门控开启时追加认领 feedback_valid/feedback_stamp
			// (按 FK 链关节名; 不混入 FK 位置数组——update 按 interface_name 分流)
			if (health_enabled_)
			{
				conf.names.push_back(name + "/feedback_valid");
				conf.names.push_back(name + "/feedback_stamp");
			}
			conf.names.push_back(name + "/position");
		}
	}
	return conf;
}

controller_interface::CallbackReturn EeStateBroadcaster::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
	const std::size_t n = fk_ ? fk_->jointCount() : 0u;
	const std::size_t expect = health_enabled_ ? n * 3 : n;   // pos + (valid+stamp)
	if (state_interfaces_.size() != expect)
	{
		ULOG_ERROR("%s: 接口数不匹配 (state=%zu 期望=%zu, 链=%zu)", kPluginName,
			state_interfaces_.size(), expect, n);
		return controller_interface::CallbackReturn::ERROR;
	}
	// 按名映射: 接口声明序 != FK 链序 (真雷, 与 CM 同款处理)
	const auto & chain_names = fk_->jointNames();
	chain_from_iface_.assign(state_interfaces_.size(), static_cast<std::size_t>(-1));
	pos_idx_.assign(n, static_cast<std::size_t>(-1));
	if (health_enabled_)
	{
		valid_idx_.assign(n, static_cast<std::size_t>(-1));
		stamp_idx_.assign(n, static_cast<std::size_t>(-1));
		last_stamp_.assign(n, -1.0);   // 源时间缓存 (激活期重置)
	}
	for (std::size_t i = 0; i < state_interfaces_.size(); ++i)
	{
		const std::string jn = state_interfaces_[i].get_prefix_name();
		const auto it = std::find(chain_names.begin(), chain_names.end(), jn);
		if (it == chain_names.end())
		{
			ULOG_ERROR("%s: 接口 %s 不在 FK 链上", kPluginName, jn.c_str());
			return controller_interface::CallbackReturn::ERROR;
		}
		const std::size_t chain_pos = static_cast<std::size_t>(it - chain_names.begin());
		const std::string in = state_interfaces_[i].get_interface_name();
		if (in == "position") { chain_from_iface_[i] = chain_pos; pos_idx_[chain_pos] = i; }
		else if (health_enabled_ && in == "feedback_valid") { valid_idx_[chain_pos] = i; }
		else if (health_enabled_ && in == "feedback_stamp") { stamp_idx_[chain_pos] = i; }
	}
	// Q 缺项检查: 健康开启时每链关节必须三通道齐备 (缺 = 拒激活, 不伪造有效)
	if (health_enabled_)
	{
		for (std::size_t c = 0; c < n; ++c)
		{
			if (pos_idx_[c] == static_cast<std::size_t>(-1) ||
				valid_idx_[c] == static_cast<std::size_t>(-1) ||
				stamp_idx_[c] == static_cast<std::size_t>(-1))
			{
				ULOG_ERROR("%s: 链关节 %s 缺 position/valid/stamp 通道之一——拒激活",
					kPluginName, chain_names[c].c_str());
				return controller_interface::CallbackReturn::ERROR;
			}
		}
	}
	last_pub_ = rclcpp::Time(0, 0, get_node()->get_clock()->get_clock_type());
	ULOG_INFO("%s: 激活 (%zu 关节 FK)", kPluginName, n);
	return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type EeStateBroadcaster::update(const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
	// 50Hz 时间节流 (RT trylock 非阻塞; 拿不到锁跳过本拍 —— 下一拍再来)
	if (time < last_pub_)
	{
		// 仿真时间回卷 (mujoco reset 含时间回卷, controller 保持 active): 重锚防节流门
		// 永久关闭 (2026-10-20 审查实锤: /ee_state 五机型全配 50Hz, reset 后静默整段
		// 回卷前时长; base_velocity 的帧分频档免疫故只修两 broadcaster)
		last_pub_ = time;
	}
	if (!pub_ || (time - last_pub_).seconds() < 1.0 / publish_hz_)
	{
		return controller_interface::return_type::OK;
	}
	last_pub_ = time;

	// D2-R6: 采集 + 源时间缓存判定 (非 RT 单写者; 健康开启时三通道按名映射)
	bool all_valid = true;
	bool any_new = false;
	std::vector<double> q(fk_->jointCount(), 0.0);
	std::vector<double> stamps(fk_->jointCount(), -1.0);
	std::vector<bool> finite_ok(fk_->jointCount(), true);
	for (std::size_t i = 0; i < state_interfaces_.size(); ++i)
	{
		const double v = state_interfaces_[i].get_value();
		const std::string in = state_interfaces_[i].get_interface_name();
		if (health_enabled_ && in == "feedback_valid")
		{
			if (v < 0.5) { all_valid = false; }
		}
		else if (health_enabled_ && in == "feedback_stamp")
		{
			// 跳过: stamp 经下方 pos 通道循环按 pos_idx_/stamp_idx_ 配对采集
		}
		else
		{
			const std::size_t c = chain_from_iface_[i];
			if (c == static_cast<std::size_t>(-1) || !std::isfinite(v))
			{
				finite_ok[c == static_cast<std::size_t>(-1) ? 0 : c] = false;
				continue;
			}
			q[c] = v;
		}
	}
	if (health_enabled_ && all_valid)
	{
		for (std::size_t c = 0; c < fk_->jointCount(); ++c)
		{
			const double t = state_interfaces_[stamp_idx_[c]].get_value();
			stamps[c] = t;
			if (t != last_stamp_[c]) { any_new = true; }   // 任一源时间推进 = 有新样本
		}
		if (!any_new)
		{
			return controller_interface::return_type::OK;   // 源时间全部未变: 不发新 FK (不重打戳)
		}
		for (std::size_t c = 0; c < fk_->jointCount(); ++c)
		{
			if (!finite_ok[c] || !std::isfinite(q[c])) { all_valid = false; }
		}
	}
	if (health_enabled_ && !all_valid)
	{
		return controller_interface::return_type::OK;   // 失效/非有限: 不生成新 FK 观测
	}
	if (health_enabled_ && !all_valid)
	{
		return controller_interface::return_type::OK;   // 失效: 不生成新 FK 观测 (/ee_state 静默)
	}
	unistackbot_algorithm::CartesianPose pose;
	if (!fk_->fk(q, pose, fk_scratch_))
	{
		return controller_interface::return_type::OK;   // FK 异常: 跳过本拍 (下拍重试)
	}

	if (pub_->trylock())
	{
		auto & m = pub_->msg_;
		m.header.stamp = time;
		m.header.frame_id = base_link_;
		m.pose.position.x = pose.x;
		m.pose.position.y = pose.y;
		m.pose.position.z = pose.z;
		m.pose.orientation.w = pose.qw;
		m.pose.orientation.x = pose.qx;
		m.pose.orientation.y = pose.qy;
		m.pose.orientation.z = pose.qz;
		pub_->unlockAndPublish();
		// 成功发布后才提交源时间缓存 (下一次 update 以此判定有无新样本;
		// trylock 失败不提交——缓存须与实际发布对齐, D2-R4 验收指正)
		if (health_enabled_)
		{
			last_stamp_ = stamps;
		}
	}
	return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn EeStateBroadcaster::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
	ULOG_INFO("%s: 停用", kPluginName);
	return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn EeStateBroadcaster::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/)
{
	pub_.reset();
	fk_.reset();
	return controller_interface::CallbackReturn::SUCCESS;
}

}  // namespace unistackbot_controller

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(unistackbot_controller::EeStateBroadcaster, controller_interface::ControllerInterface)
