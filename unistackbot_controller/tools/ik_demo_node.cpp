// RViz interactive pose source. Remap ~/target to a PoseStamped consumer.
// RViz InteractiveMarkers update topic: /ik_target/update.
#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/interactive_marker.hpp"
#include "visualization_msgs/msg/interactive_marker_control.hpp"
#include "visualization_msgs/msg/interactive_marker_feedback.hpp"
#include "visualization_msgs/msg/marker.hpp"

#include "interactive_markers/interactive_marker_server.hpp"

#include "ulog/ulog.hpp"

using visualization_msgs::msg::InteractiveMarker;
using visualization_msgs::msg::InteractiveMarkerControl;
using visualization_msgs::msg::InteractiveMarkerFeedback;

class IkDemo : public rclcpp::Node
{
public:
	IkDemo() : Node("ik_demo_node") {}

	// Called after construction so the marker server can share the ROS node.
	bool start()
	{
		const auto base = declare_parameter<std::string>("base_link", "");
		if (base.empty()) {
			ULOG_ERROR("provide --ros-args -p base_link:=<frame>");
			return false;
		}
		target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/target", 1);

		// 标准 InteractiveMarkerServer: 自带 RESET/KEEP_ALIVE 协议 (RViz 显示项
		// 吃的是 InteractiveMarkerUpdate, 裸 publisher 类型不匹配连不上)
		server_ = std::make_shared<interactive_markers::InteractiveMarkerServer>("ik_target", shared_from_this());
		// feedback 走裸订阅 (server 的 setCallback 分发链实测未触发, 2026-09-17;
		// 裸订阅早期验证可行。同一话题两个订阅者互不干扰)
		feedback_sub_ = create_subscription<InteractiveMarkerFeedback>("/ik_target/feedback", 10, [this, base](const InteractiveMarkerFeedback::SharedPtr fb)
			{
				if (fb->event_type != InteractiveMarkerFeedback::POSE_UPDATE) {return;}
				// 拖动目标节流记录 (500ms 一条; 全记录会 20Hz 刷屏)
				const auto now = this->now();
				if ((now - last_fb_log_).seconds() > 0.5)
				{
					ULOG_INFO("拖动目标: (%.3f, %.3f, %.3f)", fb->pose.position.x, fb->pose.position.y, fb->pose.position.z);
					last_fb_log_ = now;
				}
				geometry_msgs::msg::PoseStamped t;
				t.header.frame_id = base;
				t.header.stamp = now;
				t.pose = fb->pose;
				target_pub_->publish(t);
				++n_sent_;
			});
		// 发布标记 (RViz: Add -> InteractiveMarkers -> /ik_target/update);
		// 初始位姿 = 标记原点
		InteractiveMarker im;
		im.header.frame_id = base;
		im.name = "ik_target";
		im.description = "拖动设置目标位姿";
		im.scale = 0.35;
		im.pose.orientation.w = 1.0;
		// 可视化本体: 空心 controls 在 RViz 里几乎不可见 (2026-09-17 实测),
		// 必须给 control 挂几何 marker; 整体 MOVE_ROTATE_3D + 球体 = 拖球即走
		{
			visualization_msgs::msg::Marker sphere;
			sphere.type = visualization_msgs::msg::Marker::SPHERE;
			sphere.scale.x = 0.08;
			sphere.scale.y = 0.08;
			sphere.scale.z = 0.08;
			sphere.color.r = 0.2f;
			sphere.color.g = 0.9f;
			sphere.color.b = 0.3f;
			sphere.color.a = 0.9f;
			InteractiveMarkerControl main;
			main.interaction_mode = InteractiveMarkerControl::MOVE_ROTATE_3D;
			main.always_visible = true;
			main.markers.push_back(sphere);
			main.name = "move_rotate";
			im.controls.push_back(main);

			for (int axis = 0; axis < 3; ++axis)
			{
				InteractiveMarkerControl c;
				c.orientation.w = 1.0;
				c.orientation.x = (axis == 0) ? 1.0 : 0.0;
				c.orientation.y = (axis == 1) ? 1.0 : 0.0;
				c.orientation.z = (axis == 2) ? 1.0 : 0.0;
				c.interaction_mode = InteractiveMarkerControl::ROTATE_AXIS;
				c.name = "rot_" + std::to_string(axis);
				im.controls.push_back(c);
				InteractiveMarkerControl m = c;
				m.name = "move_" + std::to_string(axis);
				m.interaction_mode = InteractiveMarkerControl::MOVE_AXIS;
				im.controls.push_back(m);
			}
		}
		server_->insert(im);
		server_->applyChanges();

		// 每秒摘要
		stat_timer_ = create_wall_timer(std::chrono::seconds(1), [this]()
			{
				if (n_sent_ == 0) {return;}
				ULOG_INFO("[统计] 目标流 %u 条/s", n_sent_);
				n_sent_ = 0;
			});
		ULOG_INFO("IK 演示就绪: RViz 里拖动 6D 标记发布目标位姿");
		return true;
	}

private:
	std::shared_ptr<interactive_markers::InteractiveMarkerServer> server_;
	rclcpp::Subscription<InteractiveMarkerFeedback>::SharedPtr feedback_sub_;
	rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub_;
	rclcpp::TimerBase::SharedPtr stat_timer_;
	uint32_t n_sent_{0};
	rclcpp::Time last_fb_log_{0, 0, RCL_ROS_TIME};
};

int main(int argc, char ** argv)
{
	// ulog: 终端 sink 恒开 (launch 捕获 stdout)
	unistackbot_common::ulog_config cfg{};
	cfg.console = true;
	unistackbot_common::ulog_init(cfg);
	rclcpp::init(argc, argv);
	auto node = std::make_shared<IkDemo>();
	const bool ready = node->start();
	if (ready) {rclcpp::spin(node);}
	rclcpp::shutdown();
	unistackbot_common::ulog_shutdown();
	return ready ? 0 : 1;
}
