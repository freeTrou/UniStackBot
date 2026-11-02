/*
 * mos_compat_node —— 产品线 /sdk 接口网关 (mos_sdk 全面对齐版, 2026-11-02)
 * 本质 = 词汇翻译层 (零控制逻辑, 安全全在控制器); 存在理由 = 框架不学产品词汇。
 * 机型差异住参数 (yaml mos_sdk_interface 段); /sdk 面 = mos_sdk SDK_V2 逐项对齐
 * (13 订阅 + 9 服务; 动作 3 件定义已入 interface, 服务器挂账——topic 路径已覆盖执行)。
 */
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <future>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "unistackbot_interface/msg/motor_inhibit_policy.hpp"
#include "unistackbot_interface/srv/set_control_mode.hpp"
#include "unistackbot_interface/srv/emergency_stop.hpp"
#include "unistackbot_interface/srv/set_tcp_offset.hpp"
#include "unistackbot_interface/srv/lookup_transform.hpp"
#include "unistackbot_interface/srv/transform_pose.hpp"
#include "unistackbot_interface/srv/lookup_current_transform.hpp"
#include "unistackbot_interface/srv/transform_current_pose.hpp"
#include "unistackbot_interface/srv/set_motor_inhibit_policy.hpp"
#include "unistackbot_interface/srv/get_motor_inhibit_policy.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "unistackbot_interface/msg/joint_command.hpp"
#include "unistackbot_interface/msg/robot_status.hpp"

namespace mos_compat
{
using JointCommand = unistackbot_interface::msg::JointCommand;
using SetControlMode = unistackbot_interface::srv::SetControlMode;
using EmergencyStop = unistackbot_interface::srv::EmergencyStop;

class MosCompatNode : public rclcpp::Node
{
public:
	explicit MosCompatNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
		: Node("mos_sdk_interface", options)
		, tf_buffer_(get_clock())
		, tf_listener_(tf_buffer_)
	{
		loadMachineParams();
		js_arms_pub_ = create_publisher<JointCommand>("/" + js_arms_ + "/command", rclcpp::QoS(1).reliable());
		whole_body_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(
			"/" + whole_body_ + "/command", rclcpp::QoS(1).reliable());
		cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", rclcpp::QoS(1).reliable());
		if (!head_joints_.empty())
		{
			js_head_pub_ = create_publisher<JointCommand>("/" + js_head_ + "/command", rclcpp::QoS(1).reliable());
		}
		if (!torso_joints_.empty())
		{
			js_torso_pub_ = create_publisher<JointCommand>("/" + js_torso_ + "/command", rclcpp::QoS(1).reliable());
		}
		if (gripper_joints_.size() == 2)
		{
			js_gripper_pub_ = create_publisher<JointCommand>("/" + js_gripper_ + "/command", rclcpp::QoS(1).reliable());
		}
		// /sdk 服务独立回调组 + MultiThreadedExecutor: 服务回调内可同步等 CM 服务客户端
		svc_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
		list_cli_ = create_client<controller_manager_msgs::srv::ListControllers>(
			"/controller_manager/list_controllers");
		switch_cli_ = create_client<controller_manager_msgs::srv::SwitchController>(
			"/controller_manager/switch_controller");
		status_pub_ = create_publisher<unistackbot_interface::msg::RobotStatus>(
			"/sdk/status", rclcpp::QoS(1).best_effort());
		status_timer_ = create_wall_timer(std::chrono::milliseconds(100),
			[this]() {
				auto st = unistackbot_interface::msg::RobotStatus();
				st.header.stamp = now();
				st.is_emergency_stopped = estopped_;
				st.control_mode = current_mode_;
				st.real_fk_valid = tf_buffer_.canTransform(base_frame_, left_tip_, tf2::TimePointZero);
				// plan_status/collision_status/motor_status: 数据源未接入 (规划器/碰撞/电机遥测),
				// 零值诚实携带——M2b 安全批次/M5 碰撞批次接真源
				status_pub_->publish(st);
			});
		setupArmSubscriptions();
		setupBodySubscriptions();
		setupServices();
		RCLCPP_INFO(get_logger(),
			"sdk 网关就绪 (mos_sdk 对齐面: arm=%zu head=%zu torso=%zu gripper=%zu; %s/%s)",
			arm_joints_.size(), head_joints_.size(), torso_joints_.size(), gripper_joints_.size(),
			left_tip_.c_str(), right_tip_.c_str());
	}

private:
	// ---- 机型参数 (显式声明, 关节表无默认=fail-fast; 子系统缺席=空表) ----
	std::vector<std::string> arm_joints_, head_joints_, torso_joints_, gripper_joints_;
	std::string js_arms_{"js_arms"}, js_head_{"js_head"}, js_torso_{"js_torso"};
	std::string js_gripper_{"js_gripper"}, whole_body_{"whole_body_controller"};
	std::string base_frame_{"body_link"}, left_tip_{"left_wrist_pitch_link"}, right_tip_{"right_wrist_pitch_link"};
	double gripper_travel_m_{0.1};   // /sdk 比例 [0,1] → 行程 (与 URDF limit 一致)
	// TCP 偏移 (SetTcpOffset 存; 目标法兰 = 目标 TCP × offset⁻¹)
	geometry_msgs::msg::Pose tcp_left_{}, tcp_right_{};
	bool have_tcp_{false};

	void loadMachineParams()
	{
		arm_joints_ = declare_parameter<std::vector<std::string>>("arm_joints", {});
		head_joints_ = declare_parameter<std::vector<std::string>>("head_joints", {});
		torso_joints_ = declare_parameter<std::vector<std::string>>("torso_joints", {});
		gripper_joints_ = declare_parameter<std::vector<std::string>>("gripper_joints", {});
		gripper_travel_m_ = declare_parameter<double>("gripper_travel_m", 0.1);
		js_arms_ = declare_parameter<std::string>("js_arms_ctrl", js_arms_);
		js_head_ = declare_parameter<std::string>("js_head_ctrl", js_head_);
		js_torso_ = declare_parameter<std::string>("js_torso_ctrl", js_torso_);
		js_gripper_ = declare_parameter<std::string>("js_gripper_ctrl", js_gripper_);
		whole_body_ = declare_parameter<std::string>("whole_body_ctrl", whole_body_);
		base_frame_ = declare_parameter<std::string>("base_frame", base_frame_);
		left_tip_ = declare_parameter<std::string>("left_tip_frame", left_tip_);
		right_tip_ = declare_parameter<std::string>("right_tip_frame", right_tip_);
		if (arm_joints_.empty())
		{
			RCLCPP_FATAL(get_logger(), "缺 arm_joints 参数 (机型 yaml 段 mos_sdk_interface 未加载?)");
			throw std::runtime_error("arm_joints is required");
		}
		if (!gripper_joints_.empty() && gripper_joints_.size() != 2)
		{
			RCLCPP_FATAL(get_logger(), "gripper_joints 须空(无夹爪)或恰 2 个 [左,右], 实得 %zu",
				gripper_joints_.size());
			throw std::runtime_error("gripper_joints must be empty or 2");
		}
	}

	JointCommand makeCSP(const std::vector<std::string> & names, const std::vector<double> & pos)
	{
		JointCommand cmd;
		cmd.mode = JointCommand::MODE_CSP;
		cmd.joint_names = names;
		cmd.position = pos;
		return cmd;
	}

	void warnOnce(const char * what)
	{
		static std::map<const char *, bool> said;
		if (!said[what])
		{
			said[what] = true;
			RCLCPP_WARN(get_logger(), "sdk: %s (已收到并解析, 效果挂账后续批次)", what);
		}
	}

	// ── 语义工具: rpy (固定轴 XYZ, rad) → 四元数 ──
	static geometry_msgs::msg::Quaternion rpyToQuat(double r, double p, double y)
	{
		tf2::Quaternion q;
		q.setRPY(r, p, y);
		geometry_msgs::msg::Quaternion out;
		out.x = q.x(); out.y = q.y(); out.z = q.z(); out.w = q.w();
		return out;
	}

	// tf2::Transform → Pose (toMsg 出 Transform 类型, Pose 需手转)
	static geometry_msgs::msg::Pose toPose(const tf2::Transform & t)
	{
		geometry_msgs::msg::Pose p;
		p.position.x = t.getOrigin().x(); p.position.y = t.getOrigin().y(); p.position.z = t.getOrigin().z();
		p.orientation.x = t.getRotation().x(); p.orientation.y = t.getRotation().y();
		p.orientation.z = t.getRotation().z(); p.orientation.w = t.getRotation().w();
		return p;
	}

	// 位姿复合: c = a ∘ b (SE(3) 乘)
	static geometry_msgs::msg::Pose compose(const geometry_msgs::msg::Pose & a, const geometry_msgs::msg::Pose & b)
	{
		tf2::Transform ta, tb;
		tf2::fromMsg(a, ta);
		tf2::fromMsg(b, tb);
		return toPose(ta * tb);
	}

	static geometry_msgs::msg::Pose invert(const geometry_msgs::msg::Pose & p)
	{
		tf2::Transform t;
		tf2::fromMsg(p, t);
		return toPose(t.inverse());
	}

	// 查当前末端位姿 (base 系; TF 最新值; 失败返 false)
	[[nodiscard]] bool lookupTip(const std::string & tip, geometry_msgs::msg::Pose & out)
	{
		try
		{
			const auto tf = tf_buffer_.lookupTransform(base_frame_, tip, tf2::TimePointZero,
				std::chrono::milliseconds(50));
			tf2::Transform t;
			tf2::fromMsg(tf.transform, t);
			out = toPose(t);
			return true;
		}
		catch (const std::exception &)
		{
			return false;
		}
	}

	void setupArmSubscriptions()
	{
		const size_t n_arm = arm_joints_.size();
		joint_servo_sub_ = create_subscription<sensor_msgs::msg::JointState>(
			"/sdk/arm/joint_servo_cmd", rclcpp::QoS(1).best_effort(),
			[this, n_arm](const sensor_msgs::msg::JointState::ConstSharedPtr msg) {
				if (msg->position.size() != n_arm) return;
				js_arms_pub_->publish(makeCSP(arm_joints_, msg->position));
			});
		// 关节规划: [q0..q(n-1), speed_rate] 共 n+1 值 (mos 语义: 第 n+1 = 速度比例)
		joint_plan_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
			"/sdk/arm/joint_plan_cmd", rclcpp::QoS(1).reliable(),
			[this, n_arm](const std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
				if (msg->data.size() != n_arm + 1) return;
				if (msg->data[n_arm] < 0.0 || msg->data[n_arm] > 1.0)
				{
					warnOnce("joint_plan speed_rate 超出 [0,1] 被忽略");
				}
				else if (msg->data[n_arm] != 1.0)
				{
					warnOnce("joint_plan speed_rate 解析成功 (执行速度缩放挂账)");
				}
				js_arms_pub_->publish(makeCSP(arm_joints_,
					std::vector<double>(msg->data.begin(), msg->data.begin() + static_cast<long>(n_arm))));
			});
		// 笛卡尔规划 (绝对位姿): [Lxyz(3), Lquat_xyzw(4), Rxyz(3), Rquat(4), speed_rate] 共 15 值
		cart_plan_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
			"/sdk/arm/cartesian_plan_cmd", rclcpp::QoS(1).reliable(),
			[this](const std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
				if (msg->data.size() != 15) return;
				if (msg->data[14] != 1.0) warnOnce("cartesian_plan speed_rate (执行速度缩放挂账)");
				geometry_msgs::msg::PoseArray pa;
				geometry_msgs::msg::Pose p;
				p.position.x = msg->data[0]; p.position.y = msg->data[1]; p.position.z = msg->data[2];
				p.orientation.x = msg->data[3]; p.orientation.y = msg->data[4];
				p.orientation.z = msg->data[5]; p.orientation.w = msg->data[6];
				pa.poses.push_back(applyTcp(p, true));
				p.position.x = msg->data[7]; p.position.y = msg->data[8]; p.position.z = msg->data[9];
				p.orientation.x = msg->data[10]; p.orientation.y = msg->data[11];
				p.orientation.z = msg->data[12]; p.orientation.w = msg->data[13];
				pa.poses.push_back(applyTcp(p, false));
				whole_body_pub_->publish(pa);
			});
		// 笛卡尔规划 (相对偏移, mos 布局): [Lxyz_off(3), Lrpy_off(3), Rxyz_off(3), Rrpy_off(3),
		// speed_rate, tcp_frame] 共 14 值。目标 = 当前末端位姿复合偏移 (xyz 按帧选择, rpy 后乘)。
		cart_plan_offset_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
			"/sdk/arm/cartesian_plan_offset_cmd", rclcpp::QoS(1).reliable(),
			[this](const std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
				if (msg->data.size() != 14) return;
				if (msg->data[12] != 1.0) warnOnce("plan_offset speed_rate (执行速度缩放挂账)");
				const bool tcp_frame = msg->data[13] != 0.0;
				geometry_msgs::msg::PoseArray pa;
				const char * tips[2] = {left_tip_.c_str(), right_tip_.c_str()};
				for (int side = 0; side < 2; ++side)
				{
					geometry_msgs::msg::Pose cur;
					if (!lookupTip(tips[side], cur))
					{
						RCLCPP_WARN(get_logger(), "plan_offset: TF %s→%s 不可用, 本条丢弃", base_frame_.c_str(), tips[side]);
						return;
					}
					const size_t o = static_cast<size_t>(side) * 6;
					geometry_msgs::msg::Pose off{};
					off.orientation = rpyToQuat(msg->data[o + 3], msg->data[o + 4], msg->data[o + 5]);
					if (tcp_frame)
					{
						// 工具系: 目标 = 当前 ∘ (工具系偏移)
						geometry_msgs::msg::Pose d{};
						d.position.x = msg->data[o]; d.position.y = msg->data[o + 1]; d.position.z = msg->data[o + 2];
						off.position = d.position;
						pa.poses.push_back(applyTcp(compose(cur, off), side == 0));
					}
					else
					{
						// 基座系: 平移加在基座系, 旋转后乘 (rpy 仍为工具系欧拉)
						geometry_msgs::msg::Pose tgt = compose(cur, off);
						tgt.position.x += msg->data[o];
						tgt.position.y += msg->data[o + 1];
						tgt.position.z += msg->data[o + 2];
						pa.poses.push_back(applyTcp(tgt, side == 0));
					}
				}
				whole_body_pub_->publish(pa);
			});
		left_cart_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
			"/sdk/arm/left_cartesian_servo_cmd", rclcpp::QoS(1).best_effort(),
			[this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
				left_pose_ = *msg; have_left_ = true; publishWholeBody();
			});
		right_cart_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
			"/sdk/arm/right_cartesian_servo_cmd", rclcpp::QoS(1).best_effort(),
			[this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
				right_pose_ = *msg; have_right_ = true; publishWholeBody();
			});
	}

	// TCP 偏移应用: 目标法兰 = 目标 TCP × offset⁻¹ (SetTcpOffset 语义)
	[[nodiscard]] geometry_msgs::msg::Pose applyTcp(const geometry_msgs::msg::Pose & tcp_target, bool left) const
	{
		if (!have_tcp_)
		{
			return tcp_target;
		}
		return compose(tcp_target, invert(left ? tcp_left_ : tcp_right_));
	}

	void setupBodySubscriptions()
	{
		chassis_sub_ = create_subscription<geometry_msgs::msg::Twist>(
			"/sdk/chassis/velocity_cmd", rclcpp::QoS(1).best_effort(),
			[this](const geometry_msgs::msg::Twist::ConstSharedPtr msg) {
				cmd_vel_pub_->publish(*msg);   // 无底盘机型: /cmd_vel 无消费者, 转发无害
			});
		if (!torso_joints_.empty())
		{
			// mos 语义: data=[height, speed_rate(可选, 默认1.0)]; height [m]
			body_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
				"/sdk/body/height_cmd", rclcpp::QoS(1).best_effort(),
				[this](const std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
					if (msg->data.empty()) return;
					if (msg->data.size() > 1 && msg->data[1] != 1.0)
					{
						warnOnce("body height speed_rate (执行速度缩放挂账)");
					}
					js_torso_pub_->publish(makeCSP(torso_joints_, {msg->data[0]}));
				});
		}
		if (!head_joints_.empty())
		{
			head_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
				"/sdk/head/cmd", rclcpp::QoS(1).best_effort(),
				[this, n = head_joints_.size()](const std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
					if (msg->data.size() != n) return;
					js_head_pub_->publish(makeCSP(head_joints_, msg->data));
				});
		}
		// 夹爪: mos 语义 = 开合比例 [0,1] (0=全开) → 比例 × 行程
		if (gripper_joints_.size() == 2)
		{
			gripper_left_sub_ = create_subscription<std_msgs::msg::Float64>(
				"/sdk/gripper/left_cmd", rclcpp::QoS(1).best_effort(),
				[this](const std_msgs::msg::Float64::ConstSharedPtr msg) {
					gripper_left_ = msg->data;
					publishGripper();
				});
			gripper_right_sub_ = create_subscription<std_msgs::msg::Float64>(
				"/sdk/gripper/right_cmd", rclcpp::QoS(1).best_effort(),
				[this](const std_msgs::msg::Float64::ConstSharedPtr msg) {
					gripper_right_ = msg->data;
					publishGripper();
				});
		}
		// 灵巧手: [pos..., tor_limit..., vel_limit..., acc_limit...] (4n 布局) —— 消费者待灵巧手域 (M5+),
		// 诚实记录不静默丢弃
		hand_left_sub_ = create_subscription<std_msgs::msg::UInt8MultiArray>(
			"/sdk/hand/left_cmd", rclcpp::QoS(1).reliable(),
			[this](const std_msgs::msg::UInt8MultiArray::ConstSharedPtr) {
				warnOnce("hand/left_cmd 已收 (灵巧手执行域未建, 丢弃)");
			});
		hand_right_sub_ = create_subscription<std_msgs::msg::UInt8MultiArray>(
			"/sdk/hand/right_cmd", rclcpp::QoS(1).reliable(),
			[this](const std_msgs::msg::UInt8MultiArray::ConstSharedPtr) {
				warnOnce("hand/right_cmd 已收 (灵巧手执行域未建, 丢弃)");
			});
	}

	// 全停清单 = 本机型在册的运动控制器 (缺席子系统自动不含)
	std::vector<std::string> allControllers() const
	{
		std::vector<std::string> all = {js_arms_, whole_body_};
		if (!head_joints_.empty()) all.push_back(js_head_);
		if (!torso_joints_.empty()) all.push_back(js_torso_);
		if (gripper_joints_.size() == 2) all.push_back(js_gripper_);
		return all;
	}

	void setupServices()
	{
		// 模式切换 (mos srv: int8 1-4; 0=我们扩展的全停语义)
		set_mode_srv_ = create_service<SetControlMode>(
			"/sdk/set_control_mode",
			[this](const SetControlMode::Request::SharedPtr req, SetControlMode::Response::SharedPtr res) {
				if (estopped_)
				{
					// mos 语义: 急停期间拒绝模式切换 (EMERGENCY_STOPPED 守卫)——否则外部
					// 可借 set_control_mode 激活控制器绕过急停。解除走 /sdk/emergency_stop。
					res->success = false;
					res->message = "emergency stop is active";
					return;
				}
				current_mode_ = static_cast<uint8_t>(req->mode);
				switch (req->mode)
				{
				case 0:
					res->success = doSwitch(allControllers(), {});
					res->message = "kIdle";
					break;
				case SetControlMode::Request::JOINT_SERVO:
				case SetControlMode::Request::JOINT_PLAN:
					res->success = doSwitch({whole_body_}, {js_arms_});
					res->message = (req->mode == SetControlMode::Request::JOINT_SERVO) ? "JOINT_SERVO" : "JOINT_PLAN";
					break;
				case SetControlMode::Request::CARTESIAN_SERVO:
				case SetControlMode::Request::CARTESIAN_PLAN:
					res->success = doSwitch({js_arms_}, {whole_body_});
					res->message = (req->mode == SetControlMode::Request::CARTESIAN_SERVO) ? "CARTESIAN_SERVO" : "CARTESIAN_PLAN";
					break;
				default:
					res->success = false;
					res->message = "未知模式 " + std::to_string(req->mode);
				}
			}, rmw_qos_profile_services_default, svc_group_);
		// 急停 (mos srv: bool enable)
		estop_srv_ = create_service<EmergencyStop>(
			"/sdk/emergency_stop",
			[this](const EmergencyStop::Request::SharedPtr req, EmergencyStop::Response::SharedPtr res) {
				if (req->enable)
				{
					res->success = doSwitch(allControllers(), {});
					res->message = res->success ? "急停生效" : "急停失败";
					if (res->success) estopped_ = true;
				}
				else
				{
					std::vector<std::string> js_all;
					for (const auto & c : allControllers())
					{
						if (c != whole_body_) js_all.push_back(c);
					}
					res->success = doSwitch({}, js_all);
					res->message = res->success ? "急停解除" : "解除失败";
					if (res->success) estopped_ = false;
				}
			}, rmw_qos_profile_services_default, svc_group_);
		// TCP 偏移 (法兰→TCP 固定偏移, 左右同时生效)
		tcp_srv_ = create_service<unistackbot_interface::srv::SetTcpOffset>(
			"/sdk/set_tcp_offset",
			[this](const unistackbot_interface::srv::SetTcpOffset::Request::SharedPtr req,
				unistackbot_interface::srv::SetTcpOffset::Response::SharedPtr res) {
				tcp_left_ = req->left_tcp_offset;
				tcp_right_ = req->right_tcp_offset;
				have_tcp_ = true;
				res->success = true;
				res->message = "TCP 偏移已生效 (目标法兰 = 目标 TCP × offset⁻¹)";
			}, rmw_qos_profile_services_default, svc_group_);
		// TF 四件 (Lookup*/Transform*; Current* 语义 = 内存 FK 快照, 我们用 TF 最新值等位)
		lookup_srv_ = create_service<unistackbot_interface::srv::LookupTransform>(
			"/sdk/lookup_transform",
			[this](const unistackbot_interface::srv::LookupTransform::Request::SharedPtr req,
				unistackbot_interface::srv::LookupTransform::Response::SharedPtr res) {
				res->transform = lookupTf(req->target_frame, req->source_frame, req->timeout_sec, res->success, res->message);
			}, rmw_qos_profile_services_default, svc_group_);
		lookup_cur_srv_ = create_service<unistackbot_interface::srv::LookupCurrentTransform>(
			"/sdk/lookup_current_transform",
			[this](const unistackbot_interface::srv::LookupCurrentTransform::Request::SharedPtr req,
				unistackbot_interface::srv::LookupCurrentTransform::Response::SharedPtr res) {
				(void)req->use_real;   // 我们无规划/真机双 FK 之分, 统一 TF 最新值
				res->transform = lookupTf(req->target_frame, req->source_frame, 0.05, res->success, res->message);
			}, rmw_qos_profile_services_default, svc_group_);
		transform_srv_ = create_service<unistackbot_interface::srv::TransformPose>(
			"/sdk/transform_pose",
			[this](const unistackbot_interface::srv::TransformPose::Request::SharedPtr req,
				unistackbot_interface::srv::TransformPose::Response::SharedPtr res) {
				res->success = transformPose(req->source_pose, req->source_frame, req->target_frame,
					req->timeout_sec, res->target_pose, res->message);
			}, rmw_qos_profile_services_default, svc_group_);
		transform_cur_srv_ = create_service<unistackbot_interface::srv::TransformCurrentPose>(
			"/sdk/transform_current_pose",
			[this](const unistackbot_interface::srv::TransformCurrentPose::Request::SharedPtr req,
				unistackbot_interface::srv::TransformCurrentPose::Response::SharedPtr res) {
				(void)req->use_real;
				res->success = transformPose(req->source_pose, req->source_frame, req->target_frame,
					0.05, res->target_pose, res->message);
			}, rmw_qos_profile_services_default, svc_group_);
		// 电机互锁策略 (LUT): set 存 + 校验, get 回读——真机互锁消费挂账 M2b 安全批次
		inhibit_set_srv_ = create_service<unistackbot_interface::srv::SetMotorInhibitPolicy>(
			"/sdk/set_motor_inhibit_policy",
			[this](const unistackbot_interface::srv::SetMotorInhibitPolicy::Request::SharedPtr req,
				unistackbot_interface::srv::SetMotorInhibitPolicy::Response::SharedPtr res) {
				const auto & p = req->policy;
				if (p.joint_names.size() != p.joint_count || p.action.size() != p.joint_count * p.error_code_count)
				{
					res->success = false;
					res->result_code = unistackbot_interface::srv::SetMotorInhibitPolicy::Response::INVALID_POLICY;
					res->message = "policy 维度不自洽";
					return;
				}
				inhibit_policy_ = p;
				res->success = true;
				res->result_code = unistackbot_interface::srv::SetMotorInhibitPolicy::Response::APPLIED;
				res->active_revision = p.revision;
				res->message = "已存储 (互锁执行消费挂账 M2b)";
			}, rmw_qos_profile_services_default, svc_group_);
		inhibit_get_srv_ = create_service<unistackbot_interface::srv::GetMotorInhibitPolicy>(
			"/sdk/get_motor_inhibit_policy",
			[this](const unistackbot_interface::srv::GetMotorInhibitPolicy::Request::SharedPtr,
				unistackbot_interface::srv::GetMotorInhibitPolicy::Response::SharedPtr res) {
				if (inhibit_policy_.joint_count == 0)
				{
					res->source = unistackbot_interface::srv::GetMotorInhibitPolicy::Response::BUILTIN;
					res->policy = unistackbot_interface::msg::MotorInhibitPolicy();
					return;
				}
				res->source = unistackbot_interface::srv::GetMotorInhibitPolicy::Response::SERVICE;
				res->policy = inhibit_policy_;
			});
	}

	[[nodiscard]] geometry_msgs::msg::Transform lookupTf(const std::string & target, const std::string & source,
		double timeout_sec, bool & ok, std::string & why)
	{
		try
		{
			const auto tf = tf_buffer_.lookupTransform(target, source, tf2::TimePointZero,
				tf2::durationFromSec(timeout_sec > 0.0 ? timeout_sec : 0.05));
			ok = true;
			return tf.transform;
		}
		catch (const std::exception & e)
		{
			ok = false;
			why = e.what();
			return geometry_msgs::msg::Transform();
		}
	}

	[[nodiscard]] bool transformPose(const geometry_msgs::msg::Pose & src, const std::string & from,
		const std::string & to, double timeout_sec, geometry_msgs::msg::Pose & out, std::string & why)
	{
		try
		{
			geometry_msgs::msg::PoseStamped ps;
			ps.header.frame_id = from;
			ps.pose = src;
			auto out_stamped = tf_buffer_.transform(ps, to,
				tf2::durationFromSec(timeout_sec > 0.0 ? timeout_sec : 0.05));
			out = out_stamped.pose;
			return true;
		}
		catch (const std::exception & e)
		{
			why = e.what();
			return false;
		}
	}

	void publishWholeBody()
	{
		if (!have_left_ || !have_right_) return;
		geometry_msgs::msg::PoseArray msg;
		msg.poses = {applyTcp(left_pose_.pose, true), applyTcp(right_pose_.pose, false)};
		whole_body_pub_->publish(msg);
	}

	void publishGripper()
	{
		// mos [0,1] 开合比例 → 比例 × 行程; 出界钳位; 未下发侧持 0 (全开)
		auto scale = [travel = gripper_travel_m_](double p) {
			const double c = p < 0.0 ? 0.0 : (p > 1.0 ? 1.0 : p);
			return c * travel;
		};
		js_gripper_pub_->publish(makeCSP(gripper_joints_, {scale(gripper_left_), scale(gripper_right_)}));
	}

	// 幂等切换: 先查现态只切增量 (Humble 对"停用已 inactive"记 WARN 且可整单失败),
	// 空增量 = 已在目标态直接成功。原生服务客户端, 不起壳。
	[[nodiscard]] bool doSwitch(const std::vector<std::string> & deactivate,
		const std::vector<std::string> & activate)
	{
		using controller_manager_msgs::srv::ListControllers;
		using controller_manager_msgs::srv::SwitchController;
		auto resp = callService(list_cli_, std::make_shared<ListControllers::Request>(), 3.0);
		if (!resp)
		{
			RCLCPP_ERROR(get_logger(), "doSwitch: list_controllers 3s 无响应");
			return false;
		}
		std::map<std::string, std::string> state;
		for (const auto & c : resp->controller)
		{
			state[c.name] = c.state;
		}
		std::vector<std::string> de, ac;
		for (const auto & n : deactivate)
		{
			if (state.count(n) && state[n] == "active") de.push_back(n);
		}
		for (const auto & n : activate)
		{
			if (state.count(n) && state[n] == "inactive") ac.push_back(n);
		}
		if (de.empty() && ac.empty()) return true;
		auto sw_req = std::make_shared<SwitchController::Request>();
		sw_req->deactivate_controllers = de;
		sw_req->activate_controllers = ac;
		sw_req->strictness = SwitchController::Request::STRICT;
		auto sw_resp = callService(switch_cli_, sw_req, 10.0);
		if (!sw_resp)
		{
			RCLCPP_ERROR(get_logger(), "doSwitch: switch_controller 10s 无响应 (de=%zu ac=%zu)",
				de.size(), ac.size());
			return false;
		}
		return sw_resp->ok;
	}

	// 服务调用桥: 回调式 async_send_request + shared_ptr<promise>。
	// 裸 future 形态在 Humble 实测 SIGSEGV——响应在执行器线程内经回调取值, promise 闭包保活。
	template<typename CliT>
	typename CliT::Response::SharedPtr callService(const std::shared_ptr<CliT> & cli,
		typename CliT::Request::SharedPtr req, double timeout_s)
	{
		auto prom = std::make_shared<std::promise<typename CliT::Response::SharedPtr>>();
		auto fut = prom->get_future();
		cli->async_send_request(req,
			[prom](typename CliT::SharedFuture f) {
				if (f.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
				{
					prom->set_value(f.get());
				}
			});
		if (fut.wait_for(std::chrono::duration<double>(timeout_s)) != std::future_status::ready)
		{
			return nullptr;
		}
		return fut.get();
	}

	rclcpp::Publisher<JointCommand>::SharedPtr js_arms_pub_, js_head_pub_, js_torso_pub_, js_gripper_pub_;
	rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr whole_body_pub_;
	rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
	rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_servo_sub_;
	rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr joint_plan_sub_, cart_plan_sub_, cart_plan_offset_sub_, head_sub_, body_sub_;
	rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr left_cart_sub_, right_cart_sub_;
	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr chassis_sub_;
	rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr gripper_left_sub_, gripper_right_sub_;
	rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr hand_left_sub_, hand_right_sub_;
	rclcpp::Service<SetControlMode>::SharedPtr set_mode_srv_;
	rclcpp::Service<EmergencyStop>::SharedPtr estop_srv_;
	rclcpp::Service<unistackbot_interface::srv::SetTcpOffset>::SharedPtr tcp_srv_;
	rclcpp::Service<unistackbot_interface::srv::LookupTransform>::SharedPtr lookup_srv_;
	rclcpp::Service<unistackbot_interface::srv::LookupCurrentTransform>::SharedPtr lookup_cur_srv_;
	rclcpp::Service<unistackbot_interface::srv::TransformPose>::SharedPtr transform_srv_;
	rclcpp::Service<unistackbot_interface::srv::TransformCurrentPose>::SharedPtr transform_cur_srv_;
	rclcpp::Service<unistackbot_interface::srv::SetMotorInhibitPolicy>::SharedPtr inhibit_set_srv_;
	rclcpp::Service<unistackbot_interface::srv::GetMotorInhibitPolicy>::SharedPtr inhibit_get_srv_;
	rclcpp::CallbackGroup::SharedPtr svc_group_;
	rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_cli_;
	rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr switch_cli_;
	tf2_ros::Buffer tf_buffer_;
	tf2_ros::TransformListener tf_listener_;
	unistackbot_interface::msg::MotorInhibitPolicy inhibit_policy_{};
	geometry_msgs::msg::PoseStamped left_pose_, right_pose_;
	bool have_left_{false}, have_right_{false};
	double gripper_left_{0.0}, gripper_right_{0.0};
	bool estopped_{false};
	uint8_t current_mode_{0};
	rclcpp::Publisher<unistackbot_interface::msg::RobotStatus>::SharedPtr status_pub_;
	rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace mos_compat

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
