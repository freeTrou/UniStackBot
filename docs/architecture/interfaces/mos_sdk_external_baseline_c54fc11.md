# MOS SDK外部接口源码基线：c54fc11

状态：冻结源码快照，供评审比对；不是新架构已兼容的测试报告。

- SDK：`SDK_V2 / c54fc1190d31de12efd4d692eb1068e4b8283b63`。
- 公开别名依赖：`arm_controller / a24622848f325c426c30ed1c99db2a9129f4515d` 的 `plan_status.h`。
- 从固定Git对象读取，不使用可能继续变化的工作树。宏条件原样保留；表中的根命名空间展示不改变源码相对名称。
- 配套依赖的实际业务ABI、远端运行图、发布频率和启动配置仍需现场/业务产物核实。
- 同目录JSON记录文件SHA-256、Git对象与实体清单；绑定源码和IDL原文是本附录的精确基线。

## 1. 外部ROS实体清单

| 种类 | 声明名称 | 消息/服务/Action类型 | 编译条件 | 来源行 |
|---|---|---|---|---|
| subscription | `sdk/arm/joint_servo_cmd` | `sensor_msgs::msg::JointState` | `all builds` | `src/ros_interface/ros_interface.cpp:102` |
| subscription | `sdk/arm/left_cartesian_servo_cmd` | `geometry_msgs::msg::PoseStamped` | `all builds` | `src/ros_interface/ros_interface.cpp:104` |
| subscription | `sdk/arm/right_cartesian_servo_cmd` | `geometry_msgs::msg::PoseStamped` | `all builds` | `src/ros_interface/ros_interface.cpp:107` |
| subscription | `sdk/arm/joint_plan_cmd` | `std_msgs::msg::Float64MultiArray` | `all builds` | `src/ros_interface/ros_interface.cpp:112` |
| subscription | `sdk/arm/cartesian_plan_cmd` | `std_msgs::msg::Float64MultiArray` | `all builds` | `src/ros_interface/ros_interface.cpp:114` |
| subscription | `sdk/arm/cartesian_plan_offset_cmd` | `std_msgs::msg::Float64MultiArray` | `all builds` | `src/ros_interface/ros_interface.cpp:116` |
| subscription | `sdk/chassis/velocity_cmd` | `geometry_msgs::msg::Twist` | `all builds` | `src/ros_interface/ros_interface.cpp:120` |
| subscription | `sdk/body/height_cmd` | `std_msgs::msg::Float64MultiArray` | `all builds` | `src/ros_interface/ros_interface.cpp:122` |
| subscription | `sdk/head/cmd` | `std_msgs::msg::Float64MultiArray` | `#ifdef MOS2` | `src/ros_interface/ros_interface.cpp:125` |
| subscription | `sdk/gripper/left_cmd` | `std_msgs::msg::Float64` | `all builds` | `src/ros_interface/ros_interface.cpp:128` |
| subscription | `sdk/gripper/right_cmd` | `std_msgs::msg::Float64` | `all builds` | `src/ros_interface/ros_interface.cpp:130` |
| subscription | `sdk/hand/left_cmd` | `std_msgs::msg::UInt8MultiArray` | `#ifdef MOS2` | `src/ros_interface/ros_interface.cpp:133` |
| subscription | `sdk/hand/right_cmd` | `std_msgs::msg::UInt8MultiArray` | `#ifdef MOS2` | `src/ros_interface/ros_interface.cpp:135` |
| service | `sdk/set_control_mode` | `mos_sdk_msgs::srv::SetControlMode` | `all builds` | `src/ros_interface/ros_interface.cpp:140` |
| service | `sdk/set_tcp_offset` | `mos_sdk_msgs::srv::SetTcpOffset` | `all builds` | `src/ros_interface/ros_interface.cpp:146` |
| service | `sdk/emergency_stop` | `mos_sdk_msgs::srv::EmergencyStop` | `all builds` | `src/ros_interface/ros_interface.cpp:152` |
| service | `sdk/lookup_transform` | `mos_sdk_msgs::srv::LookupTransform` | `all builds` | `src/ros_interface/ros_interface.cpp:158` |
| service | `sdk/transform_pose` | `mos_sdk_msgs::srv::TransformPose` | `all builds` | `src/ros_interface/ros_interface.cpp:164` |
| service | `sdk/lookup_current_transform` | `mos_sdk_msgs::srv::LookupCurrentTransform` | `all builds` | `src/ros_interface/ros_interface.cpp:170` |
| service | `sdk/transform_current_pose` | `mos_sdk_msgs::srv::TransformCurrentPose` | `all builds` | `src/ros_interface/ros_interface.cpp:176` |
| service | `sdk/set_motor_inhibit_policy` | `mos_sdk_msgs::srv::SetMotorInhibitPolicy` | `#ifdef MOS2` | `src/ros_interface/ros_interface.cpp:184` |
| service | `sdk/get_motor_inhibit_policy` | `mos_sdk_msgs::srv::GetMotorInhibitPolicy` | `#ifdef MOS2` | `src/ros_interface/ros_interface.cpp:192` |
| publisher | `base_vel_cmd` | `geometry_msgs::msg::TwistStamped` | `all builds` | `src/ros_viz.cpp:95` |
| publisher | `body_height_cmd` | `std_msgs::msg::Float64MultiArray` | `all builds` | `src/ros_viz.cpp:96` |
| publisher | `left_hand_pose_target` | `geometry_msgs::msg::PoseStamped` | `all builds` | `src/ros_viz.cpp:97` |
| publisher | `right_hand_pose_target` | `geometry_msgs::msg::PoseStamped` | `all builds` | `src/ros_viz.cpp:98` |
| publisher | `left_hand_pose_states` | `geometry_msgs::msg::PoseStamped` | `all builds` | `src/ros_viz.cpp:99` |
| publisher | `right_hand_pose_states` | `geometry_msgs::msg::PoseStamped` | `all builds` | `src/ros_viz.cpp:100` |
| publisher | `desired_robot/joint_states` | `sensor_msgs::msg::JointState` | `all builds` | `src/ros_viz.cpp:101` |
| publisher | `real_robot/joint_states` | `sensor_msgs::msg::JointState` | `all builds` | `src/ros_viz.cpp:102` |
| publisher | `desired_robot/collision_spheres` | `visualization_msgs::msg::MarkerArray` | `all builds` | `src/ros_viz.cpp:103` |
| publisher | `/sdk/chassis/wheel_twist` | `mos_sdk_msgs::msg::WheelTwist` | `#ifdef MOS2` | `src/ros_viz.cpp:106` |
| publisher | `/sdk/status` | `mos_sdk_msgs::msg::RobotStatus` | `#ifdef MOS2` | `src/ros_viz.cpp:107` |
| publisher | `desired_robot/left_hand_cmd` | `std_msgs::msg::UInt8MultiArray` | `#ifdef MOS2` | `src/ros_viz.cpp:108` |
| publisher | `desired_robot/right_hand_cmd` | `std_msgs::msg::UInt8MultiArray` | `#ifdef MOS2` | `src/ros_viz.cpp:110` |
| publisher | `real_robot/left_hand_states` | `std_msgs::msg::UInt8MultiArray` | `#ifdef MOS2` | `src/ros_viz.cpp:112` |
| publisher | `real_robot/right_hand_states` | `std_msgs::msg::UInt8MultiArray` | `#ifdef MOS2` | `src/ros_viz.cpp:114` |
| action_server | `sdk/arm/joint_plan_action` | `mos_sdk_msgs::action::JointPlan` | `all builds` | `src/ros_interface/ros_interface.cpp:202` |
| action_server | `sdk/arm/cartesian_plan_action` | `mos_sdk_msgs::action::CartesianPlan` | `all builds` | `src/ros_interface/ros_interface.cpp:208` |
| action_server | `sdk/arm/cartesian_plan_offset_action` | `mos_sdk_msgs::action::CartesianPlanOffset` | `all builds` | `src/ros_interface/ros_interface.cpp:214` |

以上为13个订阅、9个服务、3个Action服务端与15个显式发布者。TF由TransformBroadcaster另外发布；接口清单包括原frame树与命名空间，不把自动生成的Action底层服务当新增业务接口。

CmdQoS：KeepLast(1)、best_effort、volatile；PlanQoS：KeepLast(1)、reliable、volatile。ROSViz普通发布使用前者，collision_spheres使用reliable/transient_local。默认QoS之外的实际配置、频率和TF行为按原源码及业务部署核对。

## 2. Python导出索引

| 类/枚举 | 字符串命名的成员（含重载重复项） |
|---|---|
| `SE3` | `translation`, `set_translation`, `rotation`, `set_rotation`, `matrix` |
| `Mode` | `kIdle`, `kJointServo`, `kCartesianServo`, `kJointPlan`, `kCartesianPlan` |
| `ARM_ID` | `LEFT_ARM`, `RIGHT_ARM`, `BOTH_ARM` |
| `Twist` | `linear`, `angular` |
| `WheelTwistData` | `valid`, `full_twist_valid`, `linear_valid`, `yaw_valid`, `valid_wheel_count`, `observable_rank`, `vx_m_s`, `vy_m_s`, `wz_rad_s`, `residual_rms_m_s`, `condition_number` |
| `PlanError` | `NONE`, `PLANNER_ERROR`, `CONTROL_ERROR`, `STOPPED`, `SUPERSEDED`, `SHUTDOWN` |
| `CollisionPart` | `NONE`, `ARM`, `WAIST`, `HEAD`, `UNKNOWN` |
| `CollisionStatus` | `detected`, `part` |
| `PlanStatus` | `sequence`, `finished`, `reference_finished`, `error` |
| `PlanReceipt` | `sequence` |
| `PlanRejectCode` | `REJECT_NONE`, `REJECT_CARTESIAN_WORKSPACE`, `REJECT_JOINT_LIMIT`, `REJECT_SOFT_STOP` |
| `RobotState` | `timestamp_ns`, `real_timestamp_ns`, `joint_names`, `desired_joint_positions`, `desired_joint_velocities`, `desired_joint_torques`, `real_joint_positions`, `real_joint_velocities`, `real_joint_torques`, `real_wrench_Fx`, `real_wrench_Fy`, `real_wrench_Fz`, `real_wrench_Mx`, `real_wrench_My`, `real_wrench_Mz`, `real_error_code`, `real_temp`, `real_ctl_status`, `real_enable`, `communication_consecutive_timeout_count`, `communication_total_timeout_count`, `left_tcp_pose`, `right_tcp_pose`, `left_camera_pose`, `right_camera_pose`, `head_camera_pose`, `body_height`, `chassis_twist`, `is_planning_completed`, `plan_status`, `plan_cmd_reject_code`, `target_reached`, `target_feedback_valid`, `feedback_age_s`, `joint_error_rad`, `position_error_m`, `rotation_error_rad`, `collision_status`, `soft_stop_state`, `real_left_tcp_pose`, `real_right_tcp_pose`, `real_left_camera_pose`, `real_right_camera_pose`, `real_head_camera_pose`, `real_fk_valid`, `is_emergency_stopped`, `control_mode` |
| `MosController` | `connect`, `disconnect`, `set_control_mode`, `get_control_mode`, `is_plan_finished`, `set_joint_servo`, `set_cartesian_servo`, `set_joint_plan`, `set_joint_plan`, `set_cartesian_plan`, `set_cartesian_plan`, `set_cartesian_plan`, `set_cartesian_plan`, `go_waypoint`, `cancel_plan`, `set_tcp_offset`, `set_body`, `set_head`, `set_left_gripper`, `set_right_gripper`, `set_left_hand`, `set_right_hand`, `set_chassis_velocity`, `get_wheel_twist`, `get_robot_state`, `lookup_current_transform`, `transform_current_pose`, `lookup_transform_at`, `transform_pose_at`, `enable_emergency_stop`, `disable_emergency_stop`, `is_emergency_stopped`, `enable_ros_publisher`, `start_teleop`, `update_teleop`, `stop_teleop`, `is_teleop_running` |

构造函数、参数名/默认值、只读/可写属性、转换和重载以第4节完整绑定为准；本索引不把未绑定的C++方法虚构为Python接口。

## 3. 安装公共C++头原文

### include/mos_sdk/mos_sdk.h

```cpp
/**
 * @ Author: David
 * @ Create Time: 2026-03-17 21:34:21
 * @ Modified by: Your name
 * @ Modified time: 2026-08-11 20:32:12
 * @ Description:
 */

#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <yaml-cpp/yaml.h>
#include "mos_sdk/types.h"

namespace remote_hal {
struct VRData;
}

namespace sdk {

class MosController {
 public:
  MosController();
  ~MosController();

  bool connect();
  bool disconnect();

  // ============================================================================
  // 手臂控制
  // ============================================================================
  bool setControlMode(Mode mode);
  Mode getControlMode();
  bool isPlanFinished();

  bool setJointServo(const std::vector<double> target_q);
  bool setCartesianServo(const SE3& left_target_pose, const SE3& right_target_pose);
  bool setJointPlan(const std::vector<double> target_q, const double speed_rate);
  bool setCartesianPlan(const SE3 left_target_pose, const SE3 right_target_pose, const double speed_rate);
  bool setCartesianPlan(const Vec3& left_xyz_offset, const Vec3& left_rpy_offset,
                        const Vec3& right_xyz_offset, const Vec3& right_rpy_offset,
                        const double speed_rate, bool tcp_frame = false);
  // Optional receipts keep the non-blocking submission API and retain per-plan results.
  // Rejection clears the receipt, including when disconnected or emergency-stopped.
  bool setJointPlan(const std::vector<double> target_q, double speed_rate, PlanReceipt* receipt);
  bool setCartesianPlan(SE3 left_target_pose, SE3 right_target_pose, double speed_rate, PlanReceipt* receipt);
  bool setCartesianPlan(const Vec3& left_xyz_offset, const Vec3& left_rpy_offset,
                        const Vec3& right_xyz_offset, const Vec3& right_rpy_offset,
                        double speed_rate, bool tcp_frame, PlanReceipt* receipt);
  // joint plan 模式才能用
  bool goWaypoint(int32_t point_id, const double speed_rate);
  void setTcpOffset(const Vec3& left_xyz_offset, const Vec3& left_rpy_offset,
                    const Vec3& right_xyz_offset, const Vec3& right_rpy_offset);

  // ============================================================================
  // 腰部控制 + 头部控制
  // ============================================================================
  bool setBody(double height, double speed_rate);
#ifdef MOS2
  bool setHead(double yaw, double pitch);
#endif

  // ============================================================================
  // 夹爪 + 灵巧手控制
  // ============================================================================
  bool setLeftGripper(double close_ratio);
  bool setRightGripper(double close_ratio);
#ifdef MOS2
  bool setLeftHand(const std::vector<uint8_t> &pos, const std::vector<uint8_t> &tor_limit, const std::vector<uint8_t> &vel_limit, const std::vector<uint8_t> &acc_limit); // 灵巧手接口，参数
  bool setRightHand(const std::vector<uint8_t> &pos, const std::vector<uint8_t> &tor_limit, const std::vector<uint8_t> &vel_limit, const std::vector<uint8_t> &acc_limit);
#endif

  // ============================================================================
  // 底盘
  // ============================================================================
  bool setChassisVelocity(double vx, double vy, double wz);
#ifdef MOS2
  bool getWheelTwist(WheelTwistData& data);
#endif

  // ============================================================================
  // 系统状态查询
  // ============================================================================
  RobotState getRobotState();
  // 当前内存 FK 快照；不查询 TF2，真机 FK 失效时立即返回空值。
  std::optional<SE3> lookupCurrentTransform(const std::string& target_frame,
                                            const std::string& source_frame,
                                            bool use_real = false);
  std::optional<SE3> transformCurrentPose(const SE3& source_pose,
                                          const std::string& source_frame,
                                          const std::string& target_frame,
                                          bool use_real = false);
  // 按 ROS 时间戳查询 TF2；timestamp_ns=0 表示最新变换。
  std::optional<SE3> lookupTransformAt(const std::string& target_frame,
                                       const std::string& source_frame,
                                       int64_t timestamp_ns,
                                       double timeout_sec = 0.05);
  std::optional<SE3> transformPoseAt(const SE3& source_pose,
                                     const std::string& source_frame,
                                     const std::string& target_frame,
                                     int64_t timestamp_ns,
                                     double timeout_sec = 0.05);

  // ============================================================================
  // ROS2接口
  // ============================================================================
  void enableRosPublisher(bool enable);
  bool startTeleop();
  bool updateTeleop(const remote_hal::VRData& data);
  bool stopTeleop();
  bool isTeleopRunning() const;

  // ============================================================================
  // 急停功能
  // ============================================================================
  // Returns whether arm/head accepted braking; other subsystems still stop on failure.
  bool enableEmergencyStop();
  // Stop only if this plan still owns the arm. Uses the existing global soft stop.
  bool cancelPlan(uint64_t sequence);
  bool disableEmergencyStop();
  bool isEmergencyStopped() const;

  // ============================================================================
  // 待实现
  // ============================================================================
  // std::string getVersion();
  // bool sendCanFdFrame(uint32_t can_id, const std::vector<uint8_t>& data);

 private:
  bool enableEmergencyStop(uint64_t expected_sequence);
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace sdk
```

### include/mos_sdk/ros_viz.h

```cpp
/**
 * @ Author: David
 * @ Create Time: 2026-04-22 13:10:47
 * @ Modified by: David
 * @ Modified time: 2026-07-02 21:27:13
 * @ Description:
 */

#pragma once
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <string>
#include <visualization_msgs/msg/marker_array.hpp>

#include <atomic>
#include <cstdint>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include "mos_sdk/types.h"
#include "mos_hal/mos_hal.h"
#ifdef MOS2
#include "chassis_controller/four_wheel_steering_types.h"
#include "mos_sdk_msgs/msg/wheel_twist.hpp"
#include "mos_sdk_msgs/msg/robot_status.hpp"
#endif

namespace tf2_ros {
class Buffer;
class TransformBroadcaster;
class TransformListener;
}

namespace sdk {

class ROSViz {
 public:
  ROSViz(const std::string &node_name = "visual_node");
  ROSViz(const ROSViz &) = delete;
  ROSViz &operator=(const ROSViz &) = delete;
  ~ROSViz();

  // 仅保存最新一帧数据后立即返回，实际发布由内部工作线程异步完成
  void setData(Twist base_twist_desired, SE3 body_pose_desired, SE3 left_pose_desired, SE3 right_pose_desired, sensor_msgs::msg::JointState joint_desired);
  void setData(Twist base_twist_desired, SE3 body_pose_desired, SE3 left_pose_desired, SE3 right_pose_desired, sensor_msgs::msg::JointState joint_desired, hal::Jointstate joint_real);
  void setData(Twist base_twist_desired, SE3 body_pose_desired, SE3 left_pose_desired,
               SE3 right_pose_desired, SE3 left_pose_state,
               SE3 right_pose_state, sensor_msgs::msg::JointState joint_desired,
               hal::Jointstate joint_real);
  
#ifdef MOS2
  // 缓存轮速反馈数据，异步发布
  void setWheelTwist(const core::FourWheelTwistEstimate& estimate);
#endif
  // 缓存到下一帧 setData 快照中；真实反馈 stamp 为 0 时不发布。
  void setHandData(std::vector<uint8_t> left_desired,
                   std::vector<uint8_t> right_desired,
                   hal::HandState real = {});
  // 缓存到下一帧 setData 快照中，用于发布规划/真机业务 TF。
  void setTfData(const RobotState &state);
  // Loads the controller's collision YAML once; RViz follows the URDF link TFs.
  void configureCollision(const std::string &arm_config_path);
  std::optional<SE3> lookupTransformAt(const std::string &target_frame,
                                       const std::string &source_frame,
                                       int64_t timestamp_ns,
                                       double timeout_sec) const;

 private:
  // 一帧可视化数据快照
  struct VizData {
    Twist base_twist;
    SE3 body_pose = SE3::Identity();
    SE3 left_pose = SE3::Identity();
    SE3 right_pose = SE3::Identity();
    SE3 left_pose_state = SE3::Identity();
    SE3 right_pose_state = SE3::Identity();
    sensor_msgs::msg::JointState joint_desired;
    hal::Jointstate joint_real;
    std::vector<uint8_t> left_hand_desired;
    std::vector<uint8_t> right_hand_desired;
    std::vector<uint8_t> left_hand_real;
    std::vector<uint8_t> right_hand_real;
    RobotState robot_state;  // 用于 TF 发布和状态发布
#ifdef MOS2
    core::FourWheelTwistEstimate wheel_twist;  // 底盘轮速反馈
    bool has_wheel_twist = false;

#endif
    rclcpp::Time stamp{0};
    bool has_real = false;
    bool has_pose_state = false;
    bool has_hand_desired = false;
    bool has_hand_real = false;
    bool has_tf = false;
  };

  void enqueue(const Twist &base_twist, const SE3 &body_pose,
               const SE3 &left_pose, const SE3 &right_pose,
               const SE3 &left_pose_state, const SE3 &right_pose_state,
               sensor_msgs::msg::JointState joint_desired,
               hal::Jointstate joint_real, bool has_real, bool has_pose_state);
  void publishLoop();
  void publish(const VizData &data);

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr base_vel_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr body_height_cmd_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr left_hand_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr right_hand_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr left_hand_pose_state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr right_hand_pose_state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_desired_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_real_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr collision_pub_;
#ifdef MOS2
  rclcpp::Publisher<mos_sdk_msgs::msg::WheelTwist>::SharedPtr wheel_twist_pub_;
  rclcpp::Publisher<mos_sdk_msgs::msg::RobotStatus>::SharedPtr robot_status_pub_;
#endif
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr left_hand_desired_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr right_hand_desired_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr left_hand_real_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr right_hand_real_pub_;

  // 异步发布：只保留最新一帧，过期帧直接丢弃
  std::mutex mutex_;
  std::condition_variable cv_;
  VizData pending_;
  uint64_t seq_ = 0;
  std::atomic<bool> running_{false};
  std::thread worker_;
};
}  // namespace sdk
```

### include/mos_sdk/types.h

```cpp
/**
 * @ Author: David
 * @ Create Time: 2026-04-03 13:54:38
 * @ Modified by: Your name
 * @ Modified time: 2026-07-21 12:03:22
 * @ Description:
 */

#pragma once

#include <cstdint>
#include <limits>
#include "arm_controller/plan_status.h"

#include <Eigen/Dense>

namespace sdk {

using core::PlanError;
using core::PlanStatus;
using core::PlanReceipt;
using core::CollisionPart;
using core::CollisionStatus;

// ============================================================================
// 笛卡尔数据类型
// ============================================================================
using Vec3 = Eigen::Vector3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat3 = Eigen::Matrix3d;
using VecX = Eigen::VectorXd;
using MatXd = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>;
using Quat = Eigen::Quaterniond;
using SE3 = Eigen::Isometry3d;

struct Twist {
  Vec3 linear;
  Vec3 angular;
  Twist() : linear(Vec3::Zero()), angular(Vec3::Zero()) {}
  Twist(Vec3 linear, Vec3 angular) : linear(linear), angular(angular) {}
};

#ifdef MOS2
/** 最新真实四轮轮速正解 */
struct WheelTwistData {
  bool valid = false;
  bool full_twist_valid = false;
  bool linear_valid = false;
  bool yaw_valid = false;
  uint8_t valid_wheel_count = 0;
  uint8_t observable_rank = 0;
  double vx_m_s = 0.0;
  double vy_m_s = 0.0;
  double wz_rad_s = 0.0;
  double residual_rms_m_s = 0.0;
  double condition_number = 0.0;
};
#endif

// ============================================================================
// 机器人数据类型
// ============================================================================
enum class ARM_ID : int32_t { LEFT_ARM = 0, RIGHT_ARM, BOTH_ARM };

enum class Mode : int8_t {
  kIdle,
  kJointServo,
  kCartesianServo,
  kJointPlan,
  kCartesianPlan,
};

// SDK submission classification; independent of execution-time PlanError.
enum class PlanRejectCode : uint8_t {
  REJECT_NONE = 0,
  REJECT_CARTESIAN_WORKSPACE = 1,
  REJECT_JOINT_LIMIT = 2,
  REJECT_SOFT_STOP = 3,
};

struct RobotState {
  // FK 快照时间（Unix epoch 纳秒）；真机时间来自对应 HAL 关节反馈。
  int64_t timestamp_ns = 0;
  int64_t real_timestamp_ns = 0;

  // 电机状态
  std::vector<std::string> joint_names;
  std::vector<double> desired_joint_positions;
  std::vector<double> desired_joint_velocities;
  std::vector<double> desired_joint_torques; 
  std::vector<double> real_joint_positions;
  std::vector<double> real_joint_velocities;
  std::vector<double> real_joint_torques;
#ifdef MOS2
  // HAL 六维力原始反馈，数组下标与 HAL 协议保持一致：
  // [0] bus1：P20/P21 当前配置为左臂总线
  // [1] bus2：P20/P21 当前配置为右臂总线
  // [2] bus3：P20/P21 当前配置为头部总线
  // [3] bus_chassis：底盘/升降总线
  // 总线含义不代表六维力传感器的具体安装位置或坐标系。
  std::vector<float> real_wrench_Fx;
  std::vector<float> real_wrench_Fy;
  std::vector<float> real_wrench_Fz;
  std::vector<float> real_wrench_Mx;
  std::vector<float> real_wrench_My;
  std::vector<float> real_wrench_Mz;
#endif

  // 电机故障位掩码：bit0=不安全启动，bit1=控制模式无效，bit2=过压，
  // bit3=欠压，bit4=过速，bit5=过温，bit6=过流，bit7=未标定。
#ifdef MOS1
  std::vector<uint8_t> real_error_code;
#endif
#ifdef MOS2
  std::vector<uint32_t> real_error_code;
#endif
  std::vector<int8_t> real_temp;
  std::vector<uint16_t> real_ctl_status;
  std::vector<bool> real_enable;
  uint64_t communication_consecutive_timeout_count = 0;
  uint64_t communication_total_timeout_count = 0;

  // 机器人控制值
  SE3 left_tcp_pose = SE3::Identity();
  SE3 right_tcp_pose = SE3::Identity();
  SE3 left_camera_pose = SE3::Identity();
  SE3 right_camera_pose = SE3::Identity();
  SE3 head_camera_pose = SE3::Identity();
  double body_height;
  Twist chassis_twist;
  bool is_planning_completed = true;
  // Completion belongs to this plan; success of the reference does not imply arrival.
  PlanStatus plan_status;
  PlanRejectCode plan_cmd_reject_code = PlanRejectCode::REJECT_NONE;
  bool target_reached = false;
  bool target_feedback_valid = false;
  double feedback_age_s = -1.0;
  // Maximum over both arms. Non-applicable/unavailable errors are NaN.
  double joint_error_rad = std::numeric_limits<double>::quiet_NaN();
  double position_error_m = std::numeric_limits<double>::quiet_NaN();
  double rotation_error_rad = std::numeric_limits<double>::quiet_NaN();
  uint8_t soft_stop_state = 0;  // 0=inactive, 1=stopping, 2=stopped, 3=fault

  //碰撞反馈
  CollisionStatus collision_status;

  // 真机反馈 FK，仅在 real_fk_valid=true 时有效，不参与控制/规划/遥操
  SE3 real_left_tcp_pose = SE3::Identity();
  SE3 real_right_tcp_pose = SE3::Identity();
  SE3 real_left_camera_pose = SE3::Identity();
  SE3 real_right_camera_pose = SE3::Identity();
  SE3 real_head_camera_pose = SE3::Identity();
  bool real_fk_valid = false;
  bool is_emergency_stopped = false;
  Mode control_mode = Mode::kIdle;

  // 其他状态
  // uint8_t battery_level_1;
  // uint8_t battery_level_2;
};

}  // namespace sdk
```

### include/mos_sdk/utils.h

```cpp
/**
 * @ Author: David
 * @ Create Time: 2025-10-23 13:20:12
 * @ Modified by: David
 * @ Modified time: 2026-06-11 23:43:56
 * @ Description:
 */

#pragma once
#include <pthread.h>
#include <sched.h>

#include <chrono>
#include <string>

#include <mos_log/mos_log.h>

namespace sdk {

// 代码段耗时检测：作用域结束时若耗时超过 threshold_ms 则打印警告
// 用法：{ TIME_CHECK("section name", 2.0); ...要检测的代码... }
class ScopedTimer {
 public:
  ScopedTimer(const char* name, double threshold_ms)
      : name_(name), threshold_ms_(threshold_ms), start_(std::chrono::steady_clock::now()) {}
  ~ScopedTimer() {
    double cost_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start_).count();
    if (cost_ms > threshold_ms_) {
      MOS_WARN("ScopedTimer [%s] cost %.3f ms > threshold %.3f ms", name_, cost_ms, threshold_ms_);
    }
  }

 private:
  const char* name_;
  double threshold_ms_;
  std::chrono::steady_clock::time_point start_;
};

#define TIME_CHECK_CONCAT_INNER(a, b) a##b
#define TIME_CHECK_CONCAT(a, b) TIME_CHECK_CONCAT_INNER(a, b)
#define TIME_CHECK(name, threshold_ms) \
  sdk::ScopedTimer TIME_CHECK_CONCAT(_scoped_timer_, __LINE__)(name, threshold_ms)

bool SetRealTimeThread(pthread_t pid, std::string name, uint8_t priority, int bind_cpu);
}  // namespace sdk
```

### 公开别名依赖：arm_controller/plan_status.h

SDK的PlanReceipt/PlanStatus等直接使用该类型身份；保留此声明，不能以新内部类型覆盖。

```cpp
#pragma once

#include <cstdint>
#include <future>

namespace core {

enum class PlanError : uint8_t {
  kNone = 0,
  kPlanner = 1,
  kController = 2,
  kStopped = 3,
  kSuperseded = 4,
  kShutdown = 5,
};

enum class CollisionPart : uint8_t {
  kNone = 0,
  kArm = 1,
  kWaist = 2,
  kHead = 3,
  kUnknown = 255,
};

struct CollisionStatus {
  // Latched protection event, including active Cartesian avoidance, not proof
  // of physical contact. Streaming servo submissions do not clear this event.
  bool detected = false;
  CollisionPart part = CollisionPart::kNone;
};

struct PlanStatus {
  uint64_t sequence = 0;
  // The reference result is available, not a measured arrival/standstill guarantee.
  // Once true, it stays true for this sequence, including during a later stop.
  bool finished = true;
  bool reference_finished = false;
  PlanError error = PlanError::kNone;
};

// Immutable reference result. After reference_finished, poll getPlanStatus() for
// the same sequence until measured arrival: tracking may still fail or be stopped.
// Rejected submissions clear the receipt (sequence=0, result.valid()==false).
struct PlanReceipt {
  uint64_t sequence = 0;
  std::shared_future<PlanStatus> result;
};

}  // namespace core
```

## 4. Python绑定原文

```cpp
/**
 * @ Author: David
 * @ Create Time: 2026-04-09 15:03:57
 * @ Modified by: Your name
 * @ Modified time: 2026-08-11 21:11:20
 * @ Description:
 */

#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "mos_sdk/mos_sdk.h"
#include "mos_sdk/types.h"
#include "remote_hal/remote_hal.h"

namespace py = pybind11;
using namespace sdk;

namespace {

Eigen::Matrix4d se3_to_matrix(const SE3& pose) {
    return pose.matrix();
}

SE3 se3_from_matrix(const Eigen::Matrix4d& mat) {
    SE3 pose;
    pose = mat;
    return pose;
}

}  // namespace

// ============================================================================
// PYBIND11 module entry
// ============================================================================
PYBIND11_MODULE(mos_sdk, m) {
    m.doc() = "MosSDK Python bindings - Hardware abstraction layer for MOS robot";

    // =========================================================================
    // SE3 (Eigen::Isometry3d)
    // =========================================================================
    py::class_<SE3>(m, "SE3", "3D rigid transform (rotation + translation)")
        .def(py::init<>(), "Identity transform")
        .def(
            "translation",
            [](SE3& pose) -> Eigen::Vector3d { return pose.translation(); },
            "Get translation vector [x, y, z]")
        .def(
            "set_translation",
            [](SE3& pose, const Eigen::Vector3d& t) { pose.translation() = t; },
            py::arg("translation"), "Set translation vector")
        .def(
            "rotation",
            [](SE3& pose) -> Eigen::Matrix3d { return pose.linear(); },
            "Get 3x3 rotation matrix")
        .def(
            "set_rotation",
            [](SE3& pose, const Eigen::Matrix3d& r) {
                pose.linear() = Eigen::Quaterniond(r).normalized().toRotationMatrix();
            },
            py::arg("rotation"), "Set rotation matrix")
        .def("matrix", &se3_to_matrix, "Get 4x4 homogeneous transformation matrix")
        .def_static("from_matrix", &se3_from_matrix, py::arg("matrix"),
                    "Construct from 4x4 homogeneous transformation matrix");

    // =========================================================================
    // Mode
    // =========================================================================
    py::enum_<Mode>(m, "Mode", "Arm control mode")
        .value("kIdle", Mode::kIdle)
        .value("kJointServo", Mode::kJointServo)
        .value("kCartesianServo", Mode::kCartesianServo)
        .value("kJointPlan", Mode::kJointPlan)
        .value("kCartesianPlan", Mode::kCartesianPlan)
        .export_values();

    // =========================================================================
    // ARM_ID
    // =========================================================================
    py::enum_<ARM_ID>(m, "ARM_ID", "Arm identifier")
        .value("LEFT_ARM", ARM_ID::LEFT_ARM)
        .value("RIGHT_ARM", ARM_ID::RIGHT_ARM)
        .value("BOTH_ARM", ARM_ID::BOTH_ARM)
        .export_values();

    // =========================================================================
    // Twist
    // =========================================================================
    py::class_<Twist>(m, "Twist", "Linear and angular velocity")
        .def(py::init<>())
        .def_readwrite("linear", &Twist::linear)
        .def_readwrite("angular", &Twist::angular);

#ifdef MOS2
    // controller.get_wheel_twist() returns None before the first feedback sample.
    // Returned WheelTwistData.valid describes estimate quality.
    py::class_<WheelTwistData>(m, "WheelTwistData", "Wheel forward-kinematics estimate")
        .def(py::init<>())
        .def_readwrite("valid", &WheelTwistData::valid)
        .def_readwrite("full_twist_valid", &WheelTwistData::full_twist_valid)
        .def_readwrite("linear_valid", &WheelTwistData::linear_valid)
        .def_readwrite("yaw_valid", &WheelTwistData::yaw_valid)
        .def_readwrite("valid_wheel_count", &WheelTwistData::valid_wheel_count)
        .def_readwrite("observable_rank", &WheelTwistData::observable_rank)
        .def_readwrite("vx_m_s", &WheelTwistData::vx_m_s)
        .def_readwrite("vy_m_s", &WheelTwistData::vy_m_s)
        .def_readwrite("wz_rad_s", &WheelTwistData::wz_rad_s)
        .def_readwrite("residual_rms_m_s", &WheelTwistData::residual_rms_m_s)
        .def_readwrite("condition_number", &WheelTwistData::condition_number);
#endif

    // =========================================================================
    // RobotState
    // =========================================================================
    py::enum_<PlanError>(m, "PlanError")
        .value("NONE", PlanError::kNone)
        .value("PLANNER_ERROR", PlanError::kPlanner)
        .value("CONTROL_ERROR", PlanError::kController)
        .value("STOPPED", PlanError::kStopped)
        .value("SUPERSEDED", PlanError::kSuperseded)
        .value("SHUTDOWN", PlanError::kShutdown);
    py::enum_<CollisionPart>(m, "CollisionPart")
        .value("NONE", CollisionPart::kNone)
        .value("ARM", CollisionPart::kArm)
        .value("WAIST", CollisionPart::kWaist)
        .value("HEAD", CollisionPart::kHead)
        .value("UNKNOWN", CollisionPart::kUnknown);
    py::class_<CollisionStatus>(m, "CollisionStatus")
        .def_readonly("detected", &CollisionStatus::detected)
        .def_readonly("part", &CollisionStatus::part);
    py::class_<PlanStatus>(m, "PlanStatus")
        .def_readonly("sequence", &PlanStatus::sequence)
        .def_readonly("finished", &PlanStatus::finished)
        .def_readonly("reference_finished", &PlanStatus::reference_finished)
        .def_readonly("error", &PlanStatus::error);
    
    // PlanReceipt: returned by planning methods to track plan submission
    py::class_<PlanReceipt>(m, "PlanReceipt", "Plan submission receipt with sequence number")
        .def(py::init<>(), "Create empty receipt")
        .def_readwrite("sequence", &PlanReceipt::sequence, "Plan sequence number (0 if rejected)");
    py::enum_<PlanRejectCode>(m, "PlanRejectCode")
        .value("REJECT_NONE", PlanRejectCode::REJECT_NONE)
        .value("REJECT_CARTESIAN_WORKSPACE", PlanRejectCode::REJECT_CARTESIAN_WORKSPACE)
        .value("REJECT_JOINT_LIMIT", PlanRejectCode::REJECT_JOINT_LIMIT)
        .value("REJECT_SOFT_STOP", PlanRejectCode::REJECT_SOFT_STOP);
    py::class_<RobotState>(m, "RobotState", "Robot state snapshot")
        .def(py::init<>())
        .def_readwrite("timestamp_ns", &RobotState::timestamp_ns)
        .def_readwrite("real_timestamp_ns", &RobotState::real_timestamp_ns)
        .def_readwrite("joint_names", &RobotState::joint_names)
        .def_readwrite("desired_joint_positions", &RobotState::desired_joint_positions)
        .def_readwrite("desired_joint_velocities", &RobotState::desired_joint_velocities)
        .def_readwrite("desired_joint_torques", &RobotState::desired_joint_torques)
        .def_readwrite("real_joint_positions", &RobotState::real_joint_positions)
        .def_readwrite("real_joint_velocities", &RobotState::real_joint_velocities)
        .def_readwrite("real_joint_torques", &RobotState::real_joint_torques)
#ifdef MOS2
        .def_readwrite("real_wrench_Fx", &RobotState::real_wrench_Fx)
        .def_readwrite("real_wrench_Fy", &RobotState::real_wrench_Fy)
        .def_readwrite("real_wrench_Fz", &RobotState::real_wrench_Fz)
        .def_readwrite("real_wrench_Mx", &RobotState::real_wrench_Mx)
        .def_readwrite("real_wrench_My", &RobotState::real_wrench_My)
        .def_readwrite("real_wrench_Mz", &RobotState::real_wrench_Mz)
#endif
        .def_readwrite("real_error_code", &RobotState::real_error_code)
        .def_readwrite("real_temp", &RobotState::real_temp)
        .def_readwrite("real_ctl_status", &RobotState::real_ctl_status)
        .def_readwrite("real_enable", &RobotState::real_enable)
        .def_readwrite("communication_consecutive_timeout_count",
                       &RobotState::communication_consecutive_timeout_count)
        .def_readwrite("communication_total_timeout_count",
                       &RobotState::communication_total_timeout_count)
        .def_readwrite("left_tcp_pose", &RobotState::left_tcp_pose)
        .def_readwrite("right_tcp_pose", &RobotState::right_tcp_pose)
        .def_readwrite("left_camera_pose", &RobotState::left_camera_pose)
        .def_readwrite("right_camera_pose", &RobotState::right_camera_pose)
        .def_readwrite("head_camera_pose", &RobotState::head_camera_pose)
        .def_readwrite("body_height", &RobotState::body_height)
        .def_readwrite("chassis_twist", &RobotState::chassis_twist)
        .def_readwrite("is_planning_completed", &RobotState::is_planning_completed)
        .def_readonly("plan_status", &RobotState::plan_status)
        .def_readonly("plan_cmd_reject_code", &RobotState::plan_cmd_reject_code)
        .def_readonly("target_reached", &RobotState::target_reached)
        .def_readonly("target_feedback_valid", &RobotState::target_feedback_valid)
        .def_readonly("feedback_age_s", &RobotState::feedback_age_s)
        .def_readonly("joint_error_rad", &RobotState::joint_error_rad)
        .def_readonly("position_error_m", &RobotState::position_error_m)
        .def_readonly("rotation_error_rad", &RobotState::rotation_error_rad)
        .def_readonly("collision_status", &RobotState::collision_status)
        .def_readonly("soft_stop_state", &RobotState::soft_stop_state)
        .def_readwrite("real_left_tcp_pose", &RobotState::real_left_tcp_pose)
        .def_readwrite("real_right_tcp_pose", &RobotState::real_right_tcp_pose)
        .def_readwrite("real_left_camera_pose", &RobotState::real_left_camera_pose)
        .def_readwrite("real_right_camera_pose", &RobotState::real_right_camera_pose)
        .def_readwrite("real_head_camera_pose", &RobotState::real_head_camera_pose)
        .def_readwrite("real_fk_valid", &RobotState::real_fk_valid)
        .def_readonly("is_emergency_stopped", &RobotState::is_emergency_stopped)
        .def_readonly("control_mode", &RobotState::control_mode);

    // =========================================================================
    // MosController
    // =========================================================================
    py::class_<MosController>(m, "MosController", "MOS robot unified controller")
        .def(py::init<>(), "Create controller")
        .def("connect", &MosController::connect,
             "Connect hardware/simulation and start control thread")
        .def("disconnect", &MosController::disconnect, "Disconnect and stop control thread")

        // Arm control
        .def("set_control_mode", &MosController::setControlMode, py::arg("mode"),
             "Set arm control mode")
        .def("get_control_mode", &MosController::getControlMode, "Get arm control mode")
        .def("is_plan_finished", &MosController::isPlanFinished,
             "Check if current planning is completed")
        .def("set_joint_servo", &MosController::setJointServo, py::arg("target_q"),
             "Set joint servo target (14 DoF)")
        .def("set_cartesian_servo", &MosController::setCartesianServo,
             py::arg("left_target_pose"), py::arg("right_target_pose"),
             "Set Cartesian servo target")
        .def("set_joint_plan", py::overload_cast<const std::vector<double>, const double>(&MosController::setJointPlan), py::arg("target_q"),
             py::arg("speed_rate"), "Joint space planning (returns bool)")
        .def("set_joint_plan", 
             [](MosController& self, const std::vector<double>& target_q, double speed_rate, PlanReceipt& receipt) {
                 return self.setJointPlan(target_q, speed_rate, &receipt);
             },
             py::arg("target_q"), py::arg("speed_rate"), py::arg("receipt"),
             "Joint space planning with receipt (returns bool, fills receipt.sequence)")
        .def("set_cartesian_plan",
             py::overload_cast<SE3, SE3, double>(&MosController::setCartesianPlan),
             py::arg("left_target_pose"), py::arg("right_target_pose"),
             py::arg("speed_rate"), "Cartesian space planning (returns bool)")
        .def("set_cartesian_plan",
             [](MosController& self, SE3 left_pose, SE3 right_pose, double speed_rate, PlanReceipt& receipt) {
                 return self.setCartesianPlan(left_pose, right_pose, speed_rate, &receipt);
             },
             py::arg("left_target_pose"), py::arg("right_target_pose"),
             py::arg("speed_rate"), py::arg("receipt"),
             "Cartesian space planning with receipt (returns bool, fills receipt.sequence)")
        .def("set_cartesian_plan",
             py::overload_cast<const Vec3&, const Vec3&, const Vec3&, const Vec3&,
                               const double, bool>(&MosController::setCartesianPlan),
             py::arg("left_xyz_offset"), py::arg("left_rpy_offset"),
             py::arg("right_xyz_offset"), py::arg("right_rpy_offset"),
             py::arg("speed_rate"), py::arg("tcp_frame") = false,
             "Cartesian planning with offset (m, rad). tcp_frame=True uses TCP frame (returns bool)")
        .def("set_cartesian_plan",
             [](MosController& self, const Vec3& left_xyz, const Vec3& left_rpy,
                const Vec3& right_xyz, const Vec3& right_rpy,
                double speed_rate, bool tcp_frame, PlanReceipt& receipt) {
                 return self.setCartesianPlan(left_xyz, left_rpy, right_xyz, right_rpy,
                                               speed_rate, tcp_frame, &receipt);
             },
             py::arg("left_xyz_offset"), py::arg("left_rpy_offset"),
             py::arg("right_xyz_offset"), py::arg("right_rpy_offset"),
             py::arg("speed_rate"), py::arg("tcp_frame"), py::arg("receipt"),
             "Cartesian planning with offset and receipt (returns bool, fills receipt.sequence)")
        .def("go_waypoint", &MosController::goWaypoint, py::arg("point_id"),
             py::arg("speed_rate"), "Go to waypoint by id (joint plan mode only)")
        .def("cancel_plan", &MosController::cancelPlan, py::arg("sequence"),
             "Cancel a specific plan by sequence number (returns bool)")
        .def("set_tcp_offset", &MosController::setTcpOffset,
             py::arg("left_xyz_offset"), py::arg("left_rpy_offset"),
             py::arg("right_xyz_offset"), py::arg("right_rpy_offset"),
             "Set flange-to-TCP offset (xyz in m, rpy in rad, ZYX order)")

        // Body
        .def("set_body", &MosController::setBody, py::arg("height"), py::arg("speed_rate") = 1.0, "Set body height with speed rate [0,1]")

#ifdef MOS2
        // Head
        .def("set_head", &MosController::setHead, py::arg("yaw"), py::arg("pitch"),
             "Set head yaw/pitch (rad)")
#endif

        // Gripper
        .def("set_left_gripper", &MosController::setLeftGripper, py::arg("close_ratio"),
             "Set left gripper close ratio [0,1]")
        .def("set_right_gripper", &MosController::setRightGripper, py::arg("close_ratio"),
             "Set right gripper close ratio [0,1]")

#ifdef MOS2
        // Dexterous hand: pos / tor_limit / vel_limit / acc_limit 各 6 维
        .def("set_left_hand", &MosController::setLeftHand, py::arg("pos"), py::arg("tor_limit"),
             py::arg("vel_limit"), py::arg("acc_limit"), "Set left dexterous hand")
        .def("set_right_hand", &MosController::setRightHand, py::arg("pos"), py::arg("tor_limit"),
             py::arg("vel_limit"), py::arg("acc_limit"), "Set right dexterous hand")
#endif

        // Chassis
        .def("set_chassis_velocity", &MosController::setChassisVelocity, py::arg("vx"),
             py::arg("vy"), py::arg("wz"), "Set chassis velocity")
#ifdef MOS2
        .def("get_wheel_twist", [](MosController& controller) -> py::object {
            WheelTwistData data;
            if (!controller.getWheelTwist(data)) {
                return py::none();
            }
            return py::cast(data);
        }, "Return the latest wheel-twist estimate, or None before feedback is available")
#endif

        // State
        .def("get_robot_state", &MosController::getRobotState, "Get robot state snapshot")
        .def("lookup_current_transform", &MosController::lookupCurrentTransform,
             py::arg("target_frame"), py::arg("source_frame"), py::arg("real") = false,
             "Read target_T_source from the current FK snapshot")
        .def("transform_current_pose", &MosController::transformCurrentPose,
             py::arg("source_pose"), py::arg("source_frame"), py::arg("target_frame"),
             py::arg("real") = false,
             "Transform a pose with the current FK snapshot")
        .def("lookup_transform_at", &MosController::lookupTransformAt,
             py::arg("target_frame"), py::arg("source_frame"), py::arg("timestamp_ns"),
             py::arg("timeout_sec") = 0.05,
             "Query TF2 at a ROS timestamp in nanoseconds (0 means latest)")
        .def("transform_pose_at", &MosController::transformPoseAt,
             py::arg("source_pose"), py::arg("source_frame"), py::arg("target_frame"),
             py::arg("timestamp_ns"), py::arg("timeout_sec") = 0.05,
             "Transform a pose with TF2 at a ROS timestamp in nanoseconds")

        // Emergency stop
        .def("enable_emergency_stop", py::overload_cast<>(&MosController::enableEmergencyStop),
             "Enable emergency stop (hold current position)")
        .def("disable_emergency_stop", &MosController::disableEmergencyStop,
             "Disable emergency stop (resume control)")
        .def("is_emergency_stopped", &MosController::isEmergencyStopped,
             "Check if emergency stop is active")

        // ROS
        .def("enable_ros_publisher", &MosController::enableRosPublisher, py::arg("enable"),
             "Enable/disable ROS publisher")
#ifdef MOS2
        // Teleoperation
        .def("start_teleop", &MosController::startTeleop, "Start teleoperation")
        .def("update_teleop", &MosController::updateTeleop, py::arg("data"),
             "Apply one RemoteHal VR frame")
        .def("stop_teleop", &MosController::stopTeleop, "Stop teleoperation")
        .def("is_teleop_running", &MosController::isTeleopRunning,
             "Check whether teleoperation is running")
#endif
        ;
}
```

## 5. 原mos_sdk_msgs全部IDL

### msg/WheelTwist.msg

```text
std_msgs/Header header
geometry_msgs/Twist twist

bool valid
bool full_twist_valid
bool linear_valid
bool yaw_valid
uint8 valid_wheel_count
uint8 observable_rank
float64 residual_rms_m_s
float64 condition_number
```

### msg/MotorStatus.msg

```text
# MotorStatus.msg - 电机状态反馈

bool[] enable                        # 电机使能状态
uint16[] ctl_status                  # 电机控制状态（0x0=获取数据 0x1=复位 0x3=PD/MIT 0x5=ADRC 0x6=速度PI 0x7E=灾难性故障）
uint32[] error_code                  # 电机故障位掩码：bit0=不安全启动 bit1=控制模式无效 bit2=过压 bit3=欠压 bit4=过速 bit5=过温 bit6=过流 bit7=未标定；低8位全为1表示电机掉线
int8[] temp                          # 电机温度数组（单位：℃）
uint64 communication_consecutive_timeout_count  # 全局连续通信超时请求数
uint64 communication_total_timeout_count        # 全局累计通信超时请求数
```

### msg/WrenchStatus.msg

```text
# HAL 六维力原始状态
# 每个数组下标与 HAL 协议保持一致：
# [0] bus1：P20/P21 当前配置为左臂总线
# [1] bus2：P20/P21 当前配置为右臂总线
# [2] bus3：P20/P21 当前配置为头部总线
# [3] bus_chassis：底盘/升降总线

float32[] fx
float32[] fy
float32[] fz
float32[] mx
float32[] my
float32[] mz
```

### msg/RobotStatus.msg

```text
# RobotStatus.msg - 机器人核心状态消息

std_msgs/Header header

bool is_emergency_stopped            # 是否处于急停状态
bool is_planning_completed           # 规划是否完成（规划模式下有效）
PlanStatus plan_status               # 参考结果与真机到位观测分开
CollisionStatus collision_status     # 碰撞保护状态

uint8 soft_stop_state                # 0=inactive 1=stopping 2=stopped 3=fault
bool real_fk_valid                   # 真机 FK 是否有效
uint8 control_mode                   # 当前控制模式（0=Idle 1=JointServo 2=CartesianServo 3=JointPlan 4=CartesianPlan）

# 电机状态
MotorStatus motor_status

# HAL 六维力原始状态
WrenchStatus wrench_status

# 机身高度
float64 body_height                  # 机身高度（单位：米）

# 相机位姿（desired）
geometry_msgs/Pose left_camera_pose
geometry_msgs/Pose right_camera_pose
geometry_msgs/Pose head_camera_pose

# 相机位姿（real，仅在 real_fk_valid=true 时有效）
geometry_msgs/Pose real_left_camera_pose
geometry_msgs/Pose real_right_camera_pose
geometry_msgs/Pose real_head_camera_pose
```

### msg/CollisionStatus.msg

```text
bool detected                        # 是否触发碰撞保护
uint8 part                           # 0=none 1=arm 2=waist 3=head 255=unknown
```

### msg/PlanStatus.msg

```text
# Per-plan reference result and independent observation of real arrival.

# Error codes for plan execution
uint8 NONE=0
uint8 PLANNER_ERROR=1
uint8 CONTROL_ERROR=2
uint8 STOPPED=3
uint8 SUPERSEDED=4
uint8 SHUTDOWN=5

# Reject codes for plan cmd
uint8 REJECT_NONE=0
uint8 REJECT_CARTESIAN_WORKSPACE=1
uint8 REJECT_JOINT_LIMIT=2
uint8 REJECT_SOFT_STOP=3

uint64 sequence
uint8 plan_cmd_reject_code  # 最近一次规划调用的拒绝码（0=无拒绝 1=笛卡尔工作空间超限拒绝 2=关节限制拒绝 3=软急停拒绝）
bool finished
bool reference_finished
uint8 error_code
bool target_reached
bool feedback_valid
float64 feedback_age_s  # -1 when unavailable
float64 joint_error_rad  # maximum over both arms; NaN when unavailable/not applicable
float64 position_error_m
float64 rotation_error_rad
```

### msg/MotorInhibitPolicy.msg

```text
# MOS2 motor-inhibit LUT schema v1.
uint16 schema_version
uint64 revision
uint32 joint_count
uint32 error_code_count
string[] joint_names

# Flattened action[joint_index * error_code_count + fault_bit].
# Motor error_code is a bit mask. For simultaneous faults, every set bit 0..7
# is evaluated and the matching actions are OR-combined. Low byte 0xff is an
# offline/uninstalled sentinel and does not select any action.
# Each value is a target-joint mask; only bits 0..26 are valid.
uint32[] action
```

### srv/SetControlMode.srv

```text
# 手臂控制模式切换，mode 取值与 sdk::Mode（mos_sdk/types.h）一致
int8 JOINT_SERVO = 1
int8 CARTESIAN_SERVO = 2
int8 JOINT_PLAN = 3
int8 CARTESIAN_PLAN = 4
int8 mode
---
bool success
string message
```

### srv/SetTcpOffset.srv

```text
# 设置法兰到 TCP 的固定偏移（左右手同时生效）
# Pose 为法兰坐标系下 TCP 的位姿（position 单位 m，orientation 为四元数）
geometry_msgs/Pose left_tcp_offset
geometry_msgs/Pose right_tcp_offset
---
bool success
string message
```

### srv/EmergencyStop.srv

```text
# 急停控制服务
# enable: true 启用急停（保持当前位置），false 解除急停（恢复控制）
bool enable
---
bool success
string message
```

### srv/LookupTransform.srv

```text
# 查询两个坐标系之间的变换
# timestamp_ns=0 表示查询最新变换

string target_frame
string source_frame
int64 timestamp_ns  # 纳秒时间戳，0 表示最新
float64 timeout_sec  # 超时时间（秒），默认 0.05
---
bool success
string message
geometry_msgs/Transform transform  # target_frame 到 source_frame 的变换
```

### srv/TransformPose.srv

```text
# 对指定位姿执行坐标变换
# 将 source_frame 坐标系下的 source_pose 转换到 target_frame 坐标系
# timestamp_ns=0 表示使用最新变换

geometry_msgs/Pose source_pose
string source_frame
string target_frame
int64 timestamp_ns  # 纳秒时间戳，0 表示最新
float64 timeout_sec  # 超时时间（秒），默认 0.05
---
bool success
string message
geometry_msgs/Pose target_pose  # 转换后的位姿
```

### srv/LookupCurrentTransform.srv

```text
# 查询当前内存 FK 快照中的坐标变换
# 不查询 TF2，直接使用内存快照，真机 FK 失效时立即返回空值

string target_frame
string source_frame
bool use_real  # 是否使用真机 FK（默认 false，使用规划 FK）
---
bool success
string message
geometry_msgs/Transform transform  # target_frame 到 source_frame 的变换
```

### srv/TransformCurrentPose.srv

```text
# 使用当前内存 FK 快照变换位姿
# 不查询 TF2，直接使用内存快照，真机 FK 失效时立即返回空值

geometry_msgs/Pose source_pose
string source_frame
string target_frame
bool use_real  # 是否使用真机 FK（默认 false，使用规划 FK）
---
bool success
string message
geometry_msgs/Pose target_pose  # 转换后的位姿
```

### srv/GetMotorInhibitPolicy.srv

```text
---
uint8 BUILTIN=0
uint8 FILE=1
uint8 SERVICE=2
uint8 source
MotorInhibitPolicy policy
```

### srv/SetMotorInhibitPolicy.srv

```text
MotorInhibitPolicy policy
---
uint8 APPLIED=0
uint8 ALREADY_APPLIED=1
uint8 INVALID_POLICY=2
uint8 REVISION_CONFLICT=3
uint8 BUSY=4
uint8 INTERNAL_ERROR=5
bool success
uint8 result_code
uint64 active_revision
string message
```

### action/JointPlan.action

```text
# 关节空间规划 Action（简化版）
# Goal: 目标关节位置和速率
float64[14] target_positions
float64 speed_rate
---
# Result: 本次参考轨迹是否正常结束；真机到位另见 status.target_reached。
bool success
string message
PlanStatus status
---
PlanStatus status
```

### action/CartesianPlan.action

```text
# 笛卡尔空间规划 Action（简化版）
# Goal: 左右手目标位姿和速率
geometry_msgs/Pose left_target
geometry_msgs/Pose right_target
float64 speed_rate
---
# Result: 本次参考轨迹是否正常结束；真机到位另见 status.target_reached。
bool success
string message
PlanStatus status
---
PlanStatus status
```

### action/CartesianPlanOffset.action

```text
# 笛卡尔空间相对偏移规划 Action（简化版）
# Goal: 左右手相对偏移量和速率
float64[3] left_xyz_offset
float64[3] left_rpy_offset
float64[3] right_xyz_offset
float64[3] right_rpy_offset
float64 speed_rate
bool tcp_frame
---
# Result: 本次参考轨迹是否正常结束；真机到位另见 status.target_reached。
bool success
string message
PlanStatus status
---
PlanStatus status
```

## 6. pkg-config原文

```text
prefix=/opt/lumos
exec_prefix=${prefix}
libdir=${exec_prefix}/lib
includedir=${prefix}/include

Name: mos_sdk
Description: mos sdk package
Version: 0.0.1
Requires: mos_hal mos_log arm_controller chassis_controller gripper_controller eigen3 yaml-cpp remote_hal
Libs: -L${libdir} -lmos_sdk
Cflags: -I${includedir}
```

## 7. 安装与依赖追溯

- 公共头还依赖HAL、底盘库、remote_hal前置声明和Eigen等；完整二进制兼容需要冻结实际依赖、编译器/标准库及构建宏，不能只比较本附录。
- 原SDK安装/打包、配置和示例由JSON中的固定SHA及文件hash追溯。源码基线不替代实际安装产物及业务启动方式。
- `mos_sdk_msgs`与Python扩展`mos_sdk`保持不同包名，不能为统一命名引入Python导入遮蔽。
