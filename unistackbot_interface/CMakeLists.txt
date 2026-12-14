cmake_minimum_required(VERSION 3.8)
project(unistackbot_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
	add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
# 算法域词汇引用 (2026-11-02 Redundancy/IkResult 迁 SDK 后): robot_command.hpp 的
# redundancy 字段类型住算法包; 方向 = 运行面引算法层 (controller 同款), 无环
# (algorithm 已零 interface 依赖)。硬件四子包零 ROS 链不引本包, 不受影响。
find_package(unistackbot_algorithm REQUIRED)
find_package(builtin_interfaces REQUIRED)

# 接口定义目录:
#   msg/   话题与服务字段定义 (rosidl 生成 C++/Python 类型)
#   srv/ + action/
# 纯 C++ 共享头 (非 rosidl) 放 include/unistackbot_interface/, 由 headers 目标导出
# mos_sdk_msgs 全量吸收 (2026-11-02 用户裁决: 吸收入本包, 后续融合为一仓)——外部 /sdk
# 调用方类型面 = 本包单一事实源; SetControlMode 为吸收版 (int8 常量与 mos 对齐)。
set(INTERFACE_FILES
	msg/CartesianControl.msg
	msg/JointCommand.msg
	msg/CartesianMotionStatus.msg
	msg/SystemAlert.msg
	msg/CollisionStatus.msg
	msg/MotorInhibitPolicy.msg
	msg/MotorStatus.msg
	msg/PlanStatus.msg
	msg/RobotStatus.msg
	msg/WheelTwist.msg
	msg/WrenchStatus.msg
	srv/SetControlMode.srv
	srv/EmergencyStop.srv
	srv/SetTcpOffset.srv
	srv/LookupTransform.srv
	srv/TransformPose.srv
	srv/LookupCurrentTransform.srv
	srv/TransformCurrentPose.srv
	srv/SetMotorInhibitPolicy.srv
	srv/GetMotorInhibitPolicy.srv
	action/JointPlan.action
	action/CartesianPlan.action
	action/CartesianPlanOffset.action
	# D3-PAR 宿主内部 IDL (自 robot_control_interfaces 合并, 单一事实源)
	msg/ControlIdentity.msg
	msg/EndEffectorTarget.msg
	msg/EndEffectorOffset.msg
	msg/InterfaceReference.msg
	msg/Command.msg
	msg/PlanFinalState.msg
	msg/ControlState.msg
	srv/SubmitCommand.srv
	srv/CommandReceipt.srv
	srv/Recover.srv
)
if(INTERFACE_FILES)
	rosidl_generate_interfaces(${PROJECT_NAME} ${INTERFACE_FILES}
		DEPENDENCIES std_msgs geometry_msgs action_msgs builtin_interfaces
	)
	ament_export_dependencies(rosidl_default_runtime action_msgs)
endif()

# rosidl exports its own generated include root. Export handwritten headers
# as a target too so target-based consumers receive both include roots.
add_library(headers INTERFACE)
target_include_directories(headers INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
install(TARGETS headers EXPORT export_headers)
ament_export_targets(export_headers)

install(DIRECTORY include/
	DESTINATION include
)
# 契约头对消费方可见 (rosidl 生成头由 rosidl 管道导出, 纯 C++ 头需显式导出)
ament_export_include_directories(include)
ament_export_dependencies(rclcpp std_srvs std_msgs geometry_msgs unistackbot_algorithm)

if(BUILD_TESTING)
	find_package(ament_lint_auto REQUIRED)
	ament_lint_auto_find_test_dependencies()
endif()

ament_package()
