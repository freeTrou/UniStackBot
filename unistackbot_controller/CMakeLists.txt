cmake_minimum_required(VERSION 3.8)
project(unistackbot_controller)

# colcon 不传 BUILD_TYPE 时默认无优化 (-O0), 求解器热路径不可接受 (IK 迭代成本
# 实测差数倍)。RelWithDebInfo = -O2 -g, 与测试脚本 (g++ -O2) 同档。
if(NOT CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(unistackbot_common REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(controller_interface REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(pluginlib REQUIRED)
# Ubuntu libtinyxml2-dev 不带 CMake config; tinyxml2_vendor 提供 Find 模块
list(APPEND CMAKE_MODULE_PATH /opt/ros/humble/share/tinyxml2_vendor/cmake/Modules)
find_package(TinyXML2 REQUIRED)
find_package(urdf REQUIRED)
find_package(urdfdom REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(unistackbot_interface REQUIRED)
find_package(unistackbot_algorithm REQUIRED)
# D3-PAR 宿主内部 IDL 并入 unistackbot_interface (单一事实源, robot_control_interfaces 已删)
find_package(control_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(visualization_msgs REQUIRED)

# 算法库 (urdf_fk/dls_ik) 已拆至 unistackbot_algorithm (2026-09-17);
# 本包 = 控制器集成包: 每控制器一个自包含文件夹 + tools/ 工具归拢。


# 笛卡尔流式运动控制器 (P1.5): IK 算法上环的宿主
add_library(cartesian_motion_controller SHARED
  cartesian_motion_controller/cartesian_motion_controller.cpp
)
target_compile_features(cartesian_motion_controller PUBLIC cxx_std_17)
target_include_directories(cartesian_motion_controller PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
ament_target_dependencies(cartesian_motion_controller
  rclcpp controller_interface realtime_tools pluginlib ament_index_cpp
  geometry_msgs unistackbot_interface unistackbot_algorithm
)
target_link_libraries(cartesian_motion_controller unistackbot_common::ruckig ${TINYXML2_LIBRARY})
# 类目名 = 基类包名 controller_interface (实测: ros2_control 文档写法在本 Humble
# 不生效; sim_control 用 hardware_interface 同构可证)
pluginlib_export_plugin_description_file(controller_interface
  cartesian_motion_controller/cartesian_motion_controller.xml
)
pluginlib_export_plugin_description_file(controller_interface
  joint_stream_controller/joint_stream_controller.xml
)
# 注意: 该宏每次调用只注册一个 xml (多参数被静默忽略 —— 2026-09-21 实测踩坑)
pluginlib_export_plugin_description_file(controller_interface
  ee_state_broadcaster/ee_state_broadcaster.xml
)
pluginlib_export_plugin_description_file(controller_interface
  base_velocity_controller/base_velocity_controller.xml
)
pluginlib_export_plugin_description_file(controller_interface
  whole_body_controller/whole_body_controller.xml
)
# pluginlib xml 也须安装 (类目索引按 share/<pkg>/<dir>/<xml> 查找, JS/CM 同款)
install(FILES base_velocity_controller/base_velocity_controller.xml
  DESTINATION share/${PROJECT_NAME}/base_velocity_controller
)
# OTG 门已退役 (2026-09-24 实做删除): §16.6 语义统一后其架构 (回调 IK + RT 环
# OtgStream 输出级) 并入 CM, 即 CM 本身; 决策记录见设计文档 §16.4/§16.6

# 关节级 topic 流式控制器 (取代 JTC action 层, 2026-09-18 裁决)
add_library(joint_stream_controller SHARED
  joint_stream_controller/joint_stream_controller.cpp
)
target_compile_features(joint_stream_controller PUBLIC cxx_std_17)
target_include_directories(joint_stream_controller PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
ament_target_dependencies(joint_stream_controller
  rclcpp controller_interface realtime_tools pluginlib ament_index_cpp
  geometry_msgs unistackbot_interface
)
target_link_libraries(joint_stream_controller unistackbot_common::ruckig ${TINYXML2_LIBRARY})

# WholeBodyController —— 双臂全身解算壳 (Phase 1, 2026-10-30): worker 域 + WholeBodySolver 插件位
add_library(whole_body_controller SHARED
  whole_body_controller/whole_body_controller.cpp
)
target_compile_features(whole_body_controller PUBLIC cxx_std_17)
target_include_directories(whole_body_controller PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
ament_target_dependencies(whole_body_controller
  rclcpp controller_interface realtime_tools pluginlib ament_index_cpp
  geometry_msgs unistackbot_algorithm
)
target_link_libraries(whole_body_controller unistackbot_common::unistackbot_common ${TINYXML2_LIBRARY})   # algorithm 经 ament_target_dependencies 传导 (CM 同款)

# EE 位姿独立反馈流 (仿真测试方案批次2, 2026-09-21): 只读控制器, 与 JS/CM 共存
add_library(ee_state_broadcaster SHARED
  ee_state_broadcaster/ee_state_broadcaster.cpp
)
target_compile_features(ee_state_broadcaster PUBLIC cxx_std_17)
target_include_directories(ee_state_broadcaster PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
ament_target_dependencies(ee_state_broadcaster
  rclcpp controller_interface realtime_tools pluginlib
  geometry_msgs unistackbot_interface unistackbot_algorithm
)
target_link_libraries(ee_state_broadcaster unistackbot_common::unistackbot_common ${TINYXML2_LIBRARY})

# 底盘速度域控制器 (2026-10-15 底盘域 A4): /cmd_vel→整形→BaseKinematics→执行通道;
# odom 积分+/tf 发布; 断流超时→零速 (与臂域保持相反的安全语义)
add_library(base_velocity_controller SHARED
  base_velocity_controller/base_velocity_controller.cpp
)
target_compile_features(base_velocity_controller PUBLIC cxx_std_17)
target_link_libraries(base_velocity_controller unistackbot_common::ruckig)
target_include_directories(base_velocity_controller PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
ament_target_dependencies(base_velocity_controller
  rclcpp controller_interface realtime_tools pluginlib
  geometry_msgs nav_msgs tf2_msgs unistackbot_interface unistackbot_algorithm
)
install(TARGETS ee_state_broadcaster
  DESTINATION lib
)
install(FILES ee_state_broadcaster/ee_state_broadcaster.xml
  DESTINATION share/${PROJECT_NAME}/ee_state_broadcaster
)

# 关节状态广播 (2026-10-20): name 序 = URDF 声明序契约, 取代官方 JSB 三链位置
# (官方默认模式输出序 = ResourceManager 无序容器遍历序, mcap 实锤乱序, 训练数据
#  按位置切数组错位)。库名 uni_ 前缀避让官方 libjoint_state_broadcaster.so
add_library(uni_joint_state_broadcaster SHARED
  uni_joint_state_broadcaster/uni_joint_state_broadcaster.cpp
)
target_compile_features(uni_joint_state_broadcaster PUBLIC cxx_std_17)
target_include_directories(uni_joint_state_broadcaster PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
ament_target_dependencies(uni_joint_state_broadcaster
  rclcpp controller_interface realtime_tools pluginlib sensor_msgs control_msgs unistackbot_interface
)
target_link_libraries(uni_joint_state_broadcaster unistackbot_common::unistackbot_common ${TINYXML2_LIBRARY})
pluginlib_export_plugin_description_file(controller_interface
  uni_joint_state_broadcaster/uni_joint_state_broadcaster.xml
)
install(TARGETS uni_joint_state_broadcaster
  DESTINATION lib
)
install(FILES uni_joint_state_broadcaster/uni_joint_state_broadcaster.xml
  DESTINATION share/${PROJECT_NAME}/uni_joint_state_broadcaster
)

# ── AlgorithmHost —— 通用算法运行宿主 (D3-PAR-A; 终端A归属) ──
# The core consumes only the standalone contract and common headers.
find_package(unistackbot_algorithm_contract REQUIRED)
find_package(Threads REQUIRED)
add_library(unistackbot_algorithm_runtime STATIC runtime/runtime_context.cpp)
set_target_properties(unistackbot_algorithm_runtime PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(unistackbot_algorithm_runtime PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<INSTALL_INTERFACE:include/unistackbot_controller>)
target_link_libraries(unistackbot_algorithm_runtime PUBLIC
  unistackbot_common::unistackbot_common unistackbot_algorithm::contract Threads::Threads)
install(TARGETS unistackbot_algorithm_runtime EXPORT unistackbot_algorithm_runtimeTargets
  ARCHIVE DESTINATION lib)
install(EXPORT unistackbot_algorithm_runtimeTargets NAMESPACE unistackbot_controller::
  DESTINATION lib/cmake/unistackbot_algorithm_runtime)
install(FILES cmake/unistackbot_algorithm_runtimeConfig.cmake
  DESTINATION lib/cmake/unistackbot_algorithm_runtime)
install(FILES runtime/runtime_context.hpp runtime/slot_arena.hpp
  DESTINATION include/unistackbot_controller/runtime)

find_package(yaml-cpp REQUIRED)
add_executable(qualify_algorithm_plugin tools/qualify_algorithm_plugin.cpp)
target_compile_features(qualify_algorithm_plugin PRIVATE cxx_std_17)
target_link_libraries(qualify_algorithm_plugin unistackbot_algorithm_runtime yaml-cpp)
ament_target_dependencies(qualify_algorithm_plugin pluginlib ament_index_cpp)
install(TARGETS qualify_algorithm_plugin DESTINATION lib/${PROJECT_NAME})

add_library(algorithm_host SHARED
  algorithm_host/algorithm_host_controller.cpp
  runtime/plugin_loader.cpp
)
target_compile_features(algorithm_host PUBLIC cxx_std_17)
target_link_libraries(algorithm_host unistackbot_algorithm_runtime unistackbot_common::unistackbot_common)
target_include_directories(algorithm_host PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
ament_target_dependencies(algorithm_host
  std_msgs std_srvs
  rclcpp controller_interface realtime_tools pluginlib ament_index_cpp
  geometry_msgs unistackbot_algorithm unistackbot_interface
)
pluginlib_export_plugin_description_file(controller_interface
  algorithm_host/algorithm_host.xml
)
install(TARGETS algorithm_host
  DESTINATION lib
)
install(FILES algorithm_host/algorithm_host.xml
  DESTINATION share/${PROJECT_NAME}/algorithm_host
)

# FK 命令行工具 (调试 + TF 对拍)
option(BUILD_DEBUG_TOOLS "构建 FK 和交互式 IK 调试工具" OFF)
if(BUILD_DEBUG_TOOLS)
add_executable(fk_tool tools/fk_tool.cpp)
target_compile_features(fk_tool PUBLIC cxx_std_17)
ament_target_dependencies(fk_tool rclcpp unistackbot_algorithm)

# IK 交互演示节点 (RViz 6D 拖动标记)
add_executable(ik_demo_node tools/ik_demo_node.cpp)
target_compile_features(ik_demo_node PUBLIC cxx_std_17)
target_link_libraries(ik_demo_node unistackbot_common::unistackbot_common)
ament_target_dependencies(ik_demo_node rclcpp unistackbot_interface interactive_markers visualization_msgs geometry_msgs)

install(TARGETS fk_tool ik_demo_node
  DESTINATION lib/${PROJECT_NAME}
)
endif()  # BUILD_DEBUG_TOOLS

# 主控制器 install（必须在 if 块外——被 if 包住 = BUILD_DEBUG_TOOLS=OFF 时不装!）
install(TARGETS cartesian_motion_controller joint_stream_controller base_velocity_controller whole_body_controller
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
# pluginlib 环境钩子按"包内相对路径"解析 xml —— 安装必须保持目录结构, 不能拍平
install(FILES cartesian_motion_controller/cartesian_motion_controller.xml
  DESTINATION share/${PROJECT_NAME}/cartesian_motion_controller
)
install(FILES joint_stream_controller/joint_stream_controller.xml
  DESTINATION share/${PROJECT_NAME}/joint_stream_controller
)
install(FILES whole_body_controller/whole_body_controller.xml
  DESTINATION share/${PROJECT_NAME}/whole_body_controller
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  add_subdirectory(algorithm_host/test)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_libraries(cartesian_motion_controller joint_stream_controller whole_body_controller)
ament_export_dependencies(unistackbot_common controller_interface unistackbot_algorithm)

ament_package()
