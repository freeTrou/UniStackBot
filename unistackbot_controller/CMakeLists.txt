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
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(controller_interface REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(pluginlib REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(unistackbot_interface REQUIRED)
find_package(unistackbot_algorithm REQUIRED)

# Read-only end-effector pose from the algorithm package's FK library.
add_library(ee_state_broadcaster SHARED
  ee_state_broadcaster/ee_state_broadcaster.cpp
)
target_compile_features(ee_state_broadcaster PUBLIC cxx_std_17)
target_include_directories(ee_state_broadcaster PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
ament_target_dependencies(ee_state_broadcaster
  rclcpp controller_interface realtime_tools pluginlib
  geometry_msgs unistackbot_algorithm
)
target_link_libraries(ee_state_broadcaster unistackbot_common::unistackbot_common)

pluginlib_export_plugin_description_file(controller_interface
  ee_state_broadcaster/ee_state_broadcaster.xml
)
install(TARGETS ee_state_broadcaster DESTINATION lib)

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

add_library(unified_controller SHARED
  unified_controller/unified_controller.cpp
  runtime/plugin_loader.cpp
)
target_compile_features(unified_controller PUBLIC cxx_std_17)
target_link_libraries(unified_controller unistackbot_algorithm_runtime unistackbot_common::unistackbot_common)
target_include_directories(unified_controller PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
ament_target_dependencies(unified_controller
  std_msgs std_srvs
  rclcpp controller_interface realtime_tools pluginlib
  unistackbot_algorithm unistackbot_interface
)
pluginlib_export_plugin_description_file(controller_interface
  unified_controller/unified_controller.xml
)
install(TARGETS unified_controller
  DESTINATION lib
)
# FK 命令行工具 (调试 + TF 对拍)
option(BUILD_DEBUG_TOOLS "构建 FK 和交互式 IK 调试工具" OFF)
if(BUILD_DEBUG_TOOLS)
  find_package(interactive_markers REQUIRED)
  find_package(visualization_msgs REQUIRED)
  find_package(rcl_interfaces REQUIRED)
  add_executable(fk_tool tools/fk_tool.cpp)
  target_compile_features(fk_tool PUBLIC cxx_std_17)
  ament_target_dependencies(fk_tool rclcpp rcl_interfaces unistackbot_algorithm)

  # IK 交互演示节点 (RViz 6D 拖动标记)
  add_executable(ik_demo_node tools/ik_demo_node.cpp)
  target_compile_features(ik_demo_node PUBLIC cxx_std_17)
  target_link_libraries(ik_demo_node unistackbot_common::unistackbot_common)
  ament_target_dependencies(ik_demo_node rclcpp interactive_markers visualization_msgs geometry_msgs)

  install(TARGETS fk_tool ik_demo_node
    DESTINATION lib/${PROJECT_NAME}
  )
endif()  # BUILD_DEBUG_TOOLS

if(BUILD_TESTING)
  add_subdirectory(unified_controller/test)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
