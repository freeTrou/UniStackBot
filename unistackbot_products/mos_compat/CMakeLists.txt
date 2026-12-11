cmake_minimum_required(VERSION 3.8)
project(mos_compat)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
	add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(controller_manager REQUIRED)
find_package(robot_state_publisher REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(unistackbot_sim_control REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(unistackbot_interface REQUIRED)

# MosCompat 门面节点 (Phase 2, 2026-10-30):
# /sdk/arm/joint_servo_cmd → /js_arms/command (JointCommand CSP)
# /sdk/arm/left+right_cartesian_servo_cmd → /whole_body_controller/command (PoseArray)
# /sdk/set_control_mode → controller switch (js↔whole_body)
add_executable(mos_compat_node src/mos_compat_node.cpp)
target_compile_features(mos_compat_node PUBLIC cxx_std_17)
target_include_directories(mos_compat_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(mos_compat_node
	rclcpp sensor_msgs geometry_msgs std_msgs std_srvs tf2_ros tf2_geometry_msgs controller_manager_msgs unistackbot_interface
)
add_executable(machine_main src/machine_main.cpp)
target_compile_features(machine_main PUBLIC cxx_std_17)
target_include_directories(machine_main PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/include
	${CMAKE_CURRENT_SOURCE_DIR}/../../unistackbot_bringup/include
	${CMAKE_CURRENT_SOURCE_DIR}/../../unistackbot_common
	${CMAKE_CURRENT_SOURCE_DIR}/../../unistackbot_interface/include
)
ament_target_dependencies(machine_main
	rclcpp controller_manager robot_state_publisher controller_manager_msgs ament_index_cpp unistackbot_interface
	tf2_ros tf2_geometry_msgs sensor_msgs geometry_msgs std_msgs std_srvs unistackbot_sim_control realtime_tools
)
install(TARGETS mos_compat_node machine_main
	DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(PROGRAMS scripts/d3_chain_start.sh scripts/m1_e2e_verify.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
	find_package(ament_lint_auto REQUIRED)
	ament_lint_auto_find_test_dependencies()
endif()

ament_package()
