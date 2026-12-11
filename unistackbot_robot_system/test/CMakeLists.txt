# D2-P1 write() 边界离线测试 — 独立构建入口 (不入 colcon):
#   bash test/run_write_gate_test.sh
# 链接正式导出 target (unistackbot_robot_system::unistackbot_robot_system);
# 总线名 p1_stub 由测试 main 注册捕获桩 (无网络/无总线参与)。
cmake_minimum_required(VERSION 3.8)
project(p1_write_gate_test LANGUAGES CXX)

find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(unistackbot_protocol REQUIRED)
find_package(unistackbot_statemachine REQUIRED)
find_package(unistackbot_bus REQUIRED)
find_package(unistackbot_udp_board REQUIRED)
find_package(unistackbot_robot_system REQUIRED)

add_executable(write_gate_test write_gate_test.cpp)
target_compile_features(write_gate_test PUBLIC cxx_std_17)
target_compile_options(write_gate_test PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(write_gate_test PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/../include
	${CMAKE_CURRENT_SOURCE_DIR}/../../unistackbot_common
)
ament_target_dependencies(write_gate_test
	hardware_interface pluginlib rclcpp rclcpp_lifecycle
	unistackbot_protocol unistackbot_statemachine unistackbot_bus unistackbot_udp_board
)
target_link_libraries(write_gate_test unistackbot_robot_system::unistackbot_robot_system)
