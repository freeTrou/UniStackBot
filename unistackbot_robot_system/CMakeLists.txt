cmake_minimum_required(VERSION 3.8)
project(unistackbot_robot_system)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
	add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(unistackbot_common REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(unistackbot_protocol REQUIRED)
find_package(unistackbot_statemachine REQUIRED)
find_package(unistackbot_bus REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(unistackbot_udp_board REQUIRED)
find_package(unistackbot_serial REQUIRED)
find_package(unistackbot_canfd REQUIRED)

# RobotSystem = 通用总线 SystemInterface 适配器 (组合根, 2026-11-02):
# "全工程唯一碰 ROS 的总线路径"的单数实现——一条代码服务所有 MasterBase 总线,
# 总线差异住配置(URDF)与总线包; registerKnownBuses 组合根注册表(加总线=加一行)。
add_library(${PROJECT_NAME} SHARED src/robot_system.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
	# D3-B 修: 源树路径须裹 BUILD_INTERFACE (EXPORT 目标含源树前缀路径 → CMake
	# generate 期拒 "prefixed in the source directory"; 本批首次独立前缀构建实锤)
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	$<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}
	hardware_interface pluginlib rclcpp rclcpp_lifecycle
	unistackbot_protocol unistackbot_statemachine unistackbot_bus unistackbot_udp_board
)
# 工厂注册符号 (老式 ament 包无导出目标: 经 LIBRARIES/LIBRARY_DIRS 变量取路径)
target_link_libraries(${PROJECT_NAME} unistackbot_common::unistackbot_common ${unistackbot_udp_board_LIBRARIES}
	unistackbot_serial::unistackbot_serial unistackbot_canfd::unistackbot_canfd yaml-cpp)
target_link_directories(${PROJECT_NAME} PRIVATE ${unistackbot_udp_board_LIBRARY_DIRS})

install(TARGETS ${PROJECT_NAME}
	EXPORT export_${PROJECT_NAME}
	ARCHIVE DESTINATION lib LIBRARY DESTINATION lib
)
# 正式导出面 (find_package 消费; 离线 write() 边界测试同源链接, D2-P1)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_libraries(${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
pluginlib_export_plugin_description_file(hardware_interface robot_system.xml)
install(FILES robot_system.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
	add_executable(test_bus_registry test/test_bus_registry.cpp)
	target_link_libraries(test_bus_registry ${PROJECT_NAME})
	add_test(NAME bus_registry COMMAND test_bus_registry)
	add_executable(test_robot_system_multichannel test/test_robot_system_multichannel.cpp)
	target_compile_options(test_robot_system_multichannel PRIVATE -UNDEBUG)
	target_link_libraries(test_robot_system_multichannel ${PROJECT_NAME})
	add_test(NAME robot_system_multichannel COMMAND test_robot_system_multichannel)
	find_package(ament_lint_auto REQUIRED)
	ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(unistackbot_common unistackbot_udp_board unistackbot_serial unistackbot_canfd)
ament_package()
