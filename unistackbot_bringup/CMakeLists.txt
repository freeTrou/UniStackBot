cmake_minimum_required(VERSION 3.8)
project(unistackbot_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(unistackbot_common REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)   # 配方解析模块 (recipe_assembly; launch 与 deploy_assemble 同源消费)
find_package(rclcpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(unistackbot_statemachine REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(unistackbot_interface REQUIRED)
find_package(unistackbot_sim_control REQUIRED)   # 操作态通道契约头 (kPausedTopic)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# D2-P1: 配方→资源解析单一权威 (topology/profile 展开 + JS 推导; deploy_assemble 同源)
ament_python_install_package(${PROJECT_NAME})

# 编排层最小版 (0d, 2026-09-21): 非RT诊断汇聚 → /supervisor/alerts
install(DIRECTORY include/ DESTINATION include)

add_executable(supervisor_node src/supervisor_node.cpp)
target_compile_features(supervisor_node PUBLIC cxx_std_17)
target_link_libraries(supervisor_node unistackbot_common::unistackbot_common)
target_include_directories(supervisor_node PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/include
)
ament_target_dependencies(supervisor_node
  rclcpp diagnostic_msgs control_msgs unistackbot_statemachine sensor_msgs geometry_msgs unistackbot_interface
  unistackbot_sim_control
)
install(TARGETS supervisor_node
  DESTINATION lib/${PROJECT_NAME}
)

# 控制 demo 已独立成包 unistackbot_demo (2026-09-23): 三命令域演示程序 (末端/关节慢/关节满速)
# scripts/ 目录 2026-09-24 重开: 三链通用清场脚本 (起链前/收场后调用; gz 家族模式与
# unistackbot_gazebo 的 gz_clean.sh 镜像, 模式安全规则见脚本头)
install(PROGRAMS scripts/chain_clean.sh scripts/joint_states_gap_filler.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include)
ament_export_dependencies(control_msgs unistackbot_statemachine unistackbot_common unistackbot_interface unistackbot_sim_control)
ament_package()
