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

find_package(unistackbot_algorithm REQUIRED)
find_package(pluginlib REQUIRED)
find_package(urdf REQUIRED)
find_package(urdfdom REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(Eigen3 REQUIRED)
set(SDK_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../unistackbot_algorithm)
set(COMMON_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../unistackbot_common)

# ---- WholeBody 插件库 ----
add_library(mos_whole_body_solvers SHARED
	plugins/mos_whole_body_plugins.cpp
	plugins/whole_body/upper_body_hqp_mos_compile.cpp   # 编译哨兵: 主模板进常规构建防烂
)
target_compile_features(mos_whole_body_solvers PUBLIC cxx_std_17)
target_include_directories(mos_whole_body_solvers PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/plugins
	${SDK_INCLUDE_DIR}
	${SDK_INCLUDE_DIR}/whole_body

	${COMMON_INCLUDE_DIR}
)
ament_target_dependencies(mos_whole_body_solvers
	pluginlib urdf urdfdom orocos_kdl kdl_parser
)
target_link_libraries(mos_whole_body_solvers
	unistackbot_algorithm::unistackbot_algorithm
	Eigen3::Eigen
)
# ── 仓库组合: mos WBC 重宿主 (2026-11-03) ──
# arm_controller 库 + 头文件住 MOS_DEPS (source ~/.mos-compat-deps/env.sh 的产物目录);
# 编译需要 arm_controller 真头 (src/arm_controller 仓库 clone 在工作区)。纯仓内编译
# (无 MOS_DEPS) 时此块静默跳过——dualarm_dls 占位仍可用, 主仓不依赖外部环境。
set(MOS_DEPS "$ENV{MOS_DEPS}" CACHE PATH "mos 组合依赖产物目录 (~/.mos-compat-deps)")
set(ARM_CTRL_SRC "${CMAKE_CURRENT_SOURCE_DIR}/../../../arm_controller" CACHE PATH "arm_controller 仓库 (src/ 下与主仓并列)")
# ── D1 T3 (2026-11-04): 同源依赖绑定 ──
# MOS_ARM_PREFIX 设置时, 头/库/配置全部取自该**同一安装前缀** (正确候选 a246228+补丁
# 的可复现构建, 如 /home/work/s1a_verify/ac_install_repro——BuildID 可对账)。
# 不再"工作区取头 (20eba4e) + 旧 ac_install 取库"混用——那是新头配旧库的来源断裂。
# 未设置时退回旧路径组合 (隔离回归链用途, 保留至 D3 替换)。
option(UNISTACKBOT_ALLOW_LEGACY_SOURCES "允许旧 20eba4e 头+旧 ac_install 库的来源分裂组合 (仅隔离回归链)" OFF)
set(MOS_ARM_PREFIX "" CACHE PATH "同源 arm 安装前缀 (a246228 候选; 头/库/配置一体)")
if(MOS_ARM_PREFIX)
	set(_arm_assets "${MOS_ARM_PREFIX}/config/arm_controller/mos_p20.yaml")
	if(EXISTS ${MOS_ARM_PREFIX}/lib/libarm_controller.so AND EXISTS ${MOS_ARM_PREFIX}/include/arm_controller/wbc_controller/wbc_solver.h)
		# D1-R3 (Q3): 配套配置成套检查——yaml/collision 缺件不冒充已装载
		foreach(_asset mos_p20.yaml mos_p20_collision.yaml)
			if(NOT EXISTS "${MOS_ARM_PREFIX}/config/arm_controller/${_asset}")
				message(FATAL_ERROR "MOS_ARM_PREFIX 缺配套资产 config/arm_controller/${_asset} (来源清单登记项; Q3)")
			endif()
		endforeach()
		message(STATUS "mos WBC 同源组合: 前缀 ${MOS_ARM_PREFIX} (头/库/配置一体, 资产核验过)")
		target_include_directories(mos_whole_body_solvers PRIVATE ${MOS_ARM_PREFIX}/include)
		target_link_directories(mos_whole_body_solvers PRIVATE
			${MOS_ARM_PREFIX}/lib
			${MOS_DEPS}/pino_install/lib
			${MOS_DEPS}/qp_install/lib
			${MOS_DEPS}/ml_install/lib
			${MOS_DEPS}/ruckig_lib/lib
		)
		target_link_libraries(mos_whole_body_solvers arm_controller pinocchio_default pinocchio_parsers mos_log ruckig qpOASES)
		target_compile_definitions(mos_whole_body_solvers PRIVATE UNISTACKBOT_HAS_MOS_WBC=1)
	else()
		message(FATAL_ERROR "MOS_ARM_PREFIX=${MOS_ARM_PREFIX} 缺 lib/libarm_controller.so 或 include 头——拒绝配置 (不允许空注册库冒充已装载, 执行单 T3)")
	endif()
elseif(UNISTACKBOT_ALLOW_LEGACY_SOURCES AND EXISTS ${MOS_DEPS}/ac_install/lib/libarm_controller.so AND EXISTS ${ARM_CTRL_SRC}/include/arm_controller/wbc_controller/wbc_solver.h)
	# D1-R3 (Q3): 旧回退**显式门控**——UNISTACKBOT_ALLOW_LEGACY_SOURCES=ON 才启用
	# (隔离回归链专用配方; 默认 OFF = 来源分裂配置直接拒绝, 不静默降级)
	message(STATUS "mos WBC 旧组合模式 (显式隔离配方; 头 ${ARM_CTRL_SRC} / 库 ${MOS_DEPS}/ac_install): 链接 ${MOS_DEPS}/ac_install/lib/libarm_controller.so")
	target_include_directories(mos_whole_body_solvers PRIVATE ${ARM_CTRL_SRC}/include)
	target_link_directories(mos_whole_body_solvers PRIVATE
		${MOS_DEPS}/ac_install/lib
		${MOS_DEPS}/pino_install/lib
		${MOS_DEPS}/qp_install/lib
		${MOS_DEPS}/ml_install/lib
		${MOS_DEPS}/ruckig_lib/lib
	)
	target_link_libraries(mos_whole_body_solvers arm_controller pinocchio_default pinocchio_parsers mos_log ruckig qpOASES)
	target_compile_definitions(mos_whole_body_solvers PRIVATE UNISTACKBOT_HAS_MOS_WBC=1)
else()
	message(STATUS "mos WBC 组合模式: MOS_DEPS 或 arm_controller 源码不在, upper_body_hqp 用 vendor 头编译哨兵")
endif()
install(TARGETS mos_whole_body_solvers
	ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin
)
pluginlib_export_plugin_description_file(unistackbot_algorithm plugins/mos_whole_body_plugins.xml)

# ---- Chassis 插件库 (接缝 A, 2026-11-03): ChassisSolver 契约的 mos 重宿主 ----
add_library(mos_chassis_solvers SHARED
	plugins/four_ws_mos_plugins.cpp
)
target_compile_features(mos_chassis_solvers PUBLIC cxx_std_17)
target_include_directories(mos_chassis_solvers PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/plugins
	${SDK_INCLUDE_DIR}
)
ament_target_dependencies(mos_chassis_solvers
	pluginlib
)
find_package(yaml-cpp REQUIRED)   # 非 ament 包 (经典 find_package; mos vendor 配置装载)
target_link_libraries(mos_chassis_solvers
	unistackbot_algorithm::unistackbot_algorithm
	${YAML_CPP_LIBRARIES}
)
target_include_directories(mos_chassis_solvers PRIVATE ${YAML_CPP_INCLUDE_DIRS})
# ── 仓库组合: mos chassis_controller 重宿主 (2026-11-03, 接缝 A) ──
# 库住 MOS_DEPS/cc_install, 头文件 clone 仓自带; 纯仓内编译此块静默跳过 (空注册库)。
set(CHASSIS_CTRL_SRC "${CMAKE_CURRENT_SOURCE_DIR}/../../../chassis_controller" CACHE PATH "chassis_controller 仓库 (src/ 下与主仓并列)")
# D1 T3 同源绑定: MOS_CHASSIS_PREFIX 设置时头/库一体 (f4c29ed 基点正确, 现装即同源)
set(MOS_CHASSIS_PREFIX "" CACHE PATH "同源 chassis 安装前缀 (f4c29ed; 头/库一体)")
if(MOS_CHASSIS_PREFIX)
	if(EXISTS ${MOS_CHASSIS_PREFIX}/lib/libchassis_controller.so AND EXISTS ${MOS_CHASSIS_PREFIX}/include/chassis_controller/four_wheel_steering_controller.h)
		message(STATUS "mos chassis 同源组合: 前缀 ${MOS_CHASSIS_PREFIX}")
		target_include_directories(mos_chassis_solvers PRIVATE ${MOS_CHASSIS_PREFIX}/include)
		target_link_directories(mos_chassis_solvers PRIVATE
			${MOS_CHASSIS_PREFIX}/lib
			${MOS_DEPS}/ml_install/lib
		)
		target_link_libraries(mos_chassis_solvers chassis_controller mos_log)
		target_compile_definitions(mos_chassis_solvers PRIVATE UNISTACKBOT_HAS_MOS_CHASSIS=1)
	else()
		message(FATAL_ERROR "MOS_CHASSIS_PREFIX=${MOS_CHASSIS_PREFIX} 缺 lib/头——拒绝配置 (执行单 T3)")
	endif()
elseif(UNISTACKBOT_ALLOW_LEGACY_SOURCES AND EXISTS ${MOS_DEPS}/cc_install/lib/libchassis_controller.so AND EXISTS ${CHASSIS_CTRL_SRC}/include/chassis_controller/four_wheel_steering_controller.h)
	message(STATUS "mos chassis 旧组合模式 (显式隔离配方): 链接 ${MOS_DEPS}/cc_install/lib/libchassis_controller.so")
	target_include_directories(mos_chassis_solvers PRIVATE ${CHASSIS_CTRL_SRC}/include)
	target_link_directories(mos_chassis_solvers PRIVATE
		${MOS_DEPS}/cc_install/lib
		${MOS_DEPS}/ml_install/lib
	)
	target_link_libraries(mos_chassis_solvers chassis_controller mos_log)
	target_compile_definitions(mos_chassis_solvers PRIVATE UNISTACKBOT_HAS_MOS_CHASSIS=1)
else()
	message(STATUS "mos chassis 组合模式: MOS_DEPS 或 chassis_controller 源码不在, four_ws_mos 为空注册库")
endif()
install(TARGETS mos_chassis_solvers
	ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin
)
pluginlib_export_plugin_description_file(unistackbot_algorithm plugins/mos_chassis_plugins.xml)

# ── 仓库组合: mos arm_controller ControlAlgorithm 五方法重宿主 (D3-A1) ──
# 同源绑定 = MOS_ARM_PREFIX (分支 unistackbot-a246228 安装前缀, 头/库/配置一体);
# 未设置时空注册库 (不冒充已装载, 执行单 T3 纪律)。
add_library(mos_control_solvers SHARED
	plugins/mos_arm_plugins.cpp
)
target_compile_features(mos_control_solvers PUBLIC cxx_std_17)
target_include_directories(mos_control_solvers PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/plugins
	${CMAKE_CURRENT_SOURCE_DIR}/../../unistackbot_common
)
ament_target_dependencies(mos_control_solvers unistackbot_algorithm pluginlib)
if(MOS_ARM_PREFIX)
	if(EXISTS ${MOS_ARM_PREFIX}/lib/librobot_control_adapter.so AND
		EXISTS ${MOS_ARM_PREFIX}/include/adapters/robot_control/arm_controller_adapter.hpp)
		message(STATUS "mos arm ControlAlgorithm 同源组合: 前缀 ${MOS_ARM_PREFIX} (适配归仓产物)")
		target_include_directories(mos_control_solvers PRIVATE ${MOS_ARM_PREFIX}/include)
		target_link_directories(mos_control_solvers PRIVATE
			${MOS_ARM_PREFIX}/lib
			${MOS_DEPS}/pino_install/lib
			${MOS_DEPS}/qp_install/lib
			${MOS_DEPS}/ml_install/lib
			${MOS_DEPS}/ruckig_lib/lib
		)
		target_link_libraries(mos_control_solvers robot_control_adapter arm_controller pinocchio_default pinocchio_parsers mos_log ruckig qpOASES)
		target_compile_definitions(mos_control_solvers PRIVATE UNISTACKBOT_HAS_MOS_ARM=1)
	else()
		message(FATAL_ERROR "MOS_ARM_PREFIX=${MOS_ARM_PREFIX} 缺 robot_control_adapter 适配产物 (lib+头)——适配须先在本仓 RC_BUILD_ADAPTER=ON 构建安装")
	endif()
else()
	message(STATUS "mos arm 组合模式: MOS_ARM_PREFIX 未设, mos_control_solvers 为空注册库")
endif()
install(TARGETS mos_control_solvers
	ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin
)
pluginlib_export_plugin_description_file(unistackbot_algorithm plugins/mos_arm_plugins.xml)

ament_package()
