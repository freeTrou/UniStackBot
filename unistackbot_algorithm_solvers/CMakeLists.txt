cmake_minimum_required(VERSION 3.8)
project(unistackbot_algorithm_solvers)

if(NOT CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
	add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(unistackbot_algorithm REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(urdf REQUIRED)
find_package(urdfdom REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pluginlib REQUIRED)

# 显式 include 路径 (same workspace monorepo)
set(SDK_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../unistackbot_algorithm)
set(COMMON_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../unistackbot_common)

# IK 源文件 (含 IKFast 生成物, 直接编进插件库)
set(IK_SOURCES
	analytic_piper/analytic_piper.cpp
	analytic_piper/piper_ikfast.cpp
	analytic_stationlite/analytic_stationlite.cpp
	analytic_stationlite/analytic_stationlite_ikfast.cpp
)
set_source_files_properties(analytic_piper/piper_ikfast.cpp analytic_stationlite/analytic_stationlite_ikfast.cpp PROPERTIES
	COMPILE_OPTIONS "-Wno-ignored-qualifiers;-Wno-pedantic;-Wno-unused-parameter;-DIKFAST_CLIBRARY;-DIKFAST_NO_MAIN")
set_source_files_properties(analytic_piper/piper_ikfast.cpp PROPERTIES COMPILE_DEFINITIONS "IKFAST_NAMESPACE=piper_ikfast")
set_source_files_properties(analytic_stationlite/analytic_stationlite_ikfast.cpp PROPERTIES COMPILE_DEFINITIONS "IKFAST_NAMESPACE=stationlite_ikfast")

option(UNISTACKBOT_BUILD_TRAC_IK "TRAC-IK (rclcpp+nlopt)" ON)

# ---- IK 插件库 (源文件直接编入, 单 .so) ----
add_library(ik_solvers SHARED
	ik_plugins/ik_plugins.cpp
	${IK_SOURCES}
	base_kinematics/base_kinematics.cpp
	base_kinematics/n_steer_kinematics.cpp
)
target_compile_features(ik_solvers PUBLIC cxx_std_17)
target_include_directories(ik_solvers PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}
	${SDK_INCLUDE_DIR}

	${COMMON_INCLUDE_DIR}
)
ament_target_dependencies(ik_solvers
	pluginlib urdf urdfdom orocos_kdl kdl_parser
)
target_link_libraries(ik_solvers
	unistackbot_algorithm::unistackbot_algorithm
	Eigen3::Eigen
)

if(UNISTACKBOT_BUILD_TRAC_IK)
	find_package(rclcpp REQUIRED)
	find_library(NLOPT_LIB nlopt REQUIRED)

	add_library(unistackbot_trac_ik SHARED
		trac_ik_solver/trac_ik_solver.cpp
		trac_ik_solver/vendor/trac_ik/trac_ik.cpp
		trac_ik_solver/vendor/trac_ik/nlopt_ik.cpp
		trac_ik_solver/vendor/trac_ik/kdl_tl.cpp
	)
	set_source_files_properties(
		trac_ik_solver/vendor/trac_ik/trac_ik.cpp
		trac_ik_solver/vendor/trac_ik/nlopt_ik.cpp
		trac_ik_solver/vendor/trac_ik/kdl_tl.cpp
		PROPERTIES COMPILE_OPTIONS "-Wno-pedantic;-Wno-unused-parameter;-Wno-sign-compare")
	target_include_directories(unistackbot_trac_ik PUBLIC
		${CMAKE_CURRENT_SOURCE_DIR}
		${CMAKE_CURRENT_SOURCE_DIR}/trac_ik_solver/vendor
		${SDK_INCLUDE_DIR}
	)
	ament_target_dependencies(unistackbot_trac_ik
		rclcpp urdf urdfdom orocos_kdl kdl_parser
	)
	target_link_libraries(unistackbot_trac_ik
		${NLOPT_LIB} Eigen3::Eigen
		unistackbot_algorithm::unistackbot_algorithm
	)
	install(TARGETS unistackbot_trac_ik
		ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin
	)
	install(DIRECTORY trac_ik_solver DESTINATION include FILES_MATCHING PATTERN "*.hpp" PATTERN "*.h")
	target_sources(ik_solvers PRIVATE ik_plugins/ik_plugins_trac_ik.cpp)
	ament_target_dependencies(ik_solvers rclcpp)
	target_link_libraries(ik_solvers unistackbot_trac_ik)
	pluginlib_export_plugin_description_file(unistackbot_algorithm ik_plugins/ik_plugins_trac_ik.xml)
endif()

install(TARGETS ik_solvers
	ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin
)
pluginlib_export_plugin_description_file(unistackbot_algorithm ik_plugins/ik_plugins.xml)

# ---- WholeBody 插件库 ----
add_library(whole_body_solvers SHARED
	ik_plugins/whole_body_plugins.cpp
	whole_body/upper_body_hqp_mos_compile.cpp   # 编译哨兵: 主模板进常规构建防烂
)
target_compile_features(whole_body_solvers PUBLIC cxx_std_17)
target_include_directories(whole_body_solvers PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}
	${SDK_INCLUDE_DIR}
	${SDK_INCLUDE_DIR}/whole_body

	${COMMON_INCLUDE_DIR}
)
ament_target_dependencies(whole_body_solvers
	pluginlib urdf urdfdom orocos_kdl kdl_parser
)
target_link_libraries(whole_body_solvers
	unistackbot_algorithm::unistackbot_algorithm
	Eigen3::Eigen
)
# ── 仓库组合: mos WBC 重宿主 (2026-11-03) ──
# arm_controller 库 + 头文件住 MOS_DEPS (source ~/.mos-compat-deps/env.sh 的产物目录);
# 编译需要 arm_controller 真头 (src/arm_controller 仓库 clone 在工作区)。纯仓内编译
# (无 MOS_DEPS) 时此块静默跳过——dualarm_dls 占位仍可用, 主仓不依赖外部环境。
set(MOS_DEPS "$ENV{MOS_DEPS}" CACHE PATH "mos 组合依赖产物目录 (~/.mos-compat-deps)")
set(ARM_CTRL_SRC "${CMAKE_CURRENT_SOURCE_DIR}/../../arm_controller" CACHE PATH "arm_controller 仓库 (src/ 下与主仓并列)")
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
		target_include_directories(whole_body_solvers PRIVATE ${MOS_ARM_PREFIX}/include)
		target_link_directories(whole_body_solvers PRIVATE
			${MOS_ARM_PREFIX}/lib
			${MOS_DEPS}/pino_install/lib
			${MOS_DEPS}/qp_install/lib
			${MOS_DEPS}/ml_install/lib
			${MOS_DEPS}/ruckig_lib/lib
		)
		target_link_libraries(whole_body_solvers arm_controller pinocchio_default pinocchio_parsers mos_log ruckig qpOASES)
		target_compile_definitions(whole_body_solvers PRIVATE UNISTACKBOT_HAS_MOS_WBC=1)
	else()
		message(FATAL_ERROR "MOS_ARM_PREFIX=${MOS_ARM_PREFIX} 缺 lib/libarm_controller.so 或 include 头——拒绝配置 (不允许空注册库冒充已装载, 执行单 T3)")
	endif()
elseif(UNISTACKBOT_ALLOW_LEGACY_SOURCES AND EXISTS ${MOS_DEPS}/ac_install/lib/libarm_controller.so AND EXISTS ${ARM_CTRL_SRC}/include/arm_controller/wbc_controller/wbc_solver.h)
	# D1-R3 (Q3): 旧回退**显式门控**——UNISTACKBOT_ALLOW_LEGACY_SOURCES=ON 才启用
	# (隔离回归链专用配方; 默认 OFF = 来源分裂配置直接拒绝, 不静默降级)
	message(STATUS "mos WBC 旧组合模式 (显式隔离配方; 头 ${ARM_CTRL_SRC} / 库 ${MOS_DEPS}/ac_install): 链接 ${MOS_DEPS}/ac_install/lib/libarm_controller.so")
	target_include_directories(whole_body_solvers PRIVATE ${ARM_CTRL_SRC}/include)
	target_link_directories(whole_body_solvers PRIVATE
		${MOS_DEPS}/ac_install/lib
		${MOS_DEPS}/pino_install/lib
		${MOS_DEPS}/qp_install/lib
		${MOS_DEPS}/ml_install/lib
		${MOS_DEPS}/ruckig_lib/lib
	)
	target_link_libraries(whole_body_solvers arm_controller pinocchio_default pinocchio_parsers mos_log ruckig qpOASES)
	target_compile_definitions(whole_body_solvers PRIVATE UNISTACKBOT_HAS_MOS_WBC=1)
else()
	message(STATUS "mos WBC 组合模式: MOS_DEPS 或 arm_controller 源码不在, upper_body_hqp 用 vendor 头编译哨兵")
endif()
install(TARGETS whole_body_solvers
	ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin
)
pluginlib_export_plugin_description_file(unistackbot_algorithm ik_plugins/whole_body_plugins.xml)

# ---- Chassis 插件库 (接缝 A, 2026-11-03): ChassisSolver 契约的 mos 重宿主 ----
add_library(chassis_solvers SHARED
	chassis_plugins/four_ws_mos_plugins.cpp
)
target_compile_features(chassis_solvers PUBLIC cxx_std_17)
target_include_directories(chassis_solvers PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}
	${SDK_INCLUDE_DIR}
)
ament_target_dependencies(chassis_solvers
	pluginlib
)
find_package(yaml-cpp REQUIRED)   # 非 ament 包 (经典 find_package; mos vendor 配置装载)
target_link_libraries(chassis_solvers
	unistackbot_algorithm::unistackbot_algorithm
	${YAML_CPP_LIBRARIES}
)
target_include_directories(chassis_solvers PRIVATE ${YAML_CPP_INCLUDE_DIRS})
# ── 仓库组合: mos chassis_controller 重宿主 (2026-11-03, 接缝 A) ──
# 库住 MOS_DEPS/cc_install, 头文件 clone 仓自带; 纯仓内编译此块静默跳过 (空注册库)。
set(CHASSIS_CTRL_SRC "${CMAKE_CURRENT_SOURCE_DIR}/../../chassis_controller" CACHE PATH "chassis_controller 仓库 (src/ 下与主仓并列)")
# D1 T3 同源绑定: MOS_CHASSIS_PREFIX 设置时头/库一体 (f4c29ed 基点正确, 现装即同源)
set(MOS_CHASSIS_PREFIX "" CACHE PATH "同源 chassis 安装前缀 (f4c29ed; 头/库一体)")
if(MOS_CHASSIS_PREFIX)
	if(EXISTS ${MOS_CHASSIS_PREFIX}/lib/libchassis_controller.so AND EXISTS ${MOS_CHASSIS_PREFIX}/include/chassis_controller/four_wheel_steering_controller.h)
		message(STATUS "mos chassis 同源组合: 前缀 ${MOS_CHASSIS_PREFIX}")
		target_include_directories(chassis_solvers PRIVATE ${MOS_CHASSIS_PREFIX}/include)
		target_link_directories(chassis_solvers PRIVATE
			${MOS_CHASSIS_PREFIX}/lib
			${MOS_DEPS}/ml_install/lib
		)
		target_link_libraries(chassis_solvers chassis_controller mos_log)
		target_compile_definitions(chassis_solvers PRIVATE UNISTACKBOT_HAS_MOS_CHASSIS=1)
	else()
		message(FATAL_ERROR "MOS_CHASSIS_PREFIX=${MOS_CHASSIS_PREFIX} 缺 lib/头——拒绝配置 (执行单 T3)")
	endif()
elseif(UNISTACKBOT_ALLOW_LEGACY_SOURCES AND EXISTS ${MOS_DEPS}/cc_install/lib/libchassis_controller.so AND EXISTS ${CHASSIS_CTRL_SRC}/include/chassis_controller/four_wheel_steering_controller.h)
	message(STATUS "mos chassis 旧组合模式 (显式隔离配方): 链接 ${MOS_DEPS}/cc_install/lib/libchassis_controller.so")
	target_include_directories(chassis_solvers PRIVATE ${CHASSIS_CTRL_SRC}/include)
	target_link_directories(chassis_solvers PRIVATE
		${MOS_DEPS}/cc_install/lib
		${MOS_DEPS}/ml_install/lib
	)
	target_link_libraries(chassis_solvers chassis_controller mos_log)
	target_compile_definitions(chassis_solvers PRIVATE UNISTACKBOT_HAS_MOS_CHASSIS=1)
else()
	message(STATUS "mos chassis 组合模式: MOS_DEPS 或 chassis_controller 源码不在, four_ws_mos 为空注册库")
endif()
install(TARGETS chassis_solvers
	ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin
)
pluginlib_export_plugin_description_file(unistackbot_algorithm chassis_plugins/chassis_plugins.xml)

# ---- 安装 ----
install(FILES ik_plugins/ik_plugins.xml DESTINATION share/${PROJECT_NAME}/ik_plugins)
if(UNISTACKBOT_BUILD_TRAC_IK)
	install(FILES ik_plugins/ik_plugins_trac_ik.xml DESTINATION share/${PROJECT_NAME}/ik_plugins)
endif()
install(FILES ik_plugins/whole_body_plugins.xml DESTINATION share/${PROJECT_NAME}/ik_plugins)

# ── 仓库组合: mos arm_controller ControlAlgorithm 五方法重宿主 (D3-A1) ──
# 同源绑定 = MOS_ARM_PREFIX (分支 unistackbot-a246228 安装前缀, 头/库/配置一体);
# 未设置时空注册库 (不冒充已装载, 执行单 T3 纪律)。
add_library(control_solvers SHARED
	control_plugins/mos_arm_plugins.cpp
)
target_compile_features(control_solvers PUBLIC cxx_std_17)
target_include_directories(control_solvers PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/control_plugins
	${CMAKE_CURRENT_SOURCE_DIR}/../unistackbot_common
)
ament_target_dependencies(control_solvers unistackbot_algorithm pluginlib)
if(MOS_ARM_PREFIX)
	if(EXISTS ${MOS_ARM_PREFIX}/lib/librobot_control_adapter.so AND
		EXISTS ${MOS_ARM_PREFIX}/include/adapters/robot_control/arm_controller_adapter.hpp)
		message(STATUS "mos arm ControlAlgorithm 同源组合: 前缀 ${MOS_ARM_PREFIX} (适配归仓产物)")
		target_include_directories(control_solvers PRIVATE ${MOS_ARM_PREFIX}/include)
		target_link_directories(control_solvers PRIVATE
			${MOS_ARM_PREFIX}/lib
			${MOS_DEPS}/pino_install/lib
			${MOS_DEPS}/qp_install/lib
			${MOS_DEPS}/ml_install/lib
			${MOS_DEPS}/ruckig_lib/lib
		)
		target_link_libraries(control_solvers robot_control_adapter arm_controller pinocchio_default pinocchio_parsers mos_log ruckig qpOASES)
		target_compile_definitions(control_solvers PRIVATE UNISTACKBOT_HAS_MOS_ARM=1)
	else()
		message(FATAL_ERROR "MOS_ARM_PREFIX=${MOS_ARM_PREFIX} 缺 robot_control_adapter 适配产物 (lib+头)——适配须先在本仓 RC_BUILD_ADAPTER=ON 构建安装")
	endif()
else()
	message(STATUS "mos arm 组合模式: MOS_ARM_PREFIX 未设, control_solvers 为空注册库")
endif()
install(TARGETS control_solvers
	ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin
)
pluginlib_export_plugin_description_file(unistackbot_algorithm control_plugins/mos_arm_plugins.xml)
install(FILES control_plugins/mos_arm_plugins.xml DESTINATION share/${PROJECT_NAME}/control_plugins)

# ---- 关节位置插件库 (D3-B 腰插件): 同一 ControlAlgorithm 契约, 框架仓参考实现 ----
# joint_position_adapter: 命名关节目标/实测锚定/限位/停止保持; OtgStreamDyn 轨迹复用
# (ruckig 源随库编译, unistackbot_controller 同款 GLOB 先例); 零 MOS 依赖, 纯仓内恒可用。
add_library(position_solvers SHARED
	control_plugins/joint_position_plugins.cpp
)
file(GLOB POSITION_RUCKIG_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/../unistackbot_common/ruckig/src/ruckig/*.cpp)
target_sources(position_solvers PRIVATE ${POSITION_RUCKIG_SOURCES})
target_compile_features(position_solvers PUBLIC cxx_std_17)
target_include_directories(position_solvers PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/control_plugins
	${CMAKE_CURRENT_SOURCE_DIR}/../unistackbot_common
	${CMAKE_CURRENT_SOURCE_DIR}/../unistackbot_common/ruckig/include
)
ament_target_dependencies(position_solvers unistackbot_algorithm pluginlib)
find_package(yaml-cpp REQUIRED)   # 非 ament 包 (classic; 机型资产/私有配置装载)
target_link_libraries(position_solvers
	unistackbot_algorithm::unistackbot_algorithm
	${YAML_CPP_LIBRARIES}
)
target_include_directories(position_solvers PRIVATE ${YAML_CPP_INCLUDE_DIRS})
install(TARGETS position_solvers
	ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin
)
pluginlib_export_plugin_description_file(unistackbot_algorithm control_plugins/joint_position_plugins.xml)
install(FILES control_plugins/joint_position_plugins.xml DESTINATION share/${PROJECT_NAME}/control_plugins)

install(DIRECTORY control_plugins DESTINATION include FILES_MATCHING PATTERN "*.hpp")
install(DIRECTORY whole_body analytic_piper analytic_stationlite analytic_common DESTINATION include FILES_MATCHING PATTERN "*.hpp")

ament_package()
