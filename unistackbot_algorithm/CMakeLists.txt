cmake_minimum_required(VERSION 3.8)
project(unistackbot_algorithm)

# colcon 不传 BUILD_TYPE 时默认无优化, 求解器热路径不可接受
if(NOT CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
	add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# ============================================================================
# FK 工具开关 (D1 T2, 2026-11-04): FK/雅可比工具 (urdf_fk) 需要 KDL/urdfdom——
# 只消费 ControlAlgorithm 契约的工程不应被迫查找/链接这些依赖。默认 ON 保持
# 既有完整构建不变; 纯契约配方 (UNISTACKBOT_ALGORITHM_BUILD_FK=OFF) 不查找
# FK 依赖、不构建 urdf_fk、只导出纯契约 target。两条路径共享同一套契约定义,
# 不是两种算法接入方式 (d1_completion_scope_and_plan_v1.md §T2)。
# ============================================================================
option(UNISTACKBOT_ALGORITHM_BUILD_FK "Build urdf_fk FK tool (requires KDL/urdfdom)" ON)

if(UNISTACKBOT_ALGORITHM_BUILD_FK)
	find_package(orocos_kdl_vendor REQUIRED)
	find_package(orocos_kdl REQUIRED)
	find_package(urdf REQUIRED)
	find_package(urdfdom REQUIRED)
	find_package(Eigen3 REQUIRED)
	find_package(kdl_parser REQUIRED)
endif()

# ============================================================================
# SDK 包 (2026-11-01 两包拆分定稿; 2026-11-02 自包含收口; 2026-11-04 D1 T2 契约导出):
#   ControlAlgorithm 契约 (D0-R2 收口勘误版): control/ 四件头, 纯导出 target
#     `unistackbot_algorithm::contract`——零依赖 (不 find_package KDL/urdfdom;
#     FK 工具单独选择、单独链接, 契约不传递其依赖)
#   既有 SDK 头 (纯 .hpp): ik_solver / ik_result / whole_body / base_kinematics / chassis
#   可选共享库: urdf_fk (FK/雅可比, FK 开关控制)
#   零本仓包依赖 (IkResult/Redundancy 词汇已从 interface 迁入)——
#   算法团队最小闭包 = 本包一个; 不含: IK/WB 实现 (住 Pkg 2)、
#   gravity_torque、collision (SDK 不替算法选库)
# ============================================================================

# ---- 纯契约 target (零依赖 INTERFACE; 导出名 = 文档名 unistackbot_algorithm::contract) ----
# Q6 (T2 收尾): in-tree 消费 include 布局 = 安装布局 (公共头路径
# unistackbot_algorithm/control/…)。configure 期将 control/ 镜像到
# ${CMAKE_BINARY_DIR}/include/unistackbot_algorithm/, custom target 每次
# build 刷新 (头改动即时生效; 不污染源树)。
file(COPY ${CMAKE_CURRENT_SOURCE_DIR}/control DESTINATION
	${CMAKE_CURRENT_BINARY_DIR}/include/unistackbot_algorithm)
add_custom_target(sync_contract_headers ALL
	COMMAND ${CMAKE_COMMAND} -E copy_directory
	${CMAKE_CURRENT_SOURCE_DIR}/control
	${CMAKE_CURRENT_BINARY_DIR}/include/unistackbot_algorithm/control
	COMMENT "contract headers: 同步 in-tree include 布局")
add_library(contract INTERFACE)
target_include_directories(contract INTERFACE
	$<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
	$<INSTALL_INTERFACE:include>
)
target_compile_features(contract INTERFACE cxx_std_17)
add_dependencies(contract sync_contract_headers)
add_library(unistackbot_algorithm::contract ALIAS contract)

if(UNISTACKBOT_ALGORITHM_BUILD_FK)
	add_library(${PROJECT_NAME} SHARED
		urdf_fk/urdf_fk.cpp
	)
	target_include_directories(${PROJECT_NAME} PUBLIC
		$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
		$<INSTALL_INTERFACE:include>
	)
	target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
	ament_target_dependencies(${PROJECT_NAME}
		urdf urdfdom orocos_kdl kdl_parser
	)
	target_link_libraries(${PROJECT_NAME} Eigen3::Eigen)

	install(TARGETS ${PROJECT_NAME}
		EXPORT export_${PROJECT_NAME}
		ARCHIVE DESTINATION lib
		LIBRARY DESTINATION lib
		RUNTIME DESTINATION bin
	)
	ament_export_include_directories(include)
	ament_export_libraries(${PROJECT_NAME})
	ament_export_targets(export_${PROJECT_NAME})
	# 传递依赖导出 (2026-11-02 外部包 dogfood 实锤): imported target 的 INTERFACE 带着
	# urdf/urdfdom/KDL 链接依赖出仓, 不导出 dependencies 则外部消费方 find_package 缺传递包
	ament_export_dependencies(orocos_kdl_vendor orocos_kdl urdf urdfdom kdl_parser)
endif()

# ---- 安装: 契约头 + 既有 SDK 头 (只装 .hpp, test/ 不进 install) ----
# control/ 四件头无论 FK 开关都安装 (纯契约消费面)
install(DIRECTORY control DESTINATION include/unistackbot_algorithm FILES_MATCHING PATTERN "*.hpp")  # 头内自引用 unistackbot_algorithm/control/… 要求此布局
if(UNISTACKBOT_ALGORITHM_BUILD_FK)
	install(DIRECTORY urdf_fk ik_solver ik_result whole_body base_kinematics chassis
		DESTINATION include
		FILES_MATCHING PATTERN "*.hpp"
	)
else()
	# 纯契约配方: 既有 SDK 头已核实零 Eigen/KDL 引用 (2026-11-04 grep 实证) → 全量安装
	install(DIRECTORY ik_solver ik_result whole_body base_kinematics chassis
		DESTINATION include
		FILES_MATCHING PATTERN "*.hpp"
	)
endif()

# ---- 纯契约 Config (独立 find_package 消费面; 不得拉入 FK/KDL 依赖) ----
include(CMakePackageConfigHelpers)
configure_package_config_file(
	${CMAKE_CURRENT_SOURCE_DIR}/cmake/unistackbot_algorithm_contractConfig.cmake.in
	${CMAKE_CURRENT_BINARY_DIR}/unistackbot_algorithm_contractConfig.cmake
	INSTALL_DESTINATION lib/cmake/unistackbot_algorithm_contract
)
write_basic_package_version_file(
	${CMAKE_CURRENT_BINARY_DIR}/unistackbot_algorithm_contractConfigVersion.cmake
	VERSION 0.2.0 COMPATIBILITY ExactVersion
)
install(TARGETS contract EXPORT contractTargets)
install(EXPORT contractTargets
	NAMESPACE unistackbot_algorithm::
	DESTINATION lib/cmake/unistackbot_algorithm_contract
)
install(FILES
	${CMAKE_CURRENT_BINARY_DIR}/unistackbot_algorithm_contractConfig.cmake
	${CMAKE_CURRENT_BINARY_DIR}/unistackbot_algorithm_contractConfigVersion.cmake
	${CMAKE_CURRENT_SOURCE_DIR}/cmake/unistackbot_algorithm_abi_manifest.cmake
	DESTINATION lib/cmake/unistackbot_algorithm_contract
)

if(BUILD_TESTING)
	find_package(ament_lint_auto REQUIRED)
	ament_lint_auto_find_test_dependencies()
endif()

ament_package()
