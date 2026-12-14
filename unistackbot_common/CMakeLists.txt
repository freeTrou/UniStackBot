cmake_minimum_required(VERSION 3.8)
project(unistackbot_common LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

find_package(Threads REQUIRED)
add_library(unistackbot_common INTERFACE)
add_library(unistackbot_common::unistackbot_common ALIAS unistackbot_common)
target_compile_features(unistackbot_common INTERFACE cxx_std_17)
target_include_directories(unistackbot_common INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(unistackbot_common INTERFACE Threads::Threads)

add_library(ruckig STATIC
  ruckig/src/ruckig/brake.cpp
  ruckig/src/ruckig/position_first_step1.cpp
  ruckig/src/ruckig/position_first_step2.cpp
  ruckig/src/ruckig/position_second_step1.cpp
  ruckig/src/ruckig/position_second_step2.cpp
  ruckig/src/ruckig/position_third_step1.cpp
  ruckig/src/ruckig/position_third_step2.cpp
  ruckig/src/ruckig/velocity_second_step1.cpp
  ruckig/src/ruckig/velocity_second_step2.cpp
  ruckig/src/ruckig/velocity_third_step1.cpp
  ruckig/src/ruckig/velocity_third_step2.cpp
)
add_library(unistackbot_common::ruckig ALIAS ruckig)
set_target_properties(ruckig PROPERTIES POSITION_INDEPENDENT_CODE ON OUTPUT_NAME unistackbot_ruckig)
target_include_directories(ruckig PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/ruckig/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(ruckig PUBLIC unistackbot_common::unistackbot_common)

install(DIRECTORY sp_latest sp_ring DESTINATION include FILES_MATCHING PATTERN "*.hpp")
install(DIRECTORY ulog mpsc_ring stale_watch rt_tune rt_stats rt_filter flight_recorder ruckig/include/ruckig
  DESTINATION include FILES_MATCHING PATTERN "*.hpp" PATTERN "*.h")
install(FILES ruckig/otg_stream.hpp ruckig/cartesian_shaper.hpp DESTINATION include/ruckig)
install(FILES ruckig/LICENSE DESTINATION share/${PROJECT_NAME}/ruckig)
install(FILES package.xml DESTINATION share/${PROJECT_NAME})
install(TARGETS unistackbot_common ruckig EXPORT unistackbot_commonTargets ARCHIVE DESTINATION lib)
install(EXPORT unistackbot_commonTargets NAMESPACE unistackbot_common::
  DESTINATION lib/cmake/${PROJECT_NAME})
install(FILES cmake/unistackbot_commonConfig.cmake DESTINATION lib/cmake/${PROJECT_NAME})
