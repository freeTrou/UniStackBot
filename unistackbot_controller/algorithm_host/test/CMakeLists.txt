# Isolated pluginlib index used only by this integration test.
set(probe_prefix "${CMAKE_CURRENT_BINARY_DIR}/probe_prefix")
set(index "${probe_prefix}/share/ament_index/resource_index")
file(WRITE "${index}/packages/host_probe" "")
file(WRITE "${index}/unistackbot_algorithm__pluginlib__plugin/host_probe" "share/host_probe/probe.xml\n")
file(WRITE "${probe_prefix}/share/host_probe/package.xml" "<package><name>host_probe</name></package>")
file(WRITE "${probe_prefix}/share/host_probe/probe.xml"
  "<library path=\"host_probe\"><class name=\"host_probe\" type=\"host_test::Probe\" base_class_type=\"unistackbot_algorithm::ControlAlgorithm\"/></library>")
add_library(host_probe SHARED host_probe_plugin.cpp)
target_compile_features(host_probe PRIVATE cxx_std_17)
ament_target_dependencies(host_probe pluginlib unistackbot_algorithm)
set_target_properties(host_probe PROPERTIES LIBRARY_OUTPUT_DIRECTORY "${probe_prefix}/lib")

add_executable(test_host_bindings test_host_bindings.cpp)
target_compile_options(test_host_bindings PRIVATE -UNDEBUG)
target_include_directories(test_host_bindings PRIVATE "${PROJECT_SOURCE_DIR}")
target_link_libraries(test_host_bindings algorithm_host)
ament_target_dependencies(test_host_bindings controller_interface realtime_tools unistackbot_interface unistackbot_algorithm)
add_test(NAME universal_host_bindings COMMAND bash -c
  "export AMENT_PREFIX_PATH=\"$1:$AMENT_PREFIX_PATH\"; exec \"$2\"" _
  "${probe_prefix}" "$<TARGET_FILE:test_host_bindings>")
