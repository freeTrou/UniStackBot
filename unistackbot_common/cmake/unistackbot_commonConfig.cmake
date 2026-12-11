include(CMakeFindDependencyMacro)
find_dependency(Threads)
include("${CMAKE_CURRENT_LIST_DIR}/unistackbot_commonTargets.cmake")

# Header-only consumers also use the package's include directories transitively.
get_target_property(unistackbot_common_INCLUDE_DIRS
  unistackbot_common::unistackbot_common INTERFACE_INCLUDE_DIRECTORIES)
