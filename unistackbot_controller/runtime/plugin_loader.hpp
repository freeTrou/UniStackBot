#pragma once
#include "runtime/runtime_context.hpp"

namespace unistackbot_controller
{
bool configurePlugin(AlgorithmRuntime & runtime, const std::string & plugin_name,
	const unistackbot_algorithm::AlgorithmConfig & config, std::string & why, RuntimeCapacityConfig capacity);
}
