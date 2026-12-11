#ifndef UNISTACKBOT_ALGORITHM__CONTROL__CAPABILITIES_HPP_
#define UNISTACKBOT_ALGORITHM__CONTROL__CAPABILITIES_HPP_
/*
 * 能力校验助手 (D1-A 候选)——原子组/观测依赖/绑定解析的宿主侧装配校验。
 * 声明于 capabilities.hpp 而非 types.hpp: 纯函数无状态, 不进 RT 载荷。
 */
#include <cstring>

#include "unistackbot_algorithm/control/types.hpp"

namespace unistackbot_algorithm
{

// 原子组校验 (D0-1 §7): 允许集与组只允许"包含整组"或"不相交"; 部分相交=拒。
// allow: 允许集资源名列表; caps: 插件能力。返回 false 时 reason 给首个违规组。
[[nodiscard]] inline bool validateAtomicGroups(const ResourceName * allow, std::size_t allow_count,
	const AlgorithmCapabilities & caps, std::size_t * violating_group)
{
	for (std::size_t g = 0; g < caps.atomic_groups.count; ++g)
	{
		const AtomicGroup & grp = caps.atomic_groups[g];
		std::size_t inside = 0;
		for (std::size_t k = 0; k < grp.resources.count; ++k)
		{
			for (std::size_t a = 0; a < allow_count; ++a)
			{
				if (std::strncmp(grp.resources[k], allow[a], kMaxResourceName) == 0)
				{
					++inside;
					break;
				}
			}
		}
		if (inside != 0 && inside != grp.resources.count)
		{
			if (violating_group != nullptr)
			{
				*violating_group = g;
			}
			return false;
		}
	}
	return true;
}

}  // namespace unistackbot_algorithm
#endif  // UNISTACKBOT_ALGORITHM__CONTROL__CAPABILITIES_HPP_
