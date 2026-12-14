#ifndef UNISTACKBOT_ALGORITHM__CONTROL__ALGORITHM_HPP_
#define UNISTACKBOT_ALGORITHM__CONTROL__ALGORITHM_HPP_
/*
 * 唯一算法插件基类 (D1-A 候选)。
 * 调用域: 五方法全部由宿主**单一非 RT 执行线程**串行调用 (D0-R2);
 * step 返回后执行线程先同步消费 plan_results 入账, 再进下一次调用 (勘误 2.2)。
 */
#include "unistackbot_algorithm/control/types.hpp"

namespace unistackbot_algorithm
{

// Distinct RTTI prevents class_loader from constructing an older binary with v4 views.
inline namespace abi_v4
{
class ControlAlgorithm
{
public:
	virtual ~ControlAlgorithm() = default;

	[[nodiscard]] virtual ConfigureResult configure(const AlgorithmConfig & config) = 0;
	[[nodiscard]] virtual ActivateResult activate(const ObservationView & initial) = 0;
	[[nodiscard]] virtual Admission submit(const AlgorithmCommand & command,
		const ObservationView & observation) = 0;
	[[nodiscard]] virtual StepResult step(const CycleInput & input, CycleOutput & output) = 0;
	[[nodiscard]] virtual DeactivateResult deactivate(const DeactivateRequest & request) = 0;
};

}  // namespace abi_v4
}  // namespace unistackbot_algorithm
#endif  // UNISTACKBOT_ALGORITHM__CONTROL__ALGORITHM_HPP_
