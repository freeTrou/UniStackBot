#ifndef UNISTACKBOT_ALGORITHM__CONTROL__ALGORITHM_HPP_
#define UNISTACKBOT_ALGORITHM__CONTROL__ALGORITHM_HPP_
/*
 * async_worker (default) serializes commands and steps on a dedicated thread.
 * inline_rt requires capabilities.rt_safe. Allocate only during configure.
 * activate (including recovery re-anchor), submit and step must never allocate,
 * wait on locks or perform blocking I/O. All views are borrowed.
 * For kStop / delegate_to_algorithm report kStopping + kBraking until stable,
 * then kHolding + kHolding. Only async_worker may submit ledger-backed plans.
 */
#include "unistackbot_algorithm/control/types.hpp"

namespace unistackbot_algorithm
{

// Distinct RTTI prevents class_loader from constructing an older binary with v5 views.
inline namespace abi_v5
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

}  // namespace abi_v5
}  // namespace unistackbot_algorithm
#endif  // UNISTACKBOT_ALGORITHM__CONTROL__ALGORITHM_HPP_
