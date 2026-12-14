#pragma once
#include "unistackbot_algorithm/control/types.hpp"
#include <string>

namespace unistackbot_controller
{
inline void setObservationType(unistackbot_algorithm::ObservationBinding & row,
	const std::string & kind, const std::string & unit)
{
	using unistackbot_algorithm::FieldKind;
	using unistackbot_algorithm::Unit;
	row.kind = (kind == "velocity" ? FieldKind::kVelocity
			: (kind == "effort" ? FieldKind::kEffort
			: (kind == "discrete" ? FieldKind::kDiscrete
			: (kind == "raw" ? FieldKind::kRaw : FieldKind::kPosition))));
	row.unit =
			unit == "metre" ? Unit::kMetre
			: unit == "metre_per_s" ? Unit::kMetrePerS
			: unit == "nm" ? Unit::kNm
			: unit == "newton" ? Unit::kNewton
			: unit == "count" ? Unit::kCount
			: unit == "raw" ? Unit::kRawUnit
			: unit == "rad_per_s" ? Unit::kRadPerS
			: Unit::kRad;
}

inline int channelIndex(const std::string & channel)
{
	return channel == "position" ? 0 : channel == "velocity" ? 1 : channel == "effort" ? 2 : -1;
}
}
