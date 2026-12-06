/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

#include "LandingAbort.h"

namespace runwaytakeoff
{

bool LandingAbort::goAroundAbortsLanding(const bool auto_enabled, const bool position_setpoint_current_valid,
		const uint16_t current_setpoint_type)
{
	return auto_enabled
	       && position_setpoint_current_valid
	       && (current_setpoint_type == kSetpointTypeLand);
}

bool LandingAbort::accepted(const bool flaring, const uint8_t new_abort_status)
{
	return !flaring || (new_abort_status == kAbortedByOperator);
}

bool LandingAbort::announced(const uint8_t current_abort_status, const uint8_t new_abort_status)
{
	return (new_abort_status > 0) && (current_abort_status != new_abort_status);
}

uint8_t LandingAbort::carried(const uint8_t new_abort_status)
{
	return (new_abort_status >= kUnknownAbortCriterion) ? kUnknownAbortCriterion : new_abort_status;
}

} // namespace runwaytakeoff
