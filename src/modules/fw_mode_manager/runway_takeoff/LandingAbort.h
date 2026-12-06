/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
#pragma once

// The landing-abort decisions `fw_mode_manager` makes, as pure functions.
//
// These four decisions live in `FixedWingModeManager::vehicle_command_poll()` and
// `FixedWingModeManager::updateLandingAbortStatus()`, and they decide whether a go-around reaches
// PX4's landing controller at all. They were inlined in a module that cannot be compiled off target,
// which meant the only way for a host test to check them was to restate them -- and a restatement is
// a second implementation that agrees with the first until one of them changes. A Phase 5 test that
// synthesises `ABORTED_BY_OPERATOR` onto `position_controller_landing_status` proves what the
// navigator does with an abort; it cannot prove that the command the policy emitted produces one.
// Extracting them is what makes that provable, and it is extraction rather than redescription: the
// module now calls these functions, so the code under test and the code in flight are the same code.
//
// Deliberately free of PX4 headers, like its neighbours. The two enums it needs are mirrored, with
// the firmware values, for the same reason `Phase5MissionOverlay` mirrors `NAV_CMD_LAND`:
// `PositionControllerLandingStatus.msg` and `PositionSetpoint.msg` are uORB-generated headers.
// `test/phase5_landing_fault_snapshot_test.py` pins the mirrors against the firmware sources, so a
// renumbered constant fails there rather than silently changing what "aborted" means.

#include <cstdint>

namespace runwaytakeoff
{

class LandingAbort
{
public:
	// `position_controller_landing_status_s`, mirrored.
	static constexpr uint8_t kNotAborted = 0;
	static constexpr uint8_t kAbortedByOperator = 1;
	static constexpr uint8_t kUnknownAbortCriterion = 4;

	// `position_setpoint_s::SETPOINT_TYPE_LAND`, mirrored.
	static constexpr uint16_t kSetpointTypeLand = 4;

	// Whether a `VEHICLE_CMD_DO_GO_AROUND` is an abort of the landing this vehicle is flying.
	//
	// All three terms are PX4's and each rules out a different mistake. Auto control has to be
	// enabled, or the vehicle is not being flown by the mode that owns the landing and the command
	// belongs to whatever manual mode the operator is in. The current setpoint has to be valid and it
	// has to be a LAND setpoint, because "abort the landing" is meaningless before the landing leg is
	// the one being flown -- a go-around commanded at the loiter would otherwise abort an approach
	// that has not started.
	//
	// Read from `vehicle_command_poll()`, before `vehicle_control_mode_poll()` has refreshed
	// `_control_mode` on this cycle, so the caller is testing the control mode of the cycle before.
	// That is the firmware's own ordering and is preserved here rather than restated: this function
	// takes the values, and where the caller got them is the caller's business.
	static bool goAroundAbortsLanding(bool auto_enabled, bool position_setpoint_current_valid,
					  uint16_t current_setpoint_type);

	// Whether an abort criterion is accepted at all.
	//
	// The flare is the point of no return for every *automatic* criterion -- terrain loss, terrain
	// timeout, the unknown case -- because a landing already in the flare is committed and the abort
	// would arrive too late to fly. The operator's own criterion is exempt, and deliberately: PX4 keeps
	// that exemption so a human can still abort a landing that has begun, and this function is where
	// that is true or not. It is why withholding a go-around past the flare is a *policy* choice made
	// above this layer rather than a platform limit, which is the difference between an alarm that
	// tells the operator something they can act on and one that tells them the vehicle is ignoring
	// them.
	static bool accepted(bool flaring, uint8_t new_abort_status);

	// Whether an accepted criterion is announced to the operator. Only a change is: a criterion that
	// stays set across cycles is one landing, not one event per cycle.
	static bool announced(uint8_t current_abort_status, uint8_t new_abort_status);

	// The status the landing controller carries. Any criterion at or above the unknown marker is
	// carried as the unknown marker, so a value from a newer firmware cannot arrive here as a specific
	// reason this one does not have.
	static uint8_t carried(uint8_t new_abort_status);
};

} // namespace runwaytakeoff
