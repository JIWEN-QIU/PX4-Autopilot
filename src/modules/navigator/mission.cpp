#include "../fw_mode_manager/runway_takeoff/Phase5GoAroundGuard.h"
/****************************************************************************
 *
 *   Copyright (c) 2013-2021 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/
/**
 * @file mission.cpp
 *
 * Helper class to access missions
 *
 * @author Julian Oes <julian@oes.ch>
 * @author Thomas Gubler <thomasgubler@gmail.com>
 * @author Anton Babushkin <anton.babushkin@me.com>
 * @author Ban Siesta <bansiesta@gmail.com>
 * @author Simon Wilks <simon@uaventure.com>
 * @author Andreas Antener <andreas@uaventure.com>
 * @author Sander Smeets <sander@droneslab.com>
 * @author Lorenz Meier <lorenz@px4.io>
 */

#include "mission.h"
#include "navigator.h"

#include <string.h>
#include <drivers/drv_hrt.h>
#include <systemlib/mavlink_log.h>
#include <systemlib/err.h>
#include <lib/geo/geo.h>
#include <navigator/navigation.h>
#include <uORB/uORB.h>
#include <uORB/topics/mission.h>
#include <uORB/topics/mission_result.h>
#include <px4_platform_common/events.h>

using namespace time_literals;

static constexpr int32_t DEFAULT_MISSION_CACHE_SIZE = 10;

// How long a `position_controller_landing_status` sample is allowed to be before it stops counting as
// a statement about the landing in progress. The fixed-wing landing controller publishes at the
// position-control rate while it is flying a landing, so a sample older than this one means no
// landing controller is running -- and `flaring` is a latched member of that controller, so a stale
// sample reports the *last* landing's flare rather than this flight's.
static constexpr uint64_t kPhase5LandingStatusTtlUs = 1_s;

// The altitude slack in a transition proof, in metres. The hold targets the commanded floor and may
// legitimately sit above it, but a setpoint below it means the hold was not established; this is the
// width of "at or above" that a float round trip through AMSL and a setpoint warrants.
static constexpr float kPhase5AltitudeToleranceM = 1.0f;

// The horizontal slack in that same proof, in metres. The hold is commanded at the vehicle's own
// latitude and longitude and PX4 installs that coordinate verbatim, so the nominal residual is zero
// and this band is not covering arithmetic; what it covers is the one legitimate way the two can
// differ, the navigator's own fallback to the aircraft's *current* position when the reposition is
// not installed inside its freshness window -- a few tenths of a second of flight, so a few metres at
// an approach speed. It sits at half of `NAV_ACC_RAD` (10 m), the distance at which PX4 itself says a
// waypoint has been reached. That is the load-bearing part: a band anywhere near the orbit radius
// (`NAV_LOITER_RAD`) would also accept the loiter the aircraft was already flying when the fault
// fired, which is the setpoint this term exists to reject -- the pre-fault loiter is centred on the
// mission's item, an acceptance radius or an orbit radius away, never within these metres.
static constexpr float kPhase5HoldPositionToleranceM = 5.0f;

namespace
{

// --- Phase 5 declaration parameters ------------------------------------------------------------
//
// The declaration surface is read with `param_find`/`param_get` rather than `DEFINE_PARAMETERS`
// because it belongs to fw_mode_manager's parameter namespace and the navigator is only a consumer
// of it, exactly as this module already reads `VT_B_DEC_MSS` and the two `MPC_*` values. The
// handles are resolved once; the values are re-read on every derivation, because the operator may
// still be filling the declaration in while the vehicle is on the ground and the derivation is the
// thing that has to see the final value before release.

struct Phase5ParamHandles {
	param_t enabled{PARAM_INVALID};
	param_t fw_lnd_ang{PARAM_INVALID};
	param_t abrt_wdog{PARAM_INVALID};

	param_t runway_declared{PARAM_INVALID};
	param_t runway_latitude{PARAM_INVALID};
	param_t runway_longitude{PARAM_INVALID};
	param_t runway_heading{PARAM_INVALID};
	param_t runway_length{PARAM_INVALID};
	param_t runway_width{PARAM_INVALID};
	param_t runway_lateral_margin{PARAM_INVALID};
	param_t runway_longitudinal_margin{PARAM_INVALID};
	param_t runway_rollout{PARAM_INVALID};

	param_t clearance_declared{PARAM_INVALID};
	param_t clearance_elevation{PARAM_INVALID};
	param_t clearance_zone{PARAM_INVALID};
	param_t clearance_required{PARAM_INVALID};

	param_t limits_declared{PARAM_INVALID};
	param_t limits_separation{PARAM_INVALID};
	param_t limits_approach{PARAM_INVALID};
};

const Phase5ParamHandles &phase5ParamHandles()
{
	static Phase5ParamHandles handles{};
	static bool resolved = false;

	if (!resolved) {
		handles.enabled = param_find("P5G_EN");
		handles.fw_lnd_ang = param_find("FW_LND_ANG");
		handles.abrt_wdog = param_find("P5G_ABRT_WDOG");

		handles.runway_declared = param_find("P5G_RWY_DECL");
		handles.runway_latitude = param_find("P5G_RWY_LAT");
		handles.runway_longitude = param_find("P5G_RWY_LON");
		handles.runway_heading = param_find("P5G_RWY_HDG");
		handles.runway_length = param_find("P5G_RWY_LEN");
		handles.runway_width = param_find("P5G_RWY_WID");
		handles.runway_lateral_margin = param_find("P5G_RWY_LMAR");
		handles.runway_longitudinal_margin = param_find("P5G_RWY_LOMAR");
		handles.runway_rollout = param_find("P5G_RWY_ROLL");

		handles.clearance_declared = param_find("P5G_CLR_DECL");
		handles.clearance_elevation = param_find("P5G_CLR_ELEV");
		handles.clearance_zone = param_find("P5G_CLR_ZONE");
		handles.clearance_required = param_find("P5G_CLR_REQ");

		handles.limits_declared = param_find("P5G_LIM_DECL");
		handles.limits_separation = param_find("P5G_LIM_SEP");
		handles.limits_approach = param_find("P5G_LIM_APPR");

		resolved = true;
	}

	return handles;
}

// A parameter that is not in this build, or that fails to read, leaves the caller's value
// untouched. Every caller has already failed closed with a default that refuses, so an unreadable
// declaration can never be mistaken for a declared one.
template<typename T>
bool phase5ParamGet(param_t handle, T &value)
{
	return (handle != PARAM_INVALID) && (param_get(handle, &value) == PX4_OK);
}

// Writes the two effective positions and the two exit flags the overlay owns on the loiter item.
// Deliberately not a generic copy: the whole point of the overlay boundary is that radius, yaw,
// altitude, nav_cmd and the acceptance radius are *not* written, and a loop over fields would make
// that a property of the loop rather than of the code.
void writeEffectiveLoiterItem(mission_item_s &item, const runwaytakeoff::MissionItemView &effective)
{
	item.lat = effective.latitude_deg;
	item.lon = effective.longitude_deg;
	item.loiter_exit_xtrack = effective.loiter_exit_xtrack;
	item.force_heading = effective.force_heading;
}

// The LAND item gets its position and nothing else: it carries no orbit to exit and no heading to
// force, and `handleLanding()` has already cleared its yaw for a fixed wing.
void writeEffectiveLandItem(mission_item_s &item, const runwaytakeoff::MissionItemView &effective)
{
	item.lat = effective.latitude_deg;
	item.lon = effective.longitude_deg;
}

// The published landing-session record, translated field for field into the derivation's own view of
// it. The two types are mirrors rather than one type: `Phase5LandingPlan` is deliberately free of
// generated uORB headers so the derivation itself stays host-testable, which makes this function the
// single place where the topic's field names are bound to the derivation's. A field left out here is
// a field the derivation never sees, and the failure mode of that is silent -- the record arrives
// with `valid` false and every plan is refused with `session_invalid` while the vehicle is on the
// ground, which is why the Navigator integration test drives the real topic through this function
// instead of filling `Inputs::record` itself.
//
// The refreshed *capture* pairs are deliberately not carried across. The derivation takes the
// captured local pair with the captured origin, and handing it a second pair would invite pairing a
// capture with a frame it was never taken in. What is carried across is the refresh itself -- the
// counter and the newer origin -- because that is a fact about the frame the vehicle is in now, and
// `publishedLocalTargets()` needs it to reproject the accepted targets. Those two are different
// things and the comment above `Record::refreshed_origin` in the plan header is where the asymmetry
// is argued. `refreshed_origin.valid` mirrors `refreshed_valid`: the record only installs an origin
// it has already validated, so there is no state in which the topic reports a refresh with an
// origin that must not be used.
void readPhase5SessionRecord(const phase5_session_record_s &msg, runwaytakeoff::Phase5LandingPlan::Record &out)
{
	out.valid = msg.valid;
	out.state = msg.state;
	out.reason = msg.reason;
	out.px4_boot_nonce = msg.px4_boot_nonce;
	out.armed_session_id = msg.armed_session_id;
	out.arm_timestamp = msg.arm_timestamp;

	out.pre_arm_valid = msg.pre_arm_valid;
	out.pre_arm_timestamp = msg.pre_arm_timestamp;
	out.pre_arm_latitude_deg = msg.pre_arm_latitude_deg;
	out.pre_arm_longitude_deg = msg.pre_arm_longitude_deg;
	out.pre_arm_local_x_m = msg.pre_arm_local_x_m;
	out.pre_arm_local_y_m = msg.pre_arm_local_y_m;

	out.handoff_valid = msg.handoff_valid;
	out.handoff_timestamp = msg.handoff_timestamp;
	out.handoff_px4_boot_nonce = msg.handoff_px4_boot_nonce;
	out.handoff_sender_session_id = msg.handoff_sender_session_id;
	out.handoff_sequence = msg.handoff_sequence;
	out.handoff_heading_rad_ned = msg.handoff_heading_rad_ned;
	out.handoff_latitude_deg = msg.handoff_latitude_deg;
	out.handoff_longitude_deg = msg.handoff_longitude_deg;
	out.handoff_local_x_m = msg.handoff_local_x_m;
	out.handoff_local_y_m = msg.handoff_local_y_m;

	out.origin_valid = msg.origin_valid;
	out.origin_latitude_deg = msg.origin_latitude_deg;
	out.origin_longitude_deg = msg.origin_longitude_deg;
	out.origin_timestamp = msg.origin_timestamp;
	out.origin_xy_reset_counter = msg.origin_xy_reset_counter;

	out.origin_refresh_count = msg.origin_refresh_count;
	out.refreshed_valid = msg.refreshed_valid;
	out.refreshed_origin.valid = msg.refreshed_valid;
	out.refreshed_origin.latitude_deg = msg.refreshed_origin_latitude_deg;
	out.refreshed_origin.longitude_deg = msg.refreshed_origin_longitude_deg;
	out.refreshed_origin.timestamp = msg.refreshed_origin_timestamp;
	out.refreshed_origin.xy_reset_counter = msg.refreshed_xy_reset_counter;
}

} // namespace

Mission::Mission(Navigator *navigator) :
	MissionBase(navigator, DEFAULT_MISSION_CACHE_SIZE, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION)
{
}

void
Mission::on_inactive()
{
	_phase5_waiting_takeoff_session = false;
	_phase5_takeoff_session_wait_started = 0;
	_vehicle_status_sub.update();

	if (_need_mission_save && _vehicle_status_sub.get().arming_state != vehicle_status_s::ARMING_STATE_ARMED) {
		save_mission_state();
	}

	MissionBase::on_inactive();

	// Phase 5 geometry is derived here as well as in `setActiveMissionItems()`, because the Mission
	// mode is *inactive* for the whole of AUTO_TAKEOFF: `_takeoff` is the active mode there. The
	// release gate that decides whether the takeoff roll may start reads a plan, and that plan has
	// to have been derived before the mode it is flown in was ever entered.
	updatePhase5LandingPlan(hrt_absolute_time());

	// And the fault policy is evaluated here for the same reason: the whole ground phase of a Phase 5
	// flight is flown with the Mission mode inactive, so a monitor that only ran in `on_active()`
	// would be blind to exactly the branch that decides whether the takeoff roll may start.
	updatePhase5LandingFault(hrt_absolute_time());
}

void
Mission::on_activation()
{
	_phase5_waiting_takeoff_session = false;
	_phase5_takeoff_session_wait_started = 0;
	_need_mission_save = true;

	check_mission_valid(true);

	MissionBase::on_activation();
}

void
Mission::on_active()
{
	// Phase 5, every active cycle. The derivation itself only has two other entry points --
	// `on_inactive()`, which covers the ground phase, and `setActiveMissionItems()`, which runs on an
	// item transition -- and a leg that is not advancing has neither. That matters for exactly one
	// thing, and it is not the geometry: the lock means the accepted targets are never re-derived in
	// flight, but the *publish* at the end of this call is what expresses them in the frame the
	// vehicle is in now. A local-origin refresh arrives between item transitions by definition, so a
	// pair published only at transitions would keep naming the frame of the last one -- a local
	// coordinate is a statement in a frame, and after a refresh the same numbers are a different
	// place.
	updatePhase5LandingPlan(hrt_absolute_time());

	if (_phase5_waiting_takeoff_session) {
		set_mission_items();
	}

	// Phase 5 faults are evaluated before the base's own cycle, so that the phase and the transition
	// proof read the item the vehicle is *on* rather than the one `setActiveMissionItems()` is about to
	// hand it: on an item-transition cycle that is the difference between proving the mitigation the
	// aircraft is flying and proving the one it has just been given. The ordering buys nothing on the
	// base's side -- nothing in `MissionBase` reads the fault state -- and it costs the base's
	// refreshes, which is the other reason `updatePhase5LandingFault()` updates its own inputs.
	updatePhase5LandingFault(hrt_absolute_time());

	MissionBase::on_active();
}


bool
Mission::set_current_mission_index(uint16_t index)
{
	if (index == _mission.current_seq) {
		return true;
	}

	if (_navigator->get_mission_result()->valid && (index < _mission.count)) {
		if (goToItem(index, true) != PX4_OK) {
			// Keep the old mission index (it was not updated by the interface) and report back.
			return false;
		}

		_is_current_planned_mission_item_valid = true;

		// we start from the first item so can reset the cache
		if (_mission.current_seq == 0) {
			resetItemCache();
		}

		// update mission items if already in active mission
		if (isActive()) {
			// prevent following "previous - current" line
			_navigator->reset_triplets();
			update_mission();
			set_mission_items();
		}

		// User has actively set new index, reset.
		_inactivation_index = -1;

		return true;
	}

	return false;
}

bool Mission::setNextMissionItem()
{
	return (goToNextItem(true) == PX4_OK);
}

bool
Mission::do_need_move_to_takeoff()
{
	if (_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
	    && _mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF) {

		float d_current = get_distance_to_next_waypoint(_mission_item.lat, _mission_item.lon,
				  _global_pos_sub.get().lat, _global_pos_sub.get().lon);

		return d_current > _navigator->get_acceptance_radius();
	}

	return false;
}

void Mission::setActiveMissionItems()
{
	_phase5_waiting_takeoff_session = false;
	// Phase 5: the effective landing plan is established (or reused) before anything below is
	// converted into a position setpoint, so the overlay further down rewrites the loiter and LAND
	// items against the plan for this cycle rather than against a plan from an earlier one.
	updatePhase5LandingPlan(hrt_absolute_time());

	/* Get mission item that comes after current if available */
	static constexpr size_t max_num_next_items{2u};
	int32_t next_mission_items_index[max_num_next_items];
	size_t num_found_items;

	getNextPositionItems(_mission.current_seq + 1, next_mission_items_index, num_found_items, max_num_next_items);

	mission_item_s next_mission_items[max_num_next_items];
	const dm_item_t mission_dataman_id = static_cast<dm_item_t>(_mission.mission_dataman_id);

	for (size_t i = 0U; i < num_found_items; i++) {
		mission_item_s next_mission_item;
		bool success = _dataman_cache.loadWait(mission_dataman_id, next_mission_items_index[i],
						       reinterpret_cast<uint8_t *>(&next_mission_item), sizeof(next_mission_item), MAX_DATAMAN_LOAD_WAIT);

		if (success) {
			next_mission_items[i] = next_mission_item;

		} else {
			num_found_items = i;
			break;
		}
	}

	/*********************************** handle mission item *********************************************/
	WorkItemType new_work_item_type = WorkItemType::WORK_ITEM_TYPE_DEFAULT;

	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();
	const position_setpoint_s current_setpoint_copy = pos_sp_triplet->current;

	/* Skip VTOL/FW Takeoff item if in air, fixed-wing and didn't start the takeoff already*/
	if ((_mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF || _mission_item.nav_cmd == NAV_CMD_TAKEOFF) &&
	    (_work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT) &&
	    (_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) &&
	    !_land_detected_sub.get().landed) {
		if (setNextMissionItem()) {
			if (!loadCurrentMissionItem()) {
				setEndOfMissionItems();
				return;
			}

		} else {
			setEndOfMissionItems();
			return;
		}
	}

	if (item_contains_position(_mission_item)) {

		handleTakeoff(new_work_item_type, next_mission_items, num_found_items);

		handleLanding(new_work_item_type, next_mission_items, num_found_items);

		// Phase 5: the effective loiter centre and the effective LAND target, written into the
		// working copies of the two uploaded items immediately before they become position
		// setpoints. Applied after the takeoff and landing handlers so it is the last writer of the
		// two positions it owns, and matched by mission index so nothing else can be rewritten.
		// The stored mission is not reachable from here: `_mission_item` and `next_mission_items`
		// are the navigator's own copies of items already read out of the dataman store.
		const Phase5PatternOutcome phase5_outcome =
			applyPhase5LandingOverlay(_mission.current_seq, _mission_item, next_mission_items_index,
						  next_mission_items, num_found_items);

		// Opted in, a landing pattern uploaded, and no validated geometry for it. Converting the item
		// below would fly the uploaded LAND target on the strength of a plan that refused it, and
		// carrying it into `pos_sp_triplet->next` would do the same one item early -- including into
		// the native tangent rewrite, which reads that field. So nothing from the pattern is
		// converted: the mission ends through PX4's own end-of-mission path, which reports the mission
		// finished, and the mode manager turns that into AUTO_LOITER. No landing target is computed
		// here and no second approach is invented; the aircraft holds, and the refusal stays on
		// `phase5_landing_target` for the operator to read.
		if (phase5_outcome == Phase5PatternOutcome::kRefused) {
			holdRefusedPhase5Landing();
			return;
		}

		if (phase5_outcome == Phase5PatternOutcome::kPrepareTakeoff) {
			// The TAKEOFF reaches the unchanged Phase3 ground-alignment path. The
			// uploaded landing pair is withheld until its geometry is actually accepted.
			num_found_items = 0;
		}

		if (phase5_outcome == Phase5PatternOutcome::kWaitForTakeoffSession) {
			_phase5_waiting_takeoff_session = true;
			pos_sp_triplet->previous.valid = false;
			pos_sp_triplet->current.valid = false;
			pos_sp_triplet->current.type = position_setpoint_s::SETPOINT_TYPE_IDLE;
			pos_sp_triplet->next.valid = false;
			_navigator->set_position_setpoint_triplet_updated();
			return;
		}

		// TODO Precision land needs to be refactored: https://github.com/PX4/Firmware/issues/14320
		if (new_work_item_type != WorkItemType::WORK_ITEM_TYPE_PRECISION_LAND) {
			mission_item_to_position_setpoint(_mission_item, &pos_sp_triplet->current);
		}

		// prevent fixed wing lateral guidance from loitering at a waypoint as part of a mission landing if the altitude
		// is not achieved.
		const bool fw_on_mission_landing = _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING
						   && isLanding() &&
						   _mission_item.nav_cmd == NAV_CMD_WAYPOINT;
		const bool mc_landing_after_transition = _vehicle_status_sub.get().vehicle_type ==
				vehicle_status_s::VEHICLE_TYPE_ROTARY_WING && _vehicle_status_sub.get().is_vtol &&
				new_work_item_type == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND;

		if (fw_on_mission_landing || mc_landing_after_transition) {
			pos_sp_triplet->current.alt_acceptance_radius = FLT_MAX;
		}

		// Allow a rotary wing vehicle to decelerate before reaching a wp with a hold time or a timeout
		// This is done by setting the position triplet's next position's valid flag to false,
		// which makes the FlightTask disregard the next position
		// TODO: Setting the next waypoint's validity flag to handle braking / correct waypoint behavior
		// seems hacky, handle this more properly.
		const bool brake_for_hold = _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
					    && (get_time_inside(_mission_item) > FLT_EPSILON || item_has_timeout(_mission_item));

		if (_mission_item.autocontinue && !brake_for_hold) {
			/* try to process next mission item */
			if (num_found_items >= 1u) {
				/* got next mission item, update setpoint triplet */
				mission_item_to_position_setpoint(next_mission_items[0u], &pos_sp_triplet->next);

			} else {
				/* next mission item is not available */
				pos_sp_triplet->next.valid = false;
			}

		} else {
			/* vehicle will be paused on current waypoint, don't set next item */
			pos_sp_triplet->next.valid = false;
		}

	} else if (item_contains_gate(_mission_item)) {
		// The mission item is a gate, let's check if the next item in the list provides
		// a position to go towards.
		//
		// Phase 5: a gate carries no position of its own, so it is the two items *after* it that
		// become setpoints here, and on a mission of CONDITION_GATE -> LOITER_TO_ALT -> LAND those are
		// exactly the two items the geometry owns. Converting them without this call would put the
		// uploaded loiter centre and the uploaded LAND target into the triplet -- accepted geometry or
		// refused, the same uploaded pair either way -- and that is the item the vehicle is flown on:
		// the gate branch's `next` is what the native tangent rewrite and the landing sequence read.
		// So the same decision runs here, before the conversions, and the same hold answers a refusal.
		// Indexed by mission index like the position branch, so on a mission whose landing pattern the
		// gate does not precede, nothing is rewritten and nothing is refused.
		const Phase5PatternOutcome phase5_outcome =
			applyPhase5LandingOverlay(_mission.current_seq, _mission_item, next_mission_items_index,
						  next_mission_items, num_found_items);

		if (phase5_outcome == Phase5PatternOutcome::kRefused) {
			holdRefusedPhase5Landing();
			return;
		}

		if (num_found_items > 0u) {
			// We have a position, convert it to the setpoint and update setpoint triplet
			mission_item_to_position_setpoint(next_mission_items[0u], &pos_sp_triplet->current);
		}

		if (num_found_items >= 2u) {
			/* got next mission item, update setpoint triplet */
			mission_item_to_position_setpoint(next_mission_items[1u], &pos_sp_triplet->next);

		} else {
			pos_sp_triplet->next.valid = false;
		}

	} else if (_mission_item.nav_cmd == NAV_CMD_DELAY) {
		// Invalidate next waypoint to ensure vehicle holds position and doesn't try to track ahead
		pos_sp_triplet->next.valid = false;

	} else {
		handleVtolTransition(new_work_item_type, next_mission_items, num_found_items);
	}

	// Only set the previous position item if the current one really changed
	if ((_work_item_type != WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND) &&
	    !position_setpoint_equal(&pos_sp_triplet->current, &current_setpoint_copy)) {
		pos_sp_triplet->previous = current_setpoint_copy;
	}

	issue_command(_mission_item);

	/* set current work item type */
	_work_item_type = new_work_item_type;

	reset_mission_item_reached();

	if (_mission_type == MissionType::MISSION_TYPE_MISSION) {
		set_mission_result();
	}

	publish_navigator_mission_item(); // for logging
	_navigator->set_position_setpoint_triplet_updated();
}

void Mission::handleTakeoff(WorkItemType &new_work_item_type, mission_item_s next_mission_items[],
			    size_t &num_found_items)
{
	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();

	/* do climb before going to setpoint if needed and not already executing climb */
	/* in fixed-wing this whole block will be ignored and a takeoff item is always propagated */
	if (PX4_ISFINITE(_mission_init_climb_altitude_amsl) &&
	    _work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT) {

		new_work_item_type = WorkItemType::WORK_ITEM_TYPE_CLIMB;

		/* use current mission item as next position item */
		num_found_items = 1u;
		next_mission_items[0u] = _mission_item;
		next_mission_items[0u].nav_cmd = NAV_CMD_WAYPOINT;

		mavlink_log_info(_navigator->get_mavlink_log_pub(), "Climb to %.1f meters above home\t",
				 (double)(_mission_init_climb_altitude_amsl - _navigator->get_home_position()->alt));
		events::send<float>(events::ID("mission_climb_before_start"), events::Log::Info,
				    "Climb to {1:.1m_v} above home", _mission_init_climb_altitude_amsl - _navigator->get_home_position()->alt);

		if (_land_detected_sub.get().landed) {
			_mission_item.nav_cmd = NAV_CMD_TAKEOFF;

		} else {
			_mission_item.nav_cmd = NAV_CMD_LOITER_TO_ALT;
		}

		_mission_item.lat = _global_pos_sub.get().lat;
		_mission_item.lon = _global_pos_sub.get().lon;
		_mission_item.yaw = NAN; // FlightTaskAuto handles yaw directly
		_mission_item.altitude = _mission_init_climb_altitude_amsl;
		_mission_item.altitude_is_relative = false;
		_mission_item.autocontinue = true;
		_mission_item.time_inside = 0.0f;

		_mission_init_climb_altitude_amsl = NAN;

	} else if (_mission_item.nav_cmd == NAV_CMD_TAKEOFF
		   && _work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT
		   && _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) {

		/* if there is no need to do a takeoff but we have a takeoff item, treat is as waypoint */
		_mission_item.nav_cmd = NAV_CMD_WAYPOINT;
		/* ignore yaw here, otherwise it might yaw before heading_sp_update takes over */
		_mission_item.yaw = NAN;

	} else if (_mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF
		   && _work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT) {
		// if the vehicle is already in fixed wing mode then the current mission item
		// will be accepted immediately and the work items will be skipped
		new_work_item_type = WorkItemType::WORK_ITEM_TYPE_CLIMB;


		/* ignore yaw here, otherwise it might yaw before heading_sp_update takes over */
		_mission_item.yaw = NAN;
	}

	/* if we just did a normal takeoff navigate to the actual waypoint now */
	if (_mission_item.nav_cmd == NAV_CMD_TAKEOFF &&
	    _work_item_type == WorkItemType::WORK_ITEM_TYPE_CLIMB) {

		_mission_item.nav_cmd = NAV_CMD_WAYPOINT;
		/* ignore yaw here, otherwise it might yaw before heading_sp_update takes over */
		_mission_item.yaw = NAN;
	}

	/* if we just did a VTOL takeoff, prepare transition */
	if (_mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF &&
	    _work_item_type == WorkItemType::WORK_ITEM_TYPE_CLIMB &&
	    _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING &&
	    !_land_detected_sub.get().landed) {

		/* set yaw setpoint to heading of VTOL_TAKEOFF wp against current position */
		_mission_item.yaw = get_bearing_to_next_waypoint(
					    _global_pos_sub.get().lat, _global_pos_sub.get().lon,
					    _mission_item.lat, _mission_item.lon);

		_mission_item.force_heading = true;

		new_work_item_type = WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING;

		/* set position setpoint to current while aligning */
		_mission_item.lat = _global_pos_sub.get().lat;
		_mission_item.lon = _global_pos_sub.get().lon;
	}

	/* heading is aligned now, prepare transition */
	if (_mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF &&
	    _work_item_type == WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING &&
	    _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING &&
	    !_land_detected_sub.get().landed) {

		/* check if the vtol_takeoff waypoint is on top of us */
		if (do_need_move_to_takeoff()) {
			new_work_item_type = WorkItemType::WORK_ITEM_TYPE_TRANSITION_AFTER_TAKEOFF;
		}

		set_vtol_transition_item(&_mission_item, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW);
		_mission_item.yaw = NAN;

		// keep current setpoints (FW position controller generates wp to track during transition)
		pos_sp_triplet->current.type = position_setpoint_s::SETPOINT_TYPE_POSITION;
	}

	/* takeoff completed and transitioned, move to takeoff wp as fixed wing */
	if (_mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF
	    && _work_item_type == WorkItemType::WORK_ITEM_TYPE_TRANSITION_AFTER_TAKEOFF) {

		new_work_item_type = WorkItemType::WORK_ITEM_TYPE_DEFAULT;
		_mission_item.nav_cmd = NAV_CMD_WAYPOINT;
		_mission_item.autocontinue = true;
		_mission_item.time_inside = 0.0f;
	}
}

void Mission::handleVtolTransition(WorkItemType &new_work_item_type, mission_item_s next_mission_items[],
				   size_t &num_found_items)
{
	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();

	/* turn towards next waypoint before MC to FW transition */
	if (_mission_item.nav_cmd == NAV_CMD_DO_VTOL_TRANSITION
	    && _work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT
	    && new_work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT
	    && _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
	    && !_land_detected_sub.get().landed
	    && (num_found_items > 0u)) {

		new_work_item_type = WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING;

		set_align_mission_item(&_mission_item, &next_mission_items[0u]);

		/* set position setpoint to target during the transition */
		mission_item_to_position_setpoint(next_mission_items[0u], &pos_sp_triplet->current);
	}

	/* yaw is aligned now */
	if (_work_item_type == WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING &&
	    new_work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT) {

		new_work_item_type = WorkItemType::WORK_ITEM_TYPE_DEFAULT;

		pos_sp_triplet->previous = pos_sp_triplet->current;
		// keep current setpoints (FW position controller generates wp to track during transition)
		pos_sp_triplet->current.type = position_setpoint_s::SETPOINT_TYPE_POSITION;
	}
}

void
Mission::save_mission_state()
{
	if (_vehicle_status_sub.get().arming_state == vehicle_status_s::ARMING_STATE_ARMED) {
		// Save only while disarmed, as this is a blocking operation
		_need_mission_save = true;
		return;
	}

	_need_mission_save = false;
	mission_s mission_state = {};

	/* read current state */
	bool success = _dataman_client.readSync(DM_KEY_MISSION_STATE, 0, reinterpret_cast<uint8_t *>(&mission_state),
						sizeof(mission_s));

	if (success) {
		/* data read successfully, check dataman ID and items count */
		if (mission_state.mission_dataman_id == _mission.mission_dataman_id && mission_state.count == _mission.count
		    && mission_state.mission_id == _mission.mission_id) {
			/* navigator may modify only sequence, write modified state only if it changed */
			if (mission_state.current_seq != _mission.current_seq) {
				mission_state = _mission;

				success = _dataman_client.writeSync(DM_KEY_MISSION_STATE, 0, reinterpret_cast<uint8_t *>(&mission_state),
								    sizeof(mission_s));

				if (!success) {

					PX4_ERR("Can't save mission state");
				}
			}
		}

	} else {
		/* invalid data, this must not happen and indicates error in mission publisher */
		mission_state = _mission;

		mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Invalid mission state.\t");
		/* EVENT
		 * @description No mission or storage failure
		 */
		events::send(events::ID("mission_invalid_mission_state"), events::Log::Error, "Invalid mission state");

		/* write modified state only if changed */
		success = _dataman_client.writeSync(DM_KEY_MISSION_STATE, 0, reinterpret_cast<uint8_t *>(&mission_state),
						    sizeof(mission_s));

		if (!success) {

			PX4_ERR("Can't save mission state");
		}
	}
}

// --- Phase 5 landing geometry -------------------------------------------------------------------
//
// The navigator's half of Phase 5. `updatePhase5LandingPlan()` derives and publishes and
// `applyPhase5LandingOverlay()` injects at the mission-item boundary, so the effective targets the
// vehicle flies and the targets reported on `phase5_landing_target` come from one derivation of one
// uploaded pattern.
//
// It is called from three places, and the split is the point. `on_inactive()` covers the ground
// phase, where the Mission mode is not the active one. `on_active()` covers every active cycle, so
// that a change arriving between item transitions -- an estimator origin refresh, which is the one
// that does -- reaches the published targets. `setActiveMissionItems()` covers the item transition
// itself, which is the only cycle on which the effective items are injected.

void
Mission::updatePhase5LandingPlan(uint64_t now)
{
	_phase5_session_record_sub.update();
	const phase5_session_record_s &record = _phase5_session_record_sub.get();

	const Phase5ParamHandles &handles = phase5ParamHandles();

	int32_t enabled_raw{0};
	const bool enabled = phase5ParamGet(handles.enabled, enabled_raw) && (enabled_raw != 0);

	// The land detector, refreshed here rather than read where it is needed. On the active path its
	// other update is in `MissionBase::on_active()`, which runs at the *end* of `Mission::on_active()`
	// -- after this function -- so an unrefreshed read would report the sample the previous cycle left
	// behind, and the decision below turns on it. That later `update()` is not a second read of a
	// different value: this topic is queue 1, the base's calls discard their return value and never
	// consult `.updated()`, so a second `update()` in the cycle finds no new generation and leaves
	// `get()` on the sample taken here.
	_land_detected_sub.update();
	const bool on_ground = _land_detected_sub.get().landed;

	// The flight this plan was derived for. Both fields are the identity `updatePhase5LandingFault()`
	// compares to decide `session_matches`, and the same pair the mode manager's release gate matches
	// the published provenance against before it lets the roll go. The derivation below is the only
	// thing that ever restates them, so an identity change this function cannot see is one that no
	// derivation will carry: the published target would name a flight that no longer exists, with
	// nothing left for the gate to release against.
	const bool identity_changed = (record.armed_session_id != _phase5_plan_armed_session_id)
				      || (_mission.mission_id != _phase5_plan_mission_id);

	// A plan describes one armed session of one uploaded mission. Either changing means it was
	// derived for a different flight -- the captures belong to another pre-Arm position, or the
	// loiter/LAND pair the effective targets were solved for is no longer the one in the mission --
	// so the lock is dropped and the geometry is derived again rather than carried across.
	//
	// On the ground that is also what a release waits on: the gate holds the roll until a verdict for
	// the new identity has been derived, so a re-upload before takeoff releases on the geometry
	// derived from the upload that is actually loaded, and nothing from the previous attempt is
	// carried into the next one.
	//
	// In the air it is the opposite, because there is no next attempt to set up. The identity that
	// moved is the identity of the geometry this flight was released on, and the aircraft is flying
	// it, so deriving again would not establish a geometry -- it would replace the accepted one, and
	// replacing it is exactly how the loss stops being reported: the restated identity makes
	// `session_matches` true again, and the policy's latch, which fires on an accepted geometry that
	// has become unusable, never forms. The lock, the geometry, the `accepted_ever` latch and the
	// fault state are therefore all kept, the provenance published with the target keeps naming the
	// flight rather than the record that replaced it, and the fault evaluation below sees an accepted
	// geometry it cannot use and answers it: a hold in the air, a go-around on a LAND leg before the
	// flare.
	//
	// The land detector decides which of those two this is, and it is not an arbitrary choice of
	// signal: `phase5LandingPhase()` reads this same subscription to separate `Phase::OnGround`, where
	// the policy holds the release and commands nothing, from the phases in which it may command, and
	// the release gate reads it to decide that a vehicle still on the runway is its own to hold.
	// Sharing it is what keeps the three consistent -- there is then no window in which this function
	// treats an aircraft as in flight while the policy treats it as grounded and refuses to answer, or
	// the reverse -- and it holds through the takeoff roll, where PX4's fixed-wing detector reports
	// `landed` until the runway-takeoff state passes CLIMBOUT.
	//
	// The opt-in is not part of that judgement. Clearing `P5G_EN` is an operator action rather than a
	// change of flight identity, and the fault policy goes out of scope the moment it is cleared, so
	// it drops the plan whatever the aircraft is doing instead of preserving anything.
	if (_phase5_plan_locked
	    && (!enabled
		|| (identity_changed && on_ground))) {
		_phase5_plan_locked = false;
		_phase5_plan = runwaytakeoff::Phase5LandingPlan::Plan{};
		// The identity fields are restated by the derivation below, in the same call, before anything
		// is published -- so there is no window in which a dropped lock leaves a stale identity
		// standing. Restating them there rather than zeroing them here is what keeps the published
		// provenance describing the flight the *verdict* belongs to, refused or accepted.

		// A fault describes one flight. The fault latch and the "this flight was released on a
		// validated geometry" latch are dropped with the lock, because the lock is only dropped to set
		// a different flight up -- an identity that changed while the aircraft was on the ground, or an
		// opt-in that was cleared -- and a fault that outlived that would command an abort in a flight
		// whose geometry was never lost.
		_phase5_accepted_ever = false;
		_phase5_fault_state = runwaytakeoff::Phase5LandingFault::State{};
		_phase5_fault_verdict = runwaytakeoff::Phase5LandingFault::Verdict{};
		_phase5_fault_command = 0;
		_phase5_fault_command_started_us = 0;
		_phase5_fault_command_count = 0;
		_phase5_fault_ack_received = false;
		_phase5_fault_ack_accepted = false;
		_phase5_fault_alarm_sent = false;
		_phase5_fault_alarm_severity = 0;
		_phase5_fault_hold_altitude_m = NAN;
		_phase5_fault_land_altitude_m = NAN;
		_phase5_fault_hold_datum_available = false;
		_phase5_fault_hold_lat_deg = NAN;
		_phase5_fault_hold_lon_deg = NAN;
	}

	// Unlocked means derived, and with the opt-in off the lock is never taken (it is set only for an
	// enabled acceptance), so a default `P5G_EN=0` flight in Mission mode derives once per active cycle
	// rather than once per item transition. That is two cached mission-item loads and a pure
	// derivation -- bounded, and the price of the entry point above; it is recorded here so the cost is
	// not a surprise to whoever next reads a profile. With the feature on, the lock is taken on the
	// first acceptance and every cycle after it takes the cheap path below.
	if (!_phase5_plan_locked) {
		runwaytakeoff::Phase5LandingPlan::Inputs inputs{};
		inputs.enabled = enabled;
		inputs.now_us = now;

		// The session the captures belong to. Read from the topic PX4 publishes, never restated by
		// this caller: the derivation's whole input-identity argument is that the two captures and
		// the origin they were taken in come from one attested session, and a navigator that
		// synthesized any of those fields would be asserting an identity it cannot attest to.
		readPhase5SessionRecord(record, inputs.record);

		// The uploaded landing pattern: the LAND item the mission declares and the position item
		// immediately before it. `land_index` is the uploaded LAND item's own index, published by
		// the mission interface as soon as the mission is uploaded rather than only once the mission
		// is running, which is what lets the geometry be established before ground release. The
		// predecessor is taken as `land_index - 1` and its nav_cmd is left to the derivation: a
		// mission whose LAND item is not preceded by the LOITER_TO_ALT the geometry needs is refused
		// with that specific reason rather than reported as having no landing pattern at all.
		const int32_t land_index = _mission.land_index;
		runwaytakeoff::Phase5LandingPlan::Item land{};
		runwaytakeoff::Phase5LandingPlan::Item loiter{};

		if ((land_index > 0) && (land_index < static_cast<int32_t>(_mission.count))) {
			loadMissionItemForPhase5(land_index, land);
			loadMissionItemForPhase5(land_index - 1, loiter);
		}

		inputs.land = land;
		inputs.loiter = loiter;
		inputs.pattern_present = land.present && (land.nav_cmd == NAV_CMD_LAND);

		// The live home altitude and its own validity flag, never the planned home: a home-relative
		// item altitude converted with a home altitude the estimator has not established would put
		// the approach on a datum that does not exist.
		inputs.home_altitude_valid = _navigator->home_alt_valid();
		inputs.home_altitude_amsl_m = static_cast<double>(_navigator->get_home_position()->alt);

		// The glide-slope bound the mode manager clamps the approach against at runtime. Left NaN
		// when it cannot be read, which the derivation refuses as an unusable glide slope rather
		// than silently substituting the parameter's default for the value the airframe is flying.
		float fw_lnd_ang_deg{NAN};

		if (phase5ParamGet(handles.fw_lnd_ang, fw_lnd_ang_deg)) {
			inputs.fw_lnd_ang_deg = static_cast<double>(fw_lnd_ang_deg);
		}

		readPhase5Declarations(inputs.declared);

		_phase5_plan = runwaytakeoff::Phase5LandingPlan::build(inputs);

		// The flight this verdict was derived for, restated on every derivation rather than only on
		// an accepted one. It is published with the verdict and is what a consumer holding the verdict
		// compares against the flight in front of it, so a refusal has to carry it too: a refusal that
		// arrived without an identity would be indistinguishable from the previous session's verdict,
		// which is the confusion the binding exists to prevent -- and which would silence the refusal
		// alarm, the one surface that tells the operator what to fix.
		_phase5_plan_armed_session_id = record.armed_session_id;
		_phase5_plan_mission_id = _mission.mission_id;
		_phase5_plan_boot_nonce = record.px4_boot_nonce;
		_phase5_plan_handoff_timestamp = record.handoff_timestamp;

		// Locked on the first acceptance. The captures the plan was derived from are only fresh for
		// `Limits::input_ttl_us` after the handoff, and the mission is flown for minutes, so
		// re-deriving in flight would refuse a geometry that was already validated on the ground and
		// already released. The lock is what makes "validated before release" also mean "still valid
		// after release".
		if (enabled && _phase5_plan.valid) {
			_phase5_plan_locked = true;
			// The latch the fault policy reads. Set only for an opt-in acceptance, so a plan derived
			// while the feature is off -- which can carry `valid == true` for inspection while nothing
			// derived from it is flown -- cannot later be reported as a target that was lost.
			_phase5_accepted_ever = true;
		}
	}

	_phase5_plan_published = true;
	publishPhase5LandingTarget(now);
}

void
Mission::readPhase5Declarations(runwaytakeoff::Phase5LandingPlan::Declared &declared) const
{
	const Phase5ParamHandles &handles = phase5ParamHandles();

	int32_t runway_declared{0};
	int32_t clearance_declared{0};
	int32_t limits_declared{0};

	declared.runway_declared = phase5ParamGet(handles.runway_declared, runway_declared) && (runway_declared != 0);
	declared.clearance_declared = phase5ParamGet(handles.clearance_declared, clearance_declared) && (clearance_declared != 0);
	declared.limits_declared = phase5ParamGet(handles.limits_declared, limits_declared) && (limits_declared != 0);

	// The rectangle anchor is carried as a 1e7-scaled integer, exactly as MAVLink carries a
	// latitude, so it keeps centimetre resolution instead of the ~1 m a float parameter would round
	// it to. Every other declaration is a length or an angle, where a float is exact enough.
	int32_t anchor_latitude_scaled{0};
	int32_t anchor_longitude_scaled{0};

	if (phase5ParamGet(handles.runway_latitude, anchor_latitude_scaled)) {
		declared.runway_anchor_latitude_deg = anchor_latitude_scaled * 1e-7;
	}

	if (phase5ParamGet(handles.runway_longitude, anchor_longitude_scaled)) {
		declared.runway_anchor_longitude_deg = anchor_longitude_scaled * 1e-7;
	}

	float value{NAN};

	if (phase5ParamGet(handles.runway_heading, value)) {
		declared.runway_heading_deg = value;
	}

	if (phase5ParamGet(handles.runway_length, value)) {
		declared.runway_length_m = value;
	}

	if (phase5ParamGet(handles.runway_width, value)) {
		declared.runway_width_m = value;
	}

	if (phase5ParamGet(handles.runway_lateral_margin, value)) {
		declared.runway_lateral_margin_m = value;
	}

	if (phase5ParamGet(handles.runway_longitudinal_margin, value)) {
		declared.runway_longitudinal_margin_m = value;
	}

	if (phase5ParamGet(handles.runway_rollout, value)) {
		declared.required_rollout_m = value;
	}

	if (phase5ParamGet(handles.clearance_elevation, value)) {
		declared.clearance_max_corridor_elevation_m = value;
	}

	if (phase5ParamGet(handles.clearance_zone, value)) {
		declared.clearance_touchdown_zone_m = value;
	}

	if (phase5ParamGet(handles.clearance_required, value)) {
		declared.clearance_required_m = value;
	}

	if (phase5ParamGet(handles.limits_separation, value)) {
		declared.minimum_separation_m = value;
	}

	if (phase5ParamGet(handles.limits_approach, value)) {
		declared.maximum_approach_length_m = value;
	}
}

bool
Mission::loadMissionItemForPhase5(int32_t index, runwaytakeoff::Phase5LandingPlan::Item &item)
{
	if ((index < 0) || (index >= static_cast<int32_t>(_mission.count))) {
		return false;
	}

	mission_item_s stored{};
	const dm_item_t mission_dataman_id = static_cast<dm_item_t>(_mission.mission_dataman_id);

	// The same cache the mission itself loads through, and the same blocking wait, so a miss here
	// is a real absence from the store rather than a transient one.
	if (!_dataman_cache.loadWait(mission_dataman_id, index, reinterpret_cast<uint8_t *>(&stored), sizeof(stored),
				     MAX_DATAMAN_LOAD_WAIT)) {
		return false;
	}

	// Read-only: the stored item is copied out and never written back. Radius, altitude, yaw,
	// nav_cmd and the flags are carried to the adapter exactly as uploaded.
	item.present = true;
	item.index = index;
	item.nav_cmd = static_cast<int32_t>(stored.nav_cmd);
	item.latitude_deg = stored.lat;
	item.longitude_deg = stored.lon;
	item.loiter_radius_m = stored.loiter_radius;
	item.altitude_m = stored.altitude;
	item.altitude_is_relative = stored.altitude_is_relative;
	item.loiter_exit_xtrack = stored.loiter_exit_xtrack;
	item.force_heading = stored.force_heading;

	return true;
}

Mission::Phase5PatternOutcome
Mission::applyPhase5LandingOverlay(int32_t current_index, mission_item_s &current_item,
				   const int32_t next_mission_items_index[], mission_item_s next_mission_items[],
				   size_t num_found_items)
{
	// Two different reasons not to write, and they must not share a branch.
	//
	// A refusal is the operator having opted in and the derivation having rejected the landing this
	// mission uploads. Leaving the items as uploaded is not enough there: the caller converts whatever
	// the item holds into a position setpoint, so an untouched LAND item is the uploaded landing
	// target being flown by a plan that refused it. The ground-release gate catches that while the
	// vehicle is still on the ground; a vehicle that is already airborne -- or one whose mission was
	// replaced after the release dropped the plan lock -- reaches this line instead, and the caller
	// has to be told, which is what the outcome is for.
	if (runwaytakeoff::Phase5LandingPlan::uploadedLandingPatternBlocked(_phase5_plan.enabled,
			_phase5_plan.pattern_present, _phase5_plan.valid)) {
		// Initial ground alignment must run before its accepted heading can validate the
		// landing plan. This is preparation only: no unvalidated lookahead is converted,
		// and the mode manager still checks geometry and Commander before takeoff roll.
		const auto &record = _phase5_session_record_sub.get();
		const uint64_t now = hrt_absolute_time();
		int32_t alignment_enabled{0};
		int32_t runway_takeoff_enabled{0};
		const bool initial_takeoff = current_index == 0 && current_item.nav_cmd == NAV_CMD_TAKEOFF
			&& _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING
			&& _land_detected_sub.get().landed
			&& _phase5_plan.reason == runwaytakeoff::LandingGeometry::REASON_SESSION_INVALID
			&& record.protocol_version == phase5_session_record_s::PROTOCOL_VERSION
			&& record.timestamp != 0 && record.timestamp <= now && now - record.timestamp <= 500000
			&& (record.state == phase5_session_record_s::STATE_IDLE
			    || record.state == phase5_session_record_s::STATE_ARMED)
			&& (record.reason == phase5_session_record_s::REASON_NONE
			    || record.reason == phase5_session_record_s::REASON_REARM)
			&& !record.handoff_valid
			&& phase5ParamGet(param_find("G3_ALIGN_EN"), alignment_enabled) && alignment_enabled == 1
			&& phase5ParamGet(param_find("RWTO_TKOFF"), runway_takeoff_enabled) && runway_takeoff_enabled == 1;

		if (initial_takeoff && record.state == phase5_session_record_s::STATE_ARMED
		    && record.pre_arm_valid && record.origin_valid) {
			_phase5_takeoff_session_wait_started = 0;
			return Phase5PatternOutcome::kPrepareTakeoff;
		}

		// Commander can activate Mission before the manager publishes the Arm edge.
		// Idle records intentionally contain no frozen pre-Arm capture. Wait without
		// commanding alignment or ending the mission, then re-read the actual record.
		if (initial_takeoff && record.state == phase5_session_record_s::STATE_IDLE
		    && record.reason == phase5_session_record_s::REASON_NONE
		    && _navigator->get_vstatus()->arming_state == vehicle_status_s::ARMING_STATE_ARMED) {
			if (_phase5_takeoff_session_wait_started == 0) {
				_phase5_takeoff_session_wait_started = now;
			}

			if (now >= _phase5_takeoff_session_wait_started
			    && now - _phase5_takeoff_session_wait_started <= 500000) {
				return Phase5PatternOutcome::kWaitForTakeoffSession;
			}
		}

		_phase5_takeoff_session_wait_started = 0;

		return Phase5PatternOutcome::kRefused;
	}

	// Not opted in, or no landing pattern uploaded: the upload is flown exactly as it was uploaded.
	// This is the whole content of `P5G_EN=0`, and it is also the reason the two cases above could not
	// be collapsed into one -- here, rewriting nothing is the correct behaviour.
	if (!_phase5_plan.enabled || !_phase5_plan.valid || !_phase5_plan.overlay.applied) {
		return Phase5PatternOutcome::kFlyUploadUnchanged;
	}

	const int32_t loiter_index = _phase5_plan.geometry.loiter_index;
	const int32_t land_index = _phase5_plan.geometry.land_index;

	// Matched by mission index, not by position in the list. The list of next items is as long as
	// the mission happens to make it, and an index that is not in it is simply not rewritten here;
	// it will be when the item becomes current. An item that is not one of the two the geometry was
	// solved for is never touched, at any index.
	if (current_index == loiter_index) {
		writeEffectiveLoiterItem(current_item, _phase5_plan.overlay.loiter);

	} else if (current_index == land_index) {
		writeEffectiveLandItem(current_item, _phase5_plan.overlay.land);
	}

	for (size_t i = 0; i < num_found_items; i++) {
		if (next_mission_items_index[i] == loiter_index) {
			writeEffectiveLoiterItem(next_mission_items[i], _phase5_plan.overlay.loiter);

		} else if (next_mission_items_index[i] == land_index) {
			writeEffectiveLandItem(next_mission_items[i], _phase5_plan.overlay.land);
		}
	}

	return Phase5PatternOutcome::kApplied;
}

void
Mission::holdRefusedPhase5Landing()
{
	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();

	// What the hold is *on* is the one thing that still has to be chosen. `setEndOfMissionItems()`
	// ends the mission but it takes the hold's coordinate from whatever setpoint is already being
	// carried, and prefers it when it is a loiter or a position. On this path that carried setpoint
	// came from the pattern that was just refused -- a refusal is reached precisely because nothing
	// rewrote the items, so the live setpoint is the uploaded loiter centre. Holding it would fly the
	// vehicle to a point inside the geometry the operator was just told is not being flown: a partial
	// adoption of the thing that was refused, which is the failure this path exists to prevent.
	// Withdrawing the carried setpoint first makes the end-of-mission path fall back to the vehicle's
	// own position, which owes nothing to the refused upload. The vehicle stays where it is and the
	// mission still ends. Only the two fields that path reads are cleared; the coordinate itself is
	// replaced wholesale by `setLoiterItemFromCurrentPosition()`, so there is nothing left of it to
	// fly.
	pos_sp_triplet->current.valid = false;
	pos_sp_triplet->current.type = position_setpoint_s::SETPOINT_TYPE_IDLE;

	mavlink_log_critical(_navigator->get_mavlink_log_pub(),
			     "Phase 5 landing geometry refused (%s): holding, not flying the uploaded landing\t",
			     runwaytakeoff::Phase5LandingPlan::reasonToken(_phase5_plan.reason));
	setEndOfMissionItems();
}

void
Mission::publishPhase5LandingTarget(uint64_t now)
{
	const runwaytakeoff::LandingGeometry::Result &geometry = _phase5_plan.geometry;

	phase5_landing_target_s target{};
	target.timestamp = now;
	target.protocol_version = phase5_landing_target_s::PROTOCOL_VERSION;

	target.reason = _phase5_plan.reason;
	strncpy(target.reason_token, runwaytakeoff::Phase5LandingPlan::reasonToken(_phase5_plan.reason),
		sizeof(target.reason_token) - 1);

	target.enabled = _phase5_plan.enabled;
	target.pattern_present = _phase5_plan.pattern_present;
	target.valid = _phase5_plan.valid;
	target.locked = _phase5_plan_locked;

	target.armed_session_id = _phase5_plan_armed_session_id;
	target.px4_boot_nonce = _phase5_plan_boot_nonce;
	target.handoff_timestamp = _phase5_plan_handoff_timestamp;
	// The mission the verdict was derived for. A re-upload inside one armed session keeps the session
	// but changes this, so the two together are what a consumer has to match against.
	target.mission_id = _phase5_plan_mission_id;

	target.loiter_index = _phase5_plan.loiter_index;
	target.land_index = _phase5_plan.land_index;

	target.uploaded_loiter_latitude_deg = _phase5_plan.uploaded_loiter_latitude_deg;
	target.uploaded_loiter_longitude_deg = _phase5_plan.uploaded_loiter_longitude_deg;
	target.uploaded_land_latitude_deg = _phase5_plan.uploaded_land_latitude_deg;
	target.uploaded_land_longitude_deg = _phase5_plan.uploaded_land_longitude_deg;

	// The derivation leaves every geometric output NaN on a refusal, which is exactly the value
	// this topic is documented to carry when `valid` is false. Nothing is defaulted here.
	target.effective_loiter_latitude_deg = geometry.loiter_center_latitude_deg;
	target.effective_loiter_longitude_deg = geometry.loiter_center_longitude_deg;
	target.effective_tangent_latitude_deg = geometry.tangent_latitude_deg;
	target.effective_tangent_longitude_deg = geometry.tangent_longitude_deg;
	target.effective_land_latitude_deg = geometry.land_latitude_deg;
	target.effective_land_longitude_deg = geometry.land_longitude_deg;

	// The accepted targets are held in WGS84 above and the plan is locked, so a local-origin refresh
	// cannot move them -- but it does move where they are in the estimator's frame, and these three
	// pairs are published as positions rather than as history. The reprojection is the plan's, not
	// this function's: it is the adapter's translation and it is executed on the host by the plan's
	// own suite, so what a refresh does to the published pair is decided in one place. The record is
	// read here rather than passed in because this runs on every publish cycle and it is the record
	// current on *this* cycle that says which frame the vehicle is in -- a record captured once at
	// derivation time would describe the frame of a flight that has since been re-anchored.
	// `updatePhase5LandingPlan()` refreshed this subscription on the way here, so `get()` is this
	// cycle's record rather than the previous one's.
	runwaytakeoff::Phase5LandingPlan::Record record_view{};
	readPhase5SessionRecord(_phase5_session_record_sub.get(), record_view);

	const runwaytakeoff::Phase5LandingPlan::PublishedLocal local =
		runwaytakeoff::Phase5LandingPlan::publishedLocalTargets(geometry, record_view);

	target.local_frame = static_cast<uint8_t>(local.frame);
	target.origin_refresh_count = local.origin_refresh_count;

	target.tangent_north_m = static_cast<float>(local.tangent.north_m);
	target.tangent_east_m = static_cast<float>(local.tangent.east_m);
	target.loiter_center_north_m = static_cast<float>(local.loiter_center.north_m);
	target.loiter_center_east_m = static_cast<float>(local.loiter_center.east_m);
	target.land_north_m = static_cast<float>(local.land.north_m);
	target.land_east_m = static_cast<float>(local.land.east_m);

	target.loiter_moved = _phase5_plan.overlay.loiter_moved;
	target.land_moved = _phase5_plan.overlay.land_moved;

	target.loiter_radius_m = geometry.preserved_loiter_radius_m;
	target.loiter_counter_clockwise = geometry.loiter_counter_clockwise;
	target.loiter_altitude_m = geometry.preserved_loiter_altitude_m;
	target.land_altitude_m = geometry.preserved_land_altitude_m;
	target.loiter_exit_xtrack = geometry.loiter_exit_xtrack;
	target.force_heading = geometry.force_heading;

	target.approach_length_m = geometry.approach_length_m;
	target.approach_height_m = geometry.approach_height_m;
	target.glideslope_ratio = geometry.glide_slope;
	target.approach_bearing_deg = math::degrees(geometry.approach_bearing_rad);
	target.course_error_deg = math::degrees(geometry.course_error_rad);
	target.runway_heading_error_deg = math::degrees(geometry.runway_heading_error_rad);
	target.rollout_available_m = geometry.rollout_available_m;

	_phase5_landing_target_pub.publish(target);
}

// --- Phase 5 landing faults ----------------------------------------------------------------------
//
// The release gate answers "may this flight start"; the mission-item boundary answers "may this item
// be converted". Neither answers "the flight already started on a validated geometry and the
// attestation behind it is gone", which is the state this half covers. `Phase5LandingFault` holds
// the policy; everything below is the adapter between it and PX4, and it deliberately contains no
// branch logic of its own -- every decision about which action, which attempt and what to report is
// made in the pure unit and executed on the host by its snapshot test.
//
// Three properties of the adapter are worth stating, because each is a place a plausible shortcut
// would be unsafe:
//
//   * **A command is a request.** `vehicle_command` is published and then forgotten; what the policy
//     acts on is the *observation* that PX4 performed it. The observations are the landing
//     controller's own abort status and the navigator's own converted item, never the publication
//     itself -- see `phase5FaultTransitionProven()`.
//
//   * **The command is native, and the altitude is native.** The hold is `VEHICLE_CMD_DO_REPOSITION`
//     with `param2 = 1`, exactly the command and the mode-switch flag `MissionBase::do_abort_landing()`
//     sends, and its altitude floor is `MIS_LND_ABRT_ALT` -- the same parameter that function adds to
//     the LAND altitude. Nothing here invents a clearance or a setpoint. The go-around is
//     `VEHICLE_CMD_DO_GO_AROUND`, which fw_mode_manager already turns into an operator abort, and the
//     indefinite loiter is the one `MissionBase::do_abort_landing()` writes when it sees that status.
//     The fault policy triggers PX4's existing landing-abort pathway; it does not reimplement it.
//
//   * **The monitor is not a mode.** It runs inside the Mission mode's own cycle and issues commands
//     through the navigator, so RTL, the native go-around, manual control and the emergency paths are
//     all still reached exactly as they were. Nothing is intercepted, and nothing is suppressed.

uint64_t
Mission::phase5AbortWatchdogUs()
{
	const Phase5ParamHandles &handles = phase5ParamHandles();

	float seconds{0.f};

	// An unreadable parameter leaves the bound unresolved rather than substituting a number:
	// `P5G_ABRT_WDOG` defaults to 0 with the documented meaning "no measured transition latency", and
	// a failed read is not evidence of a measurement.
	if (!phase5ParamGet(handles.abrt_wdog, seconds) || !PX4_ISFINITE(seconds) || (seconds <= 0.f)) {
		return 0;
	}

	return static_cast<uint64_t>(seconds * 1e6f);
}

bool
Mission::phase5InApprovedChain()
{
	const vehicle_status_s &vstatus = _vehicle_status_sub.get();

	return (vstatus.arming_state == vehicle_status_s::ARMING_STATE_ARMED)
	       && ((vstatus.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION)
		   || (vstatus.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF));
}

runwaytakeoff::Phase5LandingFault::Phase
Mission::phase5LandingPhase(uint64_t now)
{
	using Phase = runwaytakeoff::Phase5LandingFault::Phase;

	if (_land_detected_sub.get().landed) {
		return Phase::OnGround;
	}

	// The flare flag the fixed-wing landing controller publishes. It is the point of no return in
	// PX4's own model -- `updateLandingAbortStatus()` refuses every automatic abort criterion once it
	// is set -- so it decides whether a go-around is still available, and it is read from the
	// controller rather than inferred from altitude or from a timer held here. Freshness matters:
	// `flaring` is a latched member of that controller and the topic outlives the landing, so a stale
	// status is treated as no status.
	position_controller_landing_status_s landing_status{};

	const bool landing_status_fresh = _phase5_landing_status_sub.copy(&landing_status)
					  && (landing_status.timestamp > 0)
					  && (now >= landing_status.timestamp)
					  && ((now - landing_status.timestamp) < kPhase5LandingStatusTtlUs);

	if (landing_status_fresh && landing_status.flaring) {
		return Phase::Flaring;
	}

	// A fault that has already been decided keeps its own phase through the transitions it is waiting
	// on. The reposition it asked for moves the vehicle out of the mission, and dropping the phase at
	// that moment would leave the request reported as unconfirmed forever.
	if (_phase5_fault_state.latched) {
		const position_setpoint_triplet_s *triplet = _navigator->get_position_setpoint_triplet();

		if ((_mission_item.nav_cmd == NAV_CMD_LAND)
		    || (triplet->current.valid && (triplet->current.type == position_setpoint_s::SETPOINT_TYPE_LAND))) {
			return Phase::LandActive;
		}

		return Phase::Airborne;
	}

	// Nothing latched: the policy only looks at flights that are still being flown by the mission the
	// accepted geometry belongs to. Outside that, a session record going invalid is an RTL, a mode
	// switch, a manual takeover or a disarm -- the operator -- and answering the operator's own
	// intervention with a landing-abort command would be this policy fighting the person flying the
	// aircraft. The preserved pathways are preserved by not being monitored.
	if (!phase5InApprovedChain()) {
		return Phase::None;
	}

	const position_setpoint_triplet_s *triplet = _navigator->get_position_setpoint_triplet();

	if ((_mission_item.nav_cmd == NAV_CMD_LAND)
	    || (triplet->current.valid && (triplet->current.type == position_setpoint_s::SETPOINT_TYPE_LAND))) {
		return Phase::LandActive;
	}

	return Phase::Airborne;
}

bool
Mission::phase5FaultTransitionProven(uint64_t now)
{
	const position_setpoint_triplet_s *triplet = _navigator->get_position_setpoint_triplet();

	switch (_phase5_fault_state.action) {
	case runwaytakeoff::Phase5LandingFault::ACTION_REQUEST_HOLD: {
			// Everything here is the vehicle's own state rather than this policy's intent: the
			// clearance the hold was built against could be established at all, PX4 accepted the
			// reposition, it switched to the hold, and the setpoint it is holding is a loiter at the
			// commanded horizontal position and at or above the commanded altitude.
			//
			// The clearance term is the one that cannot be inferred from the rest. With the LAND
			// altitude unreadable the hold is still commanded -- at the vehicle's own altitude, which
			// stays the safe direction -- but nothing then says that altitude clears the landing site,
			// and a loiter satisfying the command is not evidence that it does. That case stays
			// operator-required until the clearance can be established.
			//
			// Altitude and position are both checked against the commanded datum rather than for
			// equality, for the same reason: holding higher, or on a loiter whose centre lands a few
			// metres off the requested point, is not a failure of the abort -- it is the same abort
			// flown from where the aircraft actually was. What the position term rules out is the
			// failure the other terms cannot see: a loiter setpoint *already* installed, on the leg
			// before the fault, satisfying everything else while proving nothing about the requested
			// hold. That setpoint is centred on the mission's loiter item, which the tolerance is sized
			// to be nowhere near. The datum is the stored one, not a fresh read of the subscription --
			// the command is compared against what was commanded, not against where the aircraft has
			// drifted to since.
			return _phase5_fault_hold_datum_available
			       && _phase5_fault_ack_accepted
			       && (_vehicle_status_sub.get().nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER)
			       && triplet->current.valid
			       && (triplet->current.type == position_setpoint_s::SETPOINT_TYPE_LOITER)
			       && PX4_ISFINITE(triplet->current.alt)
			       && PX4_ISFINITE(_phase5_fault_hold_altitude_m)
			       && (triplet->current.alt >= (_phase5_fault_hold_altitude_m - kPhase5AltitudeToleranceM))
			       && PX4_ISFINITE(triplet->current.lat)
			       && PX4_ISFINITE(triplet->current.lon)
			       && PX4_ISFINITE(_phase5_fault_hold_lat_deg)
			       && PX4_ISFINITE(_phase5_fault_hold_lon_deg)
			       && (get_distance_to_next_waypoint(triplet->current.lat, triplet->current.lon,
								 _phase5_fault_hold_lat_deg, _phase5_fault_hold_lon_deg)
				   <= kPhase5HoldPositionToleranceM);
		}

	case runwaytakeoff::Phase5LandingFault::ACTION_REQUEST_GO_AROUND: {
			// The landing controller's abort status *and* the indefinite loiter the navigator's abort
			// turns the LAND item into. The status alone only says PX4 agreed to abort; the item is what
			// says the LAND leg was actually replaced, which is the transition the plan asks for.
			position_controller_landing_status_s landing_status{};

			const bool aborted = _phase5_landing_status_sub.copy(&landing_status)
					     && (landing_status.timestamp > 0)
					     && (now >= landing_status.timestamp)
					     && ((now - landing_status.timestamp) < kPhase5LandingStatusTtlUs)
					     && (landing_status.abort_status
						 > position_controller_landing_status_s::NOT_ABORTED);

			return aborted
			       && (_mission_item.nav_cmd == NAV_CMD_LOITER_UNLIMITED)
			       && triplet->current.valid
			       && (triplet->current.type == position_setpoint_s::SETPOINT_TYPE_LOITER);
		}

	default:
		return false;
	}
}

void
Mission::pollPhase5FaultCommandAck()
{
	// Drained rather than sampled, so an ack that arrived while another mode was active is not left in
	// the queue to confirm the *next* attempt. Matched on the command and on issue time: an ack for a
	// go-around published by some other caller, or for the previous attempt, is not evidence about
	// this one.
	unsigned ack_updates = 0;

	while (_phase5_command_ack_sub.updated() && (ack_updates < vehicle_command_ack_s::ORB_QUEUE_LENGTH)) {
		ack_updates++;

		vehicle_command_ack_s ack{};

		if (!_phase5_command_ack_sub.copy(&ack)) {
			break;
		}

		if ((_phase5_fault_command != 0)
		    && (ack.command == _phase5_fault_command)
		    && (ack.timestamp >= _phase5_fault_command_started_us)) {
			_phase5_fault_ack_received = true;
			_phase5_fault_ack_accepted = (ack.result == vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
		}
	}
}

bool
Mission::loadMissionItemByIndex(int32_t index, mission_item_s &item)
{
	if ((index < 0) || (index >= static_cast<int32_t>(_mission.count))) {
		return false;
	}

	const dm_item_t mission_dataman_id = static_cast<dm_item_t>(_mission.mission_dataman_id);

	return _dataman_cache.loadWait(mission_dataman_id, index, reinterpret_cast<uint8_t *>(&item), sizeof(item),
				       MAX_DATAMAN_LOAD_WAIT);
}

void
Mission::issuePhase5FaultCommand(const runwaytakeoff::Phase5LandingFault::Verdict &verdict, uint64_t now)
{
	vehicle_command_s cmd{};

	// The altitudes the hold is built from, reported on the status whether or not the datum could be
	// established. `datum_available` is what says which of the two cases the operator is looking at:
	// with the LAND altitude unreadable the command is still sent, at the vehicle's own altitude,
	// because holding where the aircraft already is remains the safe direction -- but no clearance
	// above the landing site is claimed for it.
	_phase5_fault_land_altitude_m = NAN;
	_phase5_fault_hold_datum_available = false;
	_phase5_fault_hold_altitude_m = NAN;
	_phase5_fault_hold_lat_deg = NAN;
	_phase5_fault_hold_lon_deg = NAN;

	// Where the vehicle is now, read once. `updatePhase5LandingFault()` refreshed this subscription on
	// the way in, so it is this cycle's sample rather than the one the base class pulled last time
	// round; reading it once is what stops the commanded coordinate and the datum the transition proof
	// compares against from being two different samples of the same topic.
	const vehicle_global_position_s &global_pos = _global_pos_sub.get();
	const float current_alt = global_pos.alt;

	if (verdict.action == runwaytakeoff::Phase5LandingFault::ACTION_REQUEST_HOLD) {
		float land_alt{NAN};
		mission_item_s land_item{};

		if (loadMissionItemByIndex(_mission.land_index, land_item) && (land_item.nav_cmd == NAV_CMD_LAND)) {
			const float item_alt = get_absolute_altitude_for_item(land_item);

			if (PX4_ISFINITE(item_alt)) {
				land_alt = item_alt;
			}
		}

		// `max(land + clearance, current)`, which is the expression `MissionBase::do_abort_landing()`
		// uses for the same hold. The clearance is `MIS_LND_ABRT_ALT`, the native parameter the
		// navigator's own abort adds to the LAND altitude -- not a number chosen here.
		float hold_alt = current_alt;

		if (PX4_ISFINITE(land_alt) && PX4_ISFINITE(current_alt)) {
			hold_alt = math::max(land_alt + _navigator->get_landing_abort_min_alt(), current_alt);
			_phase5_fault_hold_datum_available = true;
		}

		_phase5_fault_land_altitude_m = land_alt;
		_phase5_fault_hold_altitude_m = hold_alt;

		cmd.command = vehicle_command_s::VEHICLE_CMD_DO_REPOSITION;
		cmd.param1 = -1.f; // default speed
		cmd.param2 = 1.f;  // switch the mode, not merely move the setpoint

		// The vehicle's own position, which is what "hold at the current horizontal position" means.
		// The coordinates are the navigator's own global estimate, the same source
		// `do_abort_landing()` uses for its `max()` against the current altitude.
		cmd.param5 = global_pos.lat;
		cmd.param6 = global_pos.lon;
		cmd.param7 = hold_alt;

		// The same coordinate, kept as the datum the transition proof compares the installed loiter
		// against. It is copied from the command rather than re-read so the two cannot drift apart: a
		// hold can only be confirmed against the place it was actually requested at.
		_phase5_fault_hold_lat_deg = cmd.param5;
		_phase5_fault_hold_lon_deg = cmd.param6;

	} else if (verdict.action == runwaytakeoff::Phase5LandingFault::ACTION_REQUEST_GO_AROUND) {
		// The go-around itself is unchanged MAVLink: fw_mode_manager turns it into an operator landing
		// abort, and the navigator's own `do_abort_landing()` then writes the indefinite loiter at
		// `MIS_LND_ABRT_ALT` above the LAND item and rewinds the mission. PX4's handler reads none of
		// the parameters -- the abort altitude is the parameter's, not this command's -- so param1
		// carries the altitude for the log rather than as an instruction.
		float land_alt{NAN};
		mission_item_s land_item{};

		if (loadMissionItemByIndex(_mission.land_index, land_item) && (land_item.nav_cmd == NAV_CMD_LAND)) {
			const float item_alt = get_absolute_altitude_for_item(land_item);

			if (PX4_ISFINITE(item_alt)) {
				land_alt = item_alt;
			}
		}

		_phase5_fault_land_altitude_m = land_alt;
		_phase5_fault_hold_datum_available = PX4_ISFINITE(land_alt);

		if (PX4_ISFINITE(land_alt)) {
			_phase5_fault_hold_altitude_m = land_alt + _navigator->get_landing_abort_min_alt();
		}

		cmd.command = vehicle_command_s::VEHICLE_CMD_DO_GO_AROUND;
		cmd.param2 = runwaytakeoff::Phase5GoAroundGuard::SOURCE_MARKER;
		cmd.param1 = _phase5_fault_hold_altitude_m;

	} else {
		// No action reaches here: the policy only sets `issue_command` for the two commanded branches.
		// Guarding anyway keeps a future action from silently publishing a zeroed command.
		return;
	}

	_navigator->publish_vehicle_command(cmd);

	_phase5_fault_command = cmd.command;
	_phase5_fault_command_started_us = now;
	_phase5_fault_ack_received = false;
	_phase5_fault_ack_accepted = false;

	if (_phase5_fault_command_count < UINT8_MAX) {
		_phase5_fault_command_count++;
	}
}

void
Mission::updatePhase5LandingFault(uint64_t now)
{
	// The inputs this cycle's decision reads that nothing else refreshes before this point: the fault
	// monitor runs first so the overlay below routes on a current verdict, which means it cannot rely
	// on the base class having updated these already.
	//
	// `MissionBase::on_active()` is where all three of the subscriptions below are refreshed on the
	// active path, and it runs at the *end* of `Mission::on_active()`, after this function -- so each
	// of them would otherwise report the sample the previous cycle left behind. The global position is
	// not a formality there: `issuePhase5FaultCommand()` builds the hold's latitude, longitude and
	// altitude out of it, so a hold commanded against a one-cycle-old sample holds at the position the
	// vehicle *was*, not the one it is, and the operator is told the abort is at the current position
	// when it is not. Refreshing them here is invisible to the base's own later read: its `update()`
	// calls discard the return value, it never calls `.updated()`, and every one of these topics is
	// queue 1 -- so a second `update()` in the same cycle finds no new generation, returns false, and
	// leaves `get()` on the newest sample.
	//
	// The session record is the one that is not merely early but *unbounded*: its only other `update()`
	// is in `updatePhase5LandingPlan()`, which on the active path runs from `setActiveMissionItems()`
	// -- the first feasibility check, and then only when the mission advances to another item. On a
	// held loiter or a landing leg that never advances there is no such cycle, so a subscription
	// refreshed only there reports the record as it stood when the previous item was reached. That
	// would make the whole post-release policy blind to the exact event it exists for: an attestation
	// withdrawn in flight, which by definition arrives between item transitions.
	// (`updatePhase5LandingPlan()` also runs at the top of `on_active()`, which closes the same gap for
	// the *publish*; this update stays because the fault verdict is evaluated here, before the base
	// class has done anything, and must not read a record the previous cycle left behind.)
	_vehicle_status_sub.update();
	_land_detected_sub.update();
	_global_pos_sub.update();
	_phase5_session_record_sub.update();

	pollPhase5FaultCommandAck();

	const Phase5ParamHandles &handles = phase5ParamHandles();

	int32_t enabled_raw{0};
	const bool enabled = phase5ParamGet(handles.enabled, enabled_raw) && (enabled_raw != 0);

	// Out of scope for good: the operator opted out, or the mission carries no landing pattern at all.
	// Neither is a fault and neither has anything to carry across, so the latch goes with the opt-in.
	if (!enabled || !_phase5_plan.pattern_present) {
		_phase5_fault_state = runwaytakeoff::Phase5LandingFault::State{};
		_phase5_fault_verdict = runwaytakeoff::Phase5LandingFault::Verdict{};
		publishPhase5LandingFault(now);
		return;
	}

	runwaytakeoff::Phase5LandingFault::Inputs inputs{};
	inputs.enabled = true;
	inputs.pattern_present = true;
	inputs.accepted_ever = _phase5_accepted_ever;

	const phase5_session_record_s &record = _phase5_session_record_sub.get();
	inputs.target_valid = _phase5_plan.valid;
	inputs.session_valid = record.valid;
	inputs.session_matches = (record.armed_session_id == _phase5_plan_armed_session_id)
				 && (record.px4_boot_nonce == _phase5_plan_boot_nonce)
				 && (_mission.mission_id == _phase5_plan_mission_id);

	inputs.phase = phase5LandingPhase(now);
	inputs.watchdog_bound_us = phase5AbortWatchdogUs();
	inputs.command_ack_received = _phase5_fault_ack_received;
	inputs.command_ack_accepted = _phase5_fault_ack_accepted;
	inputs.transition_proven = phase5FaultTransitionProven(now);

	_phase5_fault_verdict = runwaytakeoff::Phase5LandingFault::evaluate(inputs, now, _phase5_fault_state);

	if (_phase5_fault_verdict.issue_command) {
		issuePhase5FaultCommand(_phase5_fault_verdict, now);
	}

	// The alarm is edge-triggered, and it re-fires when the severity rises, so a fault that becomes
	// unconfirmed after being commanded is reported at the moment it becomes true rather than only
	// once at the start. A latched warning is not repeated every cycle: the status topic carries it,
	// and an operator who is being told the same thing fifty times a second stops reading.
	const uint8_t severity = _phase5_fault_verdict.severity;

	if (_phase5_fault_verdict.fault && (severity != _phase5_fault_alarm_severity)) {
		_phase5_fault_alarm_sent = true;
		_phase5_fault_alarm_severity = severity;

		if (severity == runwaytakeoff::Phase5LandingFault::SEVERITY_CRITICAL) {
			mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Phase 5 landing fault (%s): %s\t",
					     runwaytakeoff::Phase5LandingFault::reasonToken(_phase5_fault_verdict.reason),
					     runwaytakeoff::Phase5LandingFault::reasonText(_phase5_fault_verdict.reason));

		} else {
			mavlink_log_info(_navigator->get_mavlink_log_pub(), "Phase 5 landing fault (%s): %s\t",
					 runwaytakeoff::Phase5LandingFault::reasonToken(_phase5_fault_verdict.reason),
					 runwaytakeoff::Phase5LandingFault::reasonText(_phase5_fault_verdict.reason));
		}

	} else if (!_phase5_fault_verdict.fault) {
		_phase5_fault_alarm_sent = false;
		_phase5_fault_alarm_severity = 0;
	}

	publishPhase5LandingFault(now);
}

void
Mission::publishPhase5LandingFault(uint64_t now)
{
	const runwaytakeoff::Phase5LandingFault::Verdict &verdict = _phase5_fault_verdict;

	phase5_landing_fault_s fault{};
	fault.timestamp = now;
	fault.protocol_version = phase5_landing_fault_s::PROTOCOL_VERSION;

	fault.fault = verdict.fault;
	fault.enabled = _phase5_plan.enabled;
	fault.pattern_present = _phase5_plan.pattern_present;
	fault.accepted_ever = _phase5_accepted_ever;

	const phase5_session_record_s &record = _phase5_session_record_sub.get();
	fault.usable_now = _phase5_plan.valid && record.valid
			   && (record.armed_session_id == _phase5_plan_armed_session_id)
			   && (record.px4_boot_nonce == _phase5_plan_boot_nonce)
			   && (_mission.mission_id == _phase5_plan_mission_id);

	fault.phase = static_cast<uint8_t>(verdict.phase);
	strncpy(fault.phase_token, runwaytakeoff::Phase5LandingFault::phaseToken(verdict.phase),
		sizeof(fault.phase_token) - 1);

	fault.action = verdict.action;
	strncpy(fault.action_token, runwaytakeoff::Phase5LandingFault::actionToken(verdict.action),
		sizeof(fault.action_token) - 1);

	fault.severity = verdict.severity;
	strncpy(fault.severity_token, runwaytakeoff::Phase5LandingFault::severityToken(verdict.severity),
		sizeof(fault.severity_token) - 1);

	fault.cause = verdict.cause;
	strncpy(fault.cause_token, runwaytakeoff::Phase5LandingFault::reasonToken(verdict.cause),
		sizeof(fault.cause_token) - 1);

	fault.reason = verdict.reason;
	strncpy(fault.reason_token, runwaytakeoff::Phase5LandingFault::reasonToken(verdict.reason),
		sizeof(fault.reason_token) - 1);

	fault.operator_required = verdict.operator_required;
	fault.point_of_no_return = verdict.point_of_no_return;

	fault.issue_command = verdict.issue_command;
	fault.retry = verdict.retry;

	fault.transition = static_cast<uint8_t>(verdict.transition);
	strncpy(fault.transition_token, runwaytakeoff::Phase5LandingFault::transitionToken(verdict.transition),
		sizeof(fault.transition_token) - 1);

	fault.attempts = verdict.attempts;
	fault.elapsed_us = verdict.elapsed_us;

	const uint64_t bound_us = phase5AbortWatchdogUs();
	fault.watchdog_bound_s = static_cast<float>(bound_us) / 1e6f;
	fault.watchdog_unresolved = verdict.watchdog_unresolved;

	fault.abort_clearance_m = static_cast<float>(_navigator->get_landing_abort_min_alt());
	fault.hold_altitude_m = _phase5_fault_hold_altitude_m;
	fault.land_altitude_m = _phase5_fault_land_altitude_m;
	fault.hold_altitude_datum_available = _phase5_fault_hold_datum_available;

	fault.command_count = _phase5_fault_command_count;

	fault.armed_session_id = _phase5_plan_armed_session_id;
	fault.px4_boot_nonce = _phase5_plan_boot_nonce;
	fault.mission_id = _phase5_plan_mission_id;

	_phase5_landing_fault_pub.publish(fault);
}
