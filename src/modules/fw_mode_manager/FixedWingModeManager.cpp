#include "runway_takeoff/Phase5GoAroundGuard.h"
/****************************************************************************
 *
 *   Copyright (c) 2013-2025 PX4 Development Team. All rights reserved.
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

#include "FixedWingModeManager.hpp"

#include <cmath>
#include <px4_platform_common/events.h>
#include <uORB/topics/longitudinal_control_configuration.h>

// Phase 5 post-landed evidence is admitted by `Phase5Evidence`, in `runway_takeoff/`, and by nothing
// else. The gate is deliberately *not* a reuse of Phase 3's `GroundAlignment::acceptRequest()`: the
// two answer different questions about different messages. Phase 3 asks whether a pre-takeoff
// alignment request may drive the nose wheel on the ground; Phase 5 asks whether a post-landed
// rollout heading may drive it after the flight is down. They are bound to different identities --
// a boot nonce against an armed flight session -- and they arrive on different MAVLink messages and
// uORB topics on purpose, so that neither can be drained as the other. Reusing Phase 3's predicate
// here would put a takeoff-alignment request and a rollout heading through one acceptance path,
// which is exactly the coupling the goal's Phase 3 isolation constraint forbids.
//
// The gate is host-executable, like the rollout arbiter it feeds, so its rules are run by a suite
// rather than only read out of this file. See `test/phase5_evidence_admission_test.py`.

using math::radians;

using matrix::Dcmf;
using matrix::Eulerf;
using matrix::Quatf;
using matrix::Vector2f;
using matrix::Vector2d;
using matrix::Vector3f;
using matrix::wrap_pi;

ModuleBase::Descriptor FixedWingModeManager::desc{task_spawn, custom_command, print_usage};

const fixed_wing_lateral_setpoint_s empty_lateral_control_setpoint = {.timestamp = 0, .course = NAN, .airspeed_direction = NAN, .lateral_acceleration = NAN};
const fixed_wing_longitudinal_setpoint_s empty_longitudinal_control_setpoint = {.timestamp = 0, .altitude = NAN, .height_rate = NAN, .equivalent_airspeed = NAN, .pitch_direct = NAN, .throttle_direct = NAN};

FixedWingModeManager::FixedWingModeManager() :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers),
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")),
	_launchDetector(this),
	_runway_takeoff(this)
#ifdef CONFIG_FIGURE_OF_EIGHT
	, _figure_eight(_directional_guidance, _wind_vel)
#endif // CONFIG_FIGURE_OF_EIGHT
{
	// limit to 50 Hz
	_local_pos_sub.set_interval_ms(20);

	_pos_ctrl_landing_status_pub.advertise();
	_launch_detection_status_pub.advertise();
	_landing_gear_pub.advertise();
	_flaps_setpoint_pub.advertise();
	_spoilers_setpoint_pub.advertise();
	_fixed_wing_lateral_guidance_status_pub.advertise();
	_fixed_wing_runway_control_pub.advertise();

	parameters_update();
}

FixedWingModeManager::~FixedWingModeManager()
{
	perf_free(_loop_perf);
}

bool
FixedWingModeManager::init()
{
	if (!_local_pos_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void
FixedWingModeManager::parameters_update()
{
	updateParams();
	_phase3_ground_alignment_configured = _phase3_ground_alignment_configured || _param_g3_align_en.get();

	_directional_guidance.setPeriod(_param_npfg_period.get());
	_directional_guidance.setDamping(_param_npfg_damping.get());
	_directional_guidance.enablePeriodLB(_param_npfg_en_period_lb.get());
	_directional_guidance.enablePeriodUB(_param_npfg_en_period_ub.get());
	_directional_guidance.setRollTimeConst(_param_npfg_roll_time_const.get());
	_directional_guidance.setSwitchDistanceMultiplier(_param_npfg_switch_distance_multiplier.get());
	_directional_guidance.setPeriodSafetyFactor(_param_npfg_period_safety_factor.get());
}

void
FixedWingModeManager::vehicle_control_mode_poll()
{
	if (_control_mode_sub.updated()) {
		const bool was_armed = _control_mode.flag_armed;

		if (_control_mode_sub.copy(&_control_mode)) {

			// reset state when arming
			if (!was_armed && _control_mode.flag_armed) {
				reset_takeoff_state();
				reset_landing_state();
			}
		}
	}
}

void
FixedWingModeManager::vehicle_command_poll()
{
	vehicle_command_s vehicle_command;

	while (_vehicle_command_sub.update(&vehicle_command)) {
		if (vehicle_command.command == vehicle_command_s::VEHICLE_CMD_DO_GO_AROUND) {
			// An automatic request may have queued before flare and arrived after it.
			// Refuse only the Phase5-owned request; operator go-arounds remain native.
			if (runwaytakeoff::Phase5GoAroundGuard::refuse(vehicle_command.param2,
					vehicle_command.from_external, _flare_states.flaring)) {
				continue;
			}

			// Only abort landing before point of no return (horizontal and vertical). The three
			// conditions and the criterion they produce are `LandingAbort`'s, so the same decision is
			// executed by `test/phase5_navigator_landing_binding_harness.cpp` against the command the
			// landing-fault policy actually emitted -- which a restatement here could not establish.
			if (runwaytakeoff::LandingAbort::goAroundAbortsLanding(_control_mode.flag_control_auto_enabled,
					_position_setpoint_current_valid,
					_pos_sp_triplet.current.type)) {

				updateLandingAbortStatus(position_controller_landing_status_s::ABORTED_BY_OPERATOR);
			}

		} else if (vehicle_command.command == vehicle_command_s::VEHICLE_CMD_DO_CHANGE_SPEED) {

			if ((static_cast<uint8_t>(lroundf(vehicle_command.param1)) == vehicle_command_s::SPEED_TYPE_AIRSPEED)) {
				if (vehicle_command.param2 > FLT_EPSILON) {	// param2 is an equivalent airspeed setpoint
					if (_control_mode_current == FW_POSCTRL_MODE_AUTO) {
						_pos_sp_triplet.current.cruising_speed = vehicle_command.param2;

					} else if (_control_mode_current == FW_POSCTRL_MODE_MANUAL_ALTITUDE
						   || _control_mode_current == FW_POSCTRL_MODE_MANUAL_POSITION) {
						_commanded_manual_airspeed_setpoint = vehicle_command.param2;
					}

				}
			}

		}
	}
}

void
FixedWingModeManager::airspeed_poll()
{
	airspeed_validated_s airspeed_validated;

	if (_param_fw_use_airspd.get() && _airspeed_validated_sub.update(&airspeed_validated)) {

		// do not use synthetic airspeed as it's for the use here not reliable enough
		if (PX4_ISFINITE(airspeed_validated.calibrated_airspeed_m_s)
		    && airspeed_validated.airspeed_source != airspeed_validated_s::SOURCE_SYNTHETIC) {

			_airspeed_eas = airspeed_validated.calibrated_airspeed_m_s;
		}

		_time_airspeed_last_valid = airspeed_validated.timestamp;
	}

	// no airspeed updates for one second --> declare invalid
	// this flag is used for some logic like: exiting takeoff, flaps retraction
	_airspeed_valid = hrt_elapsed_time(&_time_airspeed_last_valid) < 1_s;
}

void
FixedWingModeManager::wind_poll(const hrt_abstime now)
{
	if (_wind_sub.updated()) {
		wind_s wind;
		_wind_sub.update(&wind);

		// assumes wind is valid if finite
		_wind_valid = PX4_ISFINITE(wind.windspeed_north)
			      && PX4_ISFINITE(wind.windspeed_east);

		_time_wind_last_received = now;

		_wind_vel(0) = wind.windspeed_north;
		_wind_vel(1) = wind.windspeed_east;

	} else {
		// invalidate wind estimate usage (and correspondingly NPFG, if enabled) after subscription timeout
		_wind_valid = _wind_valid && (now - _time_wind_last_received) < WIND_EST_TIMEOUT;
	}

	if (!_wind_valid) {
		_wind_vel(0) = 0.f;
		_wind_vel(1) = 0.f;
	}
}

void
FixedWingModeManager::manual_control_setpoint_poll()
{
	_sticks.checkAndUpdateStickInputs();

	_manual_control_setpoint_for_height_rate = _sticks.getPitch();
	_manual_control_setpoint_for_airspeed = _sticks.getThrottleZeroCentered();

	if (_param_fw_pos_stk_conf.get() & STICK_CONFIG_SWAP_STICKS_BIT) {
		/* Alternate stick allocation (similar concept as for multirotor systems:
		 * demanding up/down with the throttle stick, and move faster/break with the pitch one.
		 */

		_manual_control_setpoint_for_height_rate = -_sticks.getThrottleZeroCentered();
		_manual_control_setpoint_for_airspeed = _sticks.getPitch();
	}
}

void
FixedWingModeManager::vehicle_attitude_poll()
{
	vehicle_attitude_s vehicle_attitude;

	if (_vehicle_attitude_sub.update(&vehicle_attitude)) {
		_attitude_timestamp = vehicle_attitude.timestamp;
		vehicle_angular_velocity_s angular_velocity{};
		_vehicle_angular_velocity_sub.copy(&angular_velocity);
		const Vector3f rates{angular_velocity.xyz};

		Dcmf R{Quatf(vehicle_attitude.q)};

		// if the vehicle is a tailsitter we have to rotate the attitude by the pitch offset
		// between multirotor and fixed wing flight
		if (_vehicle_status.is_vtol_tailsitter) {
			const Dcmf R_offset{Eulerf{0.f, M_PI_2_F, 0.f}};
			R = R * R_offset;

			_yawrate = rates(0);

		} else {
			_yawrate = rates(2);
		}

		const Eulerf euler_angles(R);
		_yaw = euler_angles(2);
		_pitch = euler_angles(1);

		const Vector3f body_acceleration = R.transpose() * Vector3f{_local_pos.ax, _local_pos.ay, _local_pos.az};
		_body_acceleration_x = body_acceleration(0);

		const Vector3f body_velocity = R.transpose() * Vector3f{_local_pos.vx, _local_pos.vy, _local_pos.vz};
		_body_velocity_x = body_velocity(0);
	}
}

void FixedWingModeManager::vehicle_attitude_setpoint_poll()
{
	vehicle_attitude_setpoint_s vehicle_attitude_setpoint;

	if (_vehicle_attitude_setpoint_sub.update(&vehicle_attitude_setpoint)) {
		_throttle = vehicle_attitude_setpoint.thrust_body[0];
	}
}

float
FixedWingModeManager::get_manual_airspeed_setpoint()
{
	float manual_airspeed_setpoint = NAN;

	if (_param_fw_pos_stk_conf.get() & STICK_CONFIG_ENABLE_AIRSPEED_SP_MANUAL_BIT) {
		// neutral throttle corresponds to trim airspeed
		manual_airspeed_setpoint = math::interpolateNXY(_manual_control_setpoint_for_airspeed,
		{-1.f, 0.f, 1.f},
		{_param_fw_airspd_min.get(), _param_fw_airspd_trim.get(), _param_fw_airspd_max.get()});

	} else if (PX4_ISFINITE(_commanded_manual_airspeed_setpoint)) {
		// override stick by commanded airspeed
		manual_airspeed_setpoint = _commanded_manual_airspeed_setpoint;
	}

	return manual_airspeed_setpoint;
}

void
FixedWingModeManager::landing_status_publish()
{
	position_controller_landing_status_s pos_ctrl_landing_status = {};

	pos_ctrl_landing_status.lateral_touchdown_offset = _lateral_touchdown_position_offset;
	pos_ctrl_landing_status.flaring = _flare_states.flaring;
	pos_ctrl_landing_status.abort_status = _landing_abort_status;
	pos_ctrl_landing_status.timestamp = hrt_absolute_time();

	_pos_ctrl_landing_status_pub.publish(pos_ctrl_landing_status);
}

void
FixedWingModeManager::updateLandingAbortStatus(const uint8_t new_abort_status)
{
	// Prevent automatic aborts if already flaring, but allow manual aborts. The guard, the
	// announce-on-change rule and the clamp are `LandingAbort`'s; see its header for why the operator's
	// criterion is exempt from the flare guard and what that exemption means for a policy that chooses
	// not to use it.
	if (runwaytakeoff::LandingAbort::accepted(_flare_states.flaring, new_abort_status)) {

		// only announce changes
		if (runwaytakeoff::LandingAbort::announced(_landing_abort_status, new_abort_status)) {

			switch (new_abort_status) {
			case (position_controller_landing_status_s::ABORTED_BY_OPERATOR): {
					events::send(events::ID("fixedwing_position_control_landing_abort_status_operator_abort"), events::Log::Critical,
						     "Landing aborted by operator");
					break;
				}

			case (position_controller_landing_status_s::TERRAIN_NOT_FOUND): {
					events::send(events::ID("fixedwing_position_control_landing_abort_status_terrain_not_found"), events::Log::Critical,
						     "Landing aborted: terrain measurement not found");
					break;
				}

			case (position_controller_landing_status_s::TERRAIN_TIMEOUT): {
					events::send(events::ID("fixedwing_position_control_landing_abort_status_terrain_timeout"), events::Log::Critical,
						     "Landing aborted: terrain estimate timed out");
					break;
				}

			default: {
					events::send(events::ID("fixedwing_position_control_landing_abort_status_unknown_criterion"), events::Log::Critical,
						     "Landing aborted: unknown criterion");
				}
			}
		}

		_landing_abort_status = runwaytakeoff::LandingAbort::carried(new_abort_status);
		landing_status_publish();
	}
}

float
FixedWingModeManager::getManualHeightRateSetpoint()
{
	float height_rate_setpoint = 0.f;

	if (_manual_control_setpoint_for_height_rate >= FLT_EPSILON) {
		height_rate_setpoint = math::interpolate<float>(math::deadzone(_manual_control_setpoint_for_height_rate,
				       kStickDeadBand), 0, 1.f, 0.f, -_param_sinkrate_target.get());

	} else {
		height_rate_setpoint = math::interpolate<float>(math::deadzone(_manual_control_setpoint_for_height_rate,
				       kStickDeadBand), -1., 0.f, _param_climbrate_target.get(), 0.f);
	}

	return height_rate_setpoint;
}

void
FixedWingModeManager::updateManualTakeoffStatus()
{
	if (!_completed_manual_takeoff) {
		const bool at_controllable_airspeed = _airspeed_eas > _param_fw_airspd_min.get()
						      || !_airspeed_valid;
		const bool is_hovering = _vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
					 && _control_mode.flag_armed;
		_completed_manual_takeoff = (!_landed && at_controllable_airspeed) || is_hovering;
	}
}

void
FixedWingModeManager::set_control_mode_current(const hrt_abstime &now)
{
	/* only run position controller in fixed-wing mode and during transitions for VTOL */
	if (_vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING && !_vehicle_status.in_transition_mode) {
		_control_mode_current = FW_POSCTRL_MODE_OTHER;
		return; // do not publish the setpoint
	}

	const FW_POSCTRL_MODE previous_position_control_mode = _control_mode_current;

	_skipping_takeoff_detection = false;
	const bool doing_backtransition = _vehicle_status.in_transition_mode && !_vehicle_status.in_transition_to_fw;

	if (_control_mode.flag_control_offboard_enabled && _position_setpoint_current_valid
	    && _control_mode.flag_control_position_enabled) {
		if (PX4_ISFINITE(_pos_sp_triplet.current.vx) && PX4_ISFINITE(_pos_sp_triplet.current.vy)
		    && PX4_ISFINITE(_pos_sp_triplet.current.vz)) {
			// Offboard position with velocity setpoints
			_control_mode_current = FW_POSCTRL_MODE_AUTO_PATH;
			return;

		} else {
			// Offboard position setpoint only
			_control_mode_current = FW_POSCTRL_MODE_AUTO;
			return;
		}

	} else if ((_control_mode.flag_control_auto_enabled && _control_mode.flag_control_position_enabled)
		   && _position_setpoint_current_valid) {

		// Enter this mode only if the current waypoint has valid 3D position setpoints.

		if (doing_backtransition) {
			_control_mode_current = FW_POSCTRL_MODE_TRANSITION_TO_HOVER_LINE_FOLLOW;

		} else if (_pos_sp_triplet.current.type == position_setpoint_s::SETPOINT_TYPE_TAKEOFF) {

			if (_vehicle_status.is_vtol && _vehicle_status.in_transition_mode) {
				_control_mode_current = FW_POSCTRL_MODE_AUTO;

				// in this case we want the waypoint handled as a position setpoint -- a submode in control_auto()
				_pos_sp_triplet.current.type = position_setpoint_s::SETPOINT_TYPE_POSITION;

			} else {
				_control_mode_current = _local_pos.xy_valid ? FW_POSCTRL_MODE_AUTO_TAKEOFF : FW_POSCTRL_MODE_AUTO_TAKEOFF_NO_NAV;

				if (previous_position_control_mode != FW_POSCTRL_MODE_AUTO_TAKEOFF_NO_NAV
				    && previous_position_control_mode != FW_POSCTRL_MODE_AUTO_TAKEOFF && !_landed) {
					// skip takeoff detection when switching from any other mode, auto or manual,
					// while already in air.
					// TODO: find a better place for / way of doing this
					_skipping_takeoff_detection = true;
				}
			}

		} else if (_pos_sp_triplet.current.type == position_setpoint_s::SETPOINT_TYPE_LAND) {

			// Use _position_setpoint_previous_valid to determine if landing should be straight or circular.
			// Straight landings are currently only possible in Missions, and there the previous WP
			// is valid, and circular ones are used outside of Missions, as the land mode sets prev_valid=false.
			if (_position_setpoint_previous_valid) {
				_control_mode_current = FW_POSCTRL_MODE_AUTO_LANDING_STRAIGHT;

			} else {
				_control_mode_current = FW_POSCTRL_MODE_AUTO_LANDING_CIRCULAR;
			}

		} else {
			_control_mode_current = FW_POSCTRL_MODE_AUTO;
		}

	} else if (_control_mode.flag_control_auto_enabled && _control_mode.flag_control_position_enabled
		   && (_pos_sp_triplet.current.type == position_setpoint_s::SETPOINT_TYPE_IDLE)) {

		// A setpoint of type IDLE can be published by Navigator without a valid position, and is handled here in FW_POSCTRL_MODE_AUTO.
		if (doing_backtransition) {
			_control_mode_current = FW_POSCTRL_MODE_TRANSITION_TO_HOVER_HEADING_HOLD;

		} else {
			_control_mode_current = FW_POSCTRL_MODE_AUTO;
		}

	} else if (_control_mode.flag_control_auto_enabled && _control_mode.flag_control_position_enabled
		   && (_pos_sp_triplet.current.type == position_setpoint_s::SETPOINT_TYPE_LAND)) {

		if (doing_backtransition) {
			_control_mode_current = FW_POSCTRL_MODE_TRANSITION_TO_HOVER_HEADING_HOLD;

		} else {
			// Only circular landing are supported when LAND is sent without valid position
			_control_mode_current = FW_POSCTRL_MODE_AUTO_LANDING_CIRCULAR;
		}

	} else if (_control_mode.flag_control_auto_enabled
		   && _control_mode.flag_control_climb_rate_enabled
		   && _control_mode.flag_armed // only enter this modes if armed, as pure failsafe modes
		   && !_control_mode.flag_control_position_enabled) {

		// failsafe modes engaged if position estimate is invalidated

		if (previous_position_control_mode != FW_POSCTRL_MODE_AUTO_ALTITUDE
		    && previous_position_control_mode != FW_POSCTRL_MODE_AUTO_CLIMBRATE) {
			// reset timer the first time we switch into this mode
			_time_in_fixed_bank_loiter = now;
		}

		if (doing_backtransition) {
			// we handle loss of position control during backtransition as a special case
			_control_mode_current = FW_POSCTRL_MODE_TRANSITION_TO_HOVER_HEADING_HOLD;

		} else if (hrt_elapsed_time(&_time_in_fixed_bank_loiter) < (_param_nav_gpsf_lt.get() * 1_s)
			   && !_vehicle_status.in_transition_mode) {
			if (previous_position_control_mode != FW_POSCTRL_MODE_AUTO_ALTITUDE) {
				// Need to init because last loop iteration was in a different mode
				events::send(events::ID("fixedwing_position_control_fb_loiter"), events::Log::Critical,
					     "Start loiter with fixed bank angle");
			}

			_control_mode_current = FW_POSCTRL_MODE_AUTO_ALTITUDE;

		} else {
			if (previous_position_control_mode != FW_POSCTRL_MODE_AUTO_CLIMBRATE && !_vehicle_status.in_transition_mode) {
				events::send(events::ID("fixedwing_position_control_descend"), events::Log::Critical, "Start descending");
			}

			_control_mode_current = FW_POSCTRL_MODE_AUTO_CLIMBRATE;
		}


	} else if (_control_mode.flag_control_manual_enabled && _control_mode.flag_control_position_enabled) {
		if (previous_position_control_mode != FW_POSCTRL_MODE_MANUAL_POSITION) {
			/* Need to init because last loop iteration was in a different mode */
			_hdg_hold_yaw = _yaw; // yaw is not controlled, so set setpoint to current yaw
			_hdg_hold_enabled = false; // this makes sure the waypoints are reset below
			_yaw_lock_engaged = false;
		}

		_control_mode_current = FW_POSCTRL_MODE_MANUAL_POSITION;

	} else if (_control_mode.flag_control_manual_enabled && _control_mode.flag_control_altitude_enabled) {

		_control_mode_current = FW_POSCTRL_MODE_MANUAL_ALTITUDE;

	} else {
		_control_mode_current = FW_POSCTRL_MODE_OTHER;
	}
}

void
FixedWingModeManager::update_in_air_states(const hrt_abstime now)
{
	/* reset flag when airplane landed */
	if (_landed) {
		_completed_manual_takeoff = false;
	}
}

void
FixedWingModeManager::move_position_setpoint_for_vtol_transition(position_setpoint_s &current_sp)
{
	// TODO: velocity, altitude, or just a heading hold position mode should be used for this, not position
	// shifting hacks

	if (_vehicle_status.in_transition_to_fw) {

		if (!PX4_ISFINITE(_transition_waypoint(0))) {
			double lat_transition, lon_transition;

			// Create a virtual waypoint HDG_HOLD_DIST_NEXT meters in front of the vehicle which the path navigation controller can track
			// during the transition. Use the current yaw setpoint to determine the transition heading, as that one in turn
			// is set to the transition heading by Navigator, or current yaw if setpoint is not valid.
			const float transition_heading = PX4_ISFINITE(current_sp.yaw) ? current_sp.yaw : _yaw;
			waypoint_from_heading_and_distance(_current_latitude, _current_longitude, transition_heading, HDG_HOLD_DIST_NEXT,
							   &lat_transition,
							   &lon_transition);

			_transition_waypoint(0) = lat_transition;
			_transition_waypoint(1) = lon_transition;
		}

		current_sp.lat = _transition_waypoint(0);
		current_sp.lon = _transition_waypoint(1);

	} else {
		/* reset transition waypoint, will be set upon entering front transition */
		_transition_waypoint(0) = static_cast<double>(NAN);
		_transition_waypoint(1) = static_cast<double>(NAN);
	}
}

void
FixedWingModeManager::control_auto(const float control_interval, const Vector2d &curr_pos,
				   const Vector2f &ground_speed, const position_setpoint_s &pos_sp_prev, const position_setpoint_s &pos_sp_curr,
				   const position_setpoint_s &pos_sp_next)
{
	position_setpoint_s current_sp = pos_sp_curr;
	move_position_setpoint_for_vtol_transition(current_sp);

	const uint8_t position_sp_type = handle_setpoint_type(current_sp, pos_sp_next);

	_position_sp_type = position_sp_type;

	if (position_sp_type == position_setpoint_s::SETPOINT_TYPE_LOITER
	    || current_sp.type == position_setpoint_s::SETPOINT_TYPE_LOITER) {
#ifdef CONFIG_FIGURE_OF_EIGHT

		if (current_sp.loiter_pattern == position_setpoint_s::LOITER_TYPE_FIGUREEIGHT) {
			publishFigureEightStatus(current_sp);

		} else
#endif // CONFIG_FIGURE_OF_EIGHT
		{
			publishOrbitStatus(current_sp);
		}
	}

	switch (position_sp_type) {
	case position_setpoint_s::SETPOINT_TYPE_IDLE: {
			control_idle();
			break;
		}

	case position_setpoint_s::SETPOINT_TYPE_POSITION:
		control_auto_position(control_interval, curr_pos, ground_speed, pos_sp_prev, current_sp);
		break;

	case position_setpoint_s::SETPOINT_TYPE_VELOCITY:
		control_auto_velocity(control_interval, curr_pos, ground_speed, current_sp);
		break;

	case position_setpoint_s::SETPOINT_TYPE_LOITER:
#ifdef CONFIG_FIGURE_OF_EIGHT
		if (current_sp.loiter_pattern == position_setpoint_s::LOITER_TYPE_FIGUREEIGHT) {
			controlAutoFigureEight(control_interval, curr_pos, ground_speed, current_sp);

		} else
#endif // CONFIG_FIGURE_OF_EIGHT
		{
			control_auto_loiter(control_interval, curr_pos, ground_speed, current_sp, pos_sp_next);

		}

		break;
	}

#ifdef CONFIG_FIGURE_OF_EIGHT

	/* reset loiter state */
	if ((position_sp_type != position_setpoint_s::SETPOINT_TYPE_LOITER) ||
	    ((position_sp_type == position_setpoint_s::SETPOINT_TYPE_LOITER) &&
	     (current_sp.loiter_pattern != position_setpoint_s::LOITER_TYPE_FIGUREEIGHT))) {
		_figure_eight.resetPattern();
	}

#endif // CONFIG_FIGURE_OF_EIGHT

	if (!_vehicle_status.in_transition_to_fw) {
		publishLocalPositionSetpoint(current_sp);
	}
}

void FixedWingModeManager::control_idle()
{
	const hrt_abstime  now = hrt_absolute_time();
	fixed_wing_lateral_setpoint_s lateral_ctrl_sp {empty_lateral_control_setpoint};
	lateral_ctrl_sp.timestamp = now;
	lateral_ctrl_sp.lateral_acceleration = 0.0f;
	_lateral_ctrl_sp_pub.publish(lateral_ctrl_sp);

	fixed_wing_longitudinal_setpoint_s long_contrl_sp {empty_longitudinal_control_setpoint};
	long_contrl_sp.timestamp = now;
	long_contrl_sp.pitch_direct = 0.f;
	long_contrl_sp.throttle_direct = 0.0f;
	_longitudinal_ctrl_sp_pub.publish(long_contrl_sp);

	_ctrl_configuration_handler.setThrottleMax(0.0f);
	_ctrl_configuration_handler.setThrottleMin(0.0f);
}

void
FixedWingModeManager::control_auto_fixed_bank_alt_hold()
{
	const hrt_abstime now = hrt_absolute_time();
	const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
		.timestamp = now,
		.altitude = NAN,
		.height_rate = 0.f,
		.equivalent_airspeed = NAN,
		.pitch_direct = NAN,
		.throttle_direct = NAN
	};

	_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

	float throttle_max = _param_fw_thr_max.get();

	// Special case: if z or vz estimate is invalid we cannot control height anymore. To prevent a
	// "climb-away" we set the thrust to MIN in that case.
	if (_landed || !_local_pos.z_valid || !_local_pos.v_z_valid) {
		throttle_max = _param_fw_thr_min.get();
	}

	_ctrl_configuration_handler.setThrottleMax(throttle_max);

	fixed_wing_lateral_setpoint_s lateral_ctrl_sp = empty_lateral_control_setpoint;
	lateral_ctrl_sp.timestamp = hrt_absolute_time();
	const float roll_body = math::radians(_param_nav_gpsf_r.get()); // open loop loiter bank angle
	lateral_ctrl_sp.lateral_acceleration = rollAngleToLateralAccel(roll_body);
	_lateral_ctrl_sp_pub.publish(lateral_ctrl_sp);
}

void
FixedWingModeManager::control_auto_descend()
{
	// Hard-code descend rate to 0.5m/s. This is a compromise to give the system to recover,
	// but not letting it drift too far away.
	const float descend_rate = 0.5f;

	const hrt_abstime now = hrt_absolute_time();

	const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
		.timestamp = now,
		.altitude = NAN,
		.height_rate = -descend_rate,
		.equivalent_airspeed = NAN,
		.pitch_direct = NAN,
		.throttle_direct = NAN
	};

	_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

	_ctrl_configuration_handler.setThrottleMax((_landed
			|| !_local_pos.v_z_valid) ? _param_fw_thr_min.get() : _param_fw_thr_max.get());

	fixed_wing_lateral_setpoint_s lateral_ctrl_sp = empty_lateral_control_setpoint;
	lateral_ctrl_sp.timestamp = now;
	const float roll_body = math::radians(_param_nav_gpsf_r.get()); // open loop loiter bank angle
	lateral_ctrl_sp.lateral_acceleration = rollAngleToLateralAccel(roll_body);
	_lateral_ctrl_sp_pub.publish(lateral_ctrl_sp);
}

uint8_t
FixedWingModeManager::handle_setpoint_type(const position_setpoint_s &pos_sp_curr,
		const position_setpoint_s &pos_sp_next)
{
	uint8_t position_sp_type = pos_sp_curr.type;

	if (!_control_mode.flag_control_position_enabled && _control_mode.flag_control_velocity_enabled) {
		return position_setpoint_s::SETPOINT_TYPE_VELOCITY;
	}

	Vector2d curr_wp{0, 0};

	/* current waypoint (the one currently heading for) */
	curr_wp = Vector2d(pos_sp_curr.lat, pos_sp_curr.lon);

	const float acc_rad = _directional_guidance.switchDistance(500.0f);

	const bool approaching_vtol_backtransition = _vehicle_status.is_vtol
			&& pos_sp_curr.type == position_setpoint_s::SETPOINT_TYPE_POSITION && _position_setpoint_current_valid
			&& pos_sp_next.type == position_setpoint_s::SETPOINT_TYPE_LAND && _position_setpoint_next_valid;

	// check if we should switch to loiter but only if we are not expecting a backtransition to happen
	if (pos_sp_curr.type == position_setpoint_s::SETPOINT_TYPE_POSITION && !approaching_vtol_backtransition) {

		float dist_xy = -1.f;
		float dist_z = -1.f;

		const float dist = get_distance_to_point_global_wgs84(
					   (double)curr_wp(0), (double)curr_wp(1), pos_sp_curr.alt,
					   _current_latitude, _current_longitude, _current_altitude,
					   &dist_xy, &dist_z);

		const float acc_rad_z = (PX4_ISFINITE(pos_sp_curr.alt_acceptance_radius)
					 && pos_sp_curr.alt_acceptance_radius > FLT_EPSILON) ? pos_sp_curr.alt_acceptance_radius :
					_param_nav_fw_alt_rad.get();

		// Achieve position setpoint altitude via loiter when laterally close to WP.
		// Detect if system has switchted into a Loiter before (check _position_sp_type), and in that
		// case remove the dist_xy check (not switch out of Loiter until altitude is reached).
		if ((!_vehicle_status.in_transition_mode) && (dist >= 0.f)
		    && (dist_z > acc_rad_z)
		    && (dist_xy < acc_rad || _position_sp_type == position_setpoint_s::SETPOINT_TYPE_LOITER)) {

			// SETPOINT_TYPE_POSITION -> SETPOINT_TYPE_LOITER
			position_sp_type = position_setpoint_s::SETPOINT_TYPE_LOITER;
		}
	}

	return position_sp_type;
}

void
FixedWingModeManager::control_auto_position(const float control_interval, const Vector2d &curr_pos,
		const Vector2f &ground_speed, const position_setpoint_s &pos_sp_prev, const position_setpoint_s &pos_sp_curr)
{
	const float acc_rad = _directional_guidance.switchDistance(500.0f);
	const float target_airspeed = pos_sp_curr.cruising_speed > FLT_EPSILON ? pos_sp_curr.cruising_speed : NAN;

	// waypoint is a plain navigation waypoint
	float position_sp_alt = pos_sp_curr.alt;

	// Altitude first order hold (FOH)
	if (_position_setpoint_previous_valid &&
	    ((pos_sp_prev.type == position_setpoint_s::SETPOINT_TYPE_POSITION) ||
	     (pos_sp_prev.type == position_setpoint_s::SETPOINT_TYPE_LOITER))
	   ) {
		const float d_curr_prev = get_distance_to_next_waypoint(pos_sp_curr.lat, pos_sp_curr.lon, pos_sp_prev.lat,
					  pos_sp_prev.lon);

		// Do not try to find a solution if the last waypoint is inside the acceptance radius of the current one
		if (d_curr_prev > math::max(acc_rad, fabsf(pos_sp_curr.loiter_radius))) {
			// Calculate distance to current waypoint
			const float d_curr = get_distance_to_next_waypoint(pos_sp_curr.lat, pos_sp_curr.lon, _current_latitude,
					     _current_longitude);

			// Save distance to waypoint if it is the smallest ever achieved, however make sure that
			// _min_current_sp_distance_xy is never larger than the distance between the current and the previous wp
			_min_current_sp_distance_xy = math::min(d_curr, _min_current_sp_distance_xy, d_curr_prev);

			// if the minimal distance is smaller than the acceptance radius, we should be at waypoint alt
			// navigator will soon switch to the next waypoint item (if there is one) as soon as we reach this altitude
			if (_min_current_sp_distance_xy > math::max(acc_rad, fabsf(pos_sp_curr.loiter_radius))) {
				// The setpoint is set linearly and such that the system reaches the current altitude at the acceptance
				// radius around the current waypoint
				const float delta_alt = (pos_sp_curr.alt - pos_sp_prev.alt);
				const float grad = -delta_alt / (d_curr_prev - math::max(acc_rad, fabsf(pos_sp_curr.loiter_radius)));
				const float a = pos_sp_prev.alt - grad * d_curr_prev;

				position_sp_alt = a + grad * _min_current_sp_distance_xy;
			}
		}
	}

	const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
		.timestamp = hrt_absolute_time(),
		.altitude = position_sp_alt,
		.height_rate = NAN,
		.equivalent_airspeed = target_airspeed,
		.pitch_direct = NAN,
		.throttle_direct = NAN
	};

	_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

	float throttle_min = NAN;
	float throttle_max = NAN;

	if (pos_sp_curr.gliding_enabled) {
		/* enable gliding with this waypoint */
		throttle_min = 0.0;
		throttle_max = 0.0;
		_ctrl_configuration_handler.setSpeedWeight(2.f);
	}

	_ctrl_configuration_handler.setThrottleMax(throttle_max);
	_ctrl_configuration_handler.setThrottleMin(throttle_min);

	Vector2f curr_pos_local{_local_pos.x, _local_pos.y};
	Vector2f curr_wp_local = _global_local_proj_ref.project(pos_sp_curr.lat, pos_sp_curr.lon);

	DirectionalGuidanceOutput sp{};

	if (_position_setpoint_previous_valid && pos_sp_prev.type != position_setpoint_s::SETPOINT_TYPE_TAKEOFF) {
		Vector2f prev_wp_local = _global_local_proj_ref.project(pos_sp_prev.lat, pos_sp_prev.lon);
		sp = navigateWaypoints(prev_wp_local, curr_wp_local, curr_pos_local, ground_speed, _wind_vel);

	} else {
		sp = navigateWaypoint(curr_wp_local, curr_pos_local, ground_speed, _wind_vel);
	}

	fixed_wing_lateral_setpoint_s lateral_ctrl_sp{empty_lateral_control_setpoint};
	lateral_ctrl_sp.timestamp = hrt_absolute_time();
	lateral_ctrl_sp.course = sp.course_setpoint;
	lateral_ctrl_sp.lateral_acceleration = sp.lateral_acceleration_feedforward;
	_lateral_ctrl_sp_pub.publish(lateral_ctrl_sp);
}

void
FixedWingModeManager::control_auto_velocity(const float control_interval, const Vector2d &curr_pos,
		const Vector2f &ground_speed, const position_setpoint_s &pos_sp_curr)
{
	//Offboard velocity control
	Vector2f target_velocity{pos_sp_curr.vx, pos_sp_curr.vy};
	const float target_bearing = wrap_pi(atan2f(target_velocity(1), target_velocity(0)));

	const Vector2f curr_pos_local{_local_pos.x, _local_pos.y};
	const DirectionalGuidanceOutput sp = navigateBearing(curr_pos_local, target_bearing, ground_speed, _wind_vel);

	fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
	fw_lateral_ctrl_sp.timestamp = hrt_absolute_time();
	fw_lateral_ctrl_sp.course = sp.course_setpoint;
	fw_lateral_ctrl_sp.lateral_acceleration = sp.lateral_acceleration_feedforward;
	_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);

	const float target_airspeed = pos_sp_curr.cruising_speed > FLT_EPSILON ? pos_sp_curr.cruising_speed : NAN;

	const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
		.timestamp = hrt_absolute_time(),
		.altitude = pos_sp_curr.alt,
		.height_rate = pos_sp_curr.vz,
		.equivalent_airspeed = target_airspeed,
		.pitch_direct = NAN,
		.throttle_direct = NAN
	};

	_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

	if (pos_sp_curr.gliding_enabled) {
		_ctrl_configuration_handler.setThrottleMin(0.0f);
		_ctrl_configuration_handler.setThrottleMax(0.0f);
		_ctrl_configuration_handler.setSpeedWeight(2.0f);
	}
}

void
FixedWingModeManager::control_auto_loiter(const float control_interval, const Vector2d &curr_pos,
		const Vector2f &ground_speed, const position_setpoint_s &pos_sp_curr,
		const position_setpoint_s &pos_sp_next)
{
	// current waypoint (the one currently heading for)
	const Vector2d curr_wp = Vector2d(pos_sp_curr.lat, pos_sp_curr.lon);

	float loiter_radius = fabsf(pos_sp_curr.loiter_radius);
	bool loiter_direction_ccw = pos_sp_curr.loiter_direction_counter_clockwise;

	if (loiter_radius < FLT_EPSILON) {
		loiter_radius = fabsf(_param_nav_loiter_rad.get());
		loiter_direction_ccw = _param_nav_loiter_rad.get() < -FLT_EPSILON;
	}

	Vector2f curr_pos_local{_local_pos.x, _local_pos.y};
	Vector2f curr_wp_local{_global_local_proj_ref.project(curr_wp(0), curr_wp(1))};
	Vector2f vehicle_to_loiter_center{curr_wp_local - curr_pos_local};

	const bool close_to_circle = vehicle_to_loiter_center.norm() < loiter_radius + _directional_guidance.switchDistance(
					     500);

	bool enforce_low_height{false};

	float target_airspeed = pos_sp_curr.cruising_speed > FLT_EPSILON ? pos_sp_curr.cruising_speed : NAN;

	if (pos_sp_next.type == position_setpoint_s::SETPOINT_TYPE_LAND && _position_setpoint_next_valid
	    && close_to_circle && _param_fw_lnd_earlycfg.get()) {
		// We're in a loiter directly before a landing WP. Enable our landing configuration (flaps,
		// landing airspeed and potentially tighter altitude control) already such that we don't
		// have to do this switch (which can cause significant altitude errors) close to the ground.
		enforce_low_height = true;

		if (_param_fw_lnd_airspd.get() > FLT_EPSILON) {
			target_airspeed = _param_fw_lnd_airspd.get();
		}

		_flaps_setpoint = _param_fw_flaps_lnd_scl.get();
		_spoilers_setpoint = _param_fw_spoilers_lnd.get();
		_new_landing_gear_position = landing_gear_s::GEAR_DOWN;
	}

	const DirectionalGuidanceOutput sp = navigateLoiter(curr_wp_local, curr_pos_local, loiter_radius,
					     loiter_direction_ccw,
					     ground_speed,
					     _wind_vel);

	fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
	fw_lateral_ctrl_sp.timestamp = hrt_absolute_time();
	fw_lateral_ctrl_sp.course = sp.course_setpoint;
	fw_lateral_ctrl_sp.lateral_acceleration = sp.lateral_acceleration_feedforward;

	_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);

	if (_landing_abort_status) {
		if (pos_sp_curr.alt - _current_altitude  < kClearanceAltitudeBuffer) {
			// aborted landing complete, normal loiter over landing point
			updateLandingAbortStatus(position_controller_landing_status_s::NOT_ABORTED);

		} else {
			// continue straight until vehicle has sufficient altitude
			_ctrl_configuration_handler.setLateralAccelMax(0.0f);

			// keep flaps in landing configuration if the airspeed is below the min airspeed (keep deployed if airspeed not valid)
			if (!_airspeed_valid || _airspeed_eas < _param_fw_airspd_min.get()) {
				_flaps_setpoint = _param_fw_flaps_lnd_scl.get();

			} else {
				_flaps_setpoint = 0.f;
			}
		}

		enforce_low_height = true;
	}

	const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
		.timestamp = hrt_absolute_time(),
		.altitude = pos_sp_curr.alt,
		.height_rate = NAN,
		.equivalent_airspeed = target_airspeed,
		.pitch_direct = NAN,
		.throttle_direct = NAN
	};

	_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

	if (pos_sp_curr.gliding_enabled) {
		_ctrl_configuration_handler.setThrottleMin(0.0f);
		_ctrl_configuration_handler.setThrottleMax(0.0f);
		_ctrl_configuration_handler.setSpeedWeight(2.0f);
	}

	_ctrl_configuration_handler.setEnforceLowHeightCondition(enforce_low_height);
}

#ifdef CONFIG_FIGURE_OF_EIGHT
void
FixedWingModeManager::controlAutoFigureEight(const float control_interval, const Vector2d &curr_pos,
		const Vector2f &ground_speed, const position_setpoint_s &pos_sp_curr)
{
	// airspeed settings
	const float target_airspeed = pos_sp_curr.cruising_speed > FLT_EPSILON ? pos_sp_curr.cruising_speed : NAN;

	Vector2f curr_pos_local{_local_pos.x, _local_pos.y};

	FigureEight::FigureEightPatternParameters params;
	params.center_pos_local = _global_local_proj_ref.project(pos_sp_curr.lat, pos_sp_curr.lon);
	params.loiter_direction_counter_clockwise = pos_sp_curr.loiter_direction_counter_clockwise;
	params.loiter_minor_radius = pos_sp_curr.loiter_minor_radius;
	params.loiter_orientation = pos_sp_curr.loiter_orientation;
	params.loiter_radius = pos_sp_curr.loiter_radius;

	const DirectionalGuidanceOutput sp = _figure_eight.updateSetpoint(curr_pos_local, ground_speed, params);

	fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
	fw_lateral_ctrl_sp.timestamp = hrt_absolute_time();
	fw_lateral_ctrl_sp.course = sp.course_setpoint;
	fw_lateral_ctrl_sp.lateral_acceleration = sp.lateral_acceleration_feedforward;

	_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);

	_closest_point_on_path = _figure_eight.getClosestPoint();

	const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
		.timestamp = hrt_absolute_time(),
		.altitude = pos_sp_curr.alt,
		.height_rate = NAN,
		.equivalent_airspeed = target_airspeed,
		.pitch_direct = NAN,
		.throttle_direct = NAN
	};

	_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

	if (pos_sp_curr.gliding_enabled) {
		_ctrl_configuration_handler.setThrottleMin(0.0f);
		_ctrl_configuration_handler.setThrottleMax(0.0f);
		_ctrl_configuration_handler.setSpeedWeight(2.0f);
	}
}

void FixedWingModeManager::publishFigureEightStatus(const position_setpoint_s pos_sp)
{
	figure_eight_status_s figure_eight_status{};
	figure_eight_status.timestamp = hrt_absolute_time();
	figure_eight_status.major_radius = pos_sp.loiter_radius * (pos_sp.loiter_direction_counter_clockwise ? -1.f : 1.f);
	figure_eight_status.minor_radius = pos_sp.loiter_minor_radius;
	figure_eight_status.orientation = pos_sp.loiter_orientation;
	figure_eight_status.frame = 5; //MAV_FRAME_GLOBAL_INT
	figure_eight_status.x = static_cast<int32_t>(pos_sp.lat * 1e7);
	figure_eight_status.y = static_cast<int32_t>(pos_sp.lon * 1e7);
	figure_eight_status.z = pos_sp.alt;

	_figure_eight_status_pub.publish(figure_eight_status);
}
#endif // CONFIG_FIGURE_OF_EIGHT

void
FixedWingModeManager::control_auto_path(const float control_interval, const Vector2d &curr_pos,
					const Vector2f &ground_speed, const position_setpoint_s &pos_sp_curr)
{
	const float target_airspeed = pos_sp_curr.cruising_speed > FLT_EPSILON ? pos_sp_curr.cruising_speed : NAN;

	Vector2f curr_pos_local{_local_pos.x, _local_pos.y};
	Vector2f curr_wp_local = _global_local_proj_ref.project(pos_sp_curr.lat, pos_sp_curr.lon);

	// Navigate directly on position setpoint and path tangent
	const matrix::Vector2f velocity_2d(pos_sp_curr.vx, pos_sp_curr.vy);
	const float curvature = PX4_ISFINITE(_pos_sp_triplet.current.loiter_radius) ? 1 /
				_pos_sp_triplet.current.loiter_radius :
				0.0f;
	const DirectionalGuidanceOutput sp = navigatePathTangent(curr_pos_local, curr_wp_local, velocity_2d.normalized(),
					     ground_speed, _wind_vel, curvature);

	fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
	fw_lateral_ctrl_sp.timestamp = hrt_absolute_time();
	fw_lateral_ctrl_sp.course = sp.course_setpoint;
	fw_lateral_ctrl_sp.lateral_acceleration = sp.lateral_acceleration_feedforward;
	_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);

	const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
		.timestamp = hrt_absolute_time(),
		.altitude = pos_sp_curr.alt,
		.height_rate = NAN,
		.equivalent_airspeed = target_airspeed,
		.pitch_direct = NAN,
		.throttle_direct = NAN
	};

	_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

	if (pos_sp_curr.gliding_enabled) {
		_ctrl_configuration_handler.setThrottleMin(0.0f);
		_ctrl_configuration_handler.setThrottleMax(0.0f);
		_ctrl_configuration_handler.setSpeedWeight(2.0f);
	}
}

void
FixedWingModeManager::control_auto_takeoff(const hrt_abstime &now, const float control_interval,
		const Vector2d &global_position, const Vector2f &ground_speed, const position_setpoint_s &pos_sp_curr)
{
	// A disarmed takeoff always starts a new cycle. GroundAlignment recreates its
	// pre-arm Wait state below when the isolated gate is enabled.
	if (!_control_mode.flag_armed) {
		reset_takeoff_state();
	}

	// for now taking current position setpoint altitude as clearance altitude. this is the altitude we need to
	// clear all occlusions in the takeoff path
	const float clearance_altitude_amsl = pos_sp_curr.alt;

	// set the altitude to something above the clearance altitude to ensure the vehicle climbs past the value
	// (navigator will accept the takeoff as complete once crossing the clearance altitude)
	const float altitude_setpoint_amsl = clearance_altitude_amsl + kClearanceAltitudeBuffer;

	const Vector2f local_2D_position{_local_pos.x, _local_pos.y};

	const float takeoff_airspeed = (_param_fw_tko_airspd.get() > FLT_EPSILON) ? _param_fw_tko_airspd.get() :
				       _param_fw_airspd_min.get();

	if (_runway_takeoff.runwayTakeoffEnabled()) {
		const bool phase3_takeoff_cycle = _phase3_ground_alignment_configured;

		if (phase3_takeoff_cycle) {
			const bool alignment_local_conditions = _control_mode.flag_control_auto_enabled && _param_fw_w_en.get()
							      && _vehicle_status.pre_flight_checks_pass;
			const float alignment_throttle_raw = _param_g3_align_thr.get();
			const bool alignment_throttle_valid = PX4_ISFINITE(alignment_throttle_raw)
								      && alignment_throttle_raw >= 0.f && alignment_throttle_raw <= 0.3f;
			const float alignment_throttle = alignment_throttle_valid ? alignment_throttle_raw : 0.f;
			const float stable_time_s = _param_g3_align_stb.get();
			const hrt_abstime stable_time_us = (PX4_ISFINITE(stable_time_s) && stable_time_s >= 0.01f
								    && stable_time_s <= 10.f) ?
							   static_cast<hrt_abstime>(stable_time_s * 1e6f) : 0;
			_ground_alignment.update(now, _param_g3_align_en.get(), _landed, _control_mode.flag_armed,
						 alignment_local_conditions && alignment_throttle_valid, ground_speed.norm(), _yaw, _param_g3_align_gspd.get(),
						 math::radians(_param_g3_align_tol.get()), stable_time_us);

		if (!_ground_alignment.handoffReady()) {
			// Before the PX4-owned handoff, maintain neutral pitch/throttle and use
			// only the existing wheel-heading controller path.
			const fixed_wing_longitudinal_setpoint_s alignment_longitudinal_sp = {
				.timestamp = now,
				.altitude = _current_altitude,
				.height_rate = NAN,
				.equivalent_airspeed = takeoff_airspeed,
				.pitch_direct = 0.f,
				.throttle_direct = _ground_alignment.active() ? alignment_throttle : 0.f
			};
			_longitudinal_ctrl_sp_pub.publish(alignment_longitudinal_sp);

			fixed_wing_runway_control_s alignment_runway_control{};
			alignment_runway_control.timestamp = now;
			alignment_runway_control.runway_takeoff_state = RunwayTakeoffState::THROTTLE_RAMP;
			alignment_runway_control.wheel_steering_enabled = _ground_alignment.active();
			alignment_runway_control.wheel_steering_neutral = !_ground_alignment.active();
			alignment_runway_control.wheel_steering_nudging_rate = 0.f;
			alignment_runway_control.wheel_steering_heading_rad = _ground_alignment.active() ?
							_ground_alignment.targetHeading() : NAN;
			publish_runway_control(alignment_runway_control);
			return;
		}
		}

		// --- Phase 5 ground release ---------------------------------------------------------
		//
		// The last point at which PX4 can still refuse to move: the Phase 3 alignment above has
		// already returned if it is not finished, and everything below starts the takeoff roll.
		//
		// The check sits *after* the alignment block on purpose. Ground alignment is what produces
		// the accepted handoff the landing geometry is derived from, so a gate that ran before it
		// would hold the vehicle until a plan that the held vehicle can never produce.
		if (_landed && !_runway_takeoff.isInitialized() && phase5_ground_release_blocked(now)) {
			// Neutral pitch and zero throttle, exactly as the pre-handoff alignment cycle holds
			// them, and a neutral wheel. Nothing here commands motion, so the vehicle stays where
			// the alignment left it with the release held.
			const fixed_wing_longitudinal_setpoint_s hold_longitudinal_sp = {
				.timestamp = now,
				.altitude = _current_altitude,
				.height_rate = NAN,
				.equivalent_airspeed = takeoff_airspeed,
				.pitch_direct = 0.f,
				.throttle_direct = 0.f
			};
			_longitudinal_ctrl_sp_pub.publish(hold_longitudinal_sp);

			fixed_wing_runway_control_s hold_runway_control{};
			hold_runway_control.timestamp = now;
			hold_runway_control.runway_takeoff_state = RunwayTakeoffState::THROTTLE_RAMP;
			hold_runway_control.wheel_steering_enabled = false;
			hold_runway_control.wheel_steering_neutral = true;
			hold_runway_control.wheel_steering_nudging_rate = 0.f;
			hold_runway_control.wheel_steering_heading_rad = NAN;
			publish_runway_control(hold_runway_control);
			return;
		}

		// --- Phase 5 release handshake -------------------------------------------------------
		//
		// The geometry is good, and the question is now who decides that this flight may start its
		// takeoff roll. Commander does, because Commander is the only writer of the armed state and
		// the only holder of the landing auto-disarm; a release it never admitted would be a session
		// nothing could later supervise. So the boundary asks, and takes the release only on an
		// answer that is current, in protocol, about this flight and for this transaction.
		//
		// The hold below is the same zero-throttle, neutral-wheel frame the geometry gate holds with,
		// for the same reason: the vehicle must not move while PX4 is deciding. Nothing here
		// modulates propulsion to wait -- waiting is a state, and the aircraft simply stays where the
		// alignment left it.
		//
		// Note the ordering. This sits after the alignment block and after the geometry gate, and
		// before `_runway_takeoff.init()`. There is no path from here to the takeoff roll that does
		// not pass through the acceptance, which is what makes "native takeoff cannot precede the
		// installation" a property of the call graph rather than of a scheduling assumption.
		//
		// The hold is *not* conditioned on `_landed`, and that is deliberate. `_landed` is an
		// estimator's opinion, and this gate's whole subject is a decision that must not depend on
		// what an estimator currently believes: the Phase 3 alignment above applies 0.15 throttle and
		// is allowed to roll, so the land detector reporting `landed == false` while the aircraft is
		// still on its wheels -- and still short of `_runway_takeoff.init()` -- is an ordinary
		// sequence here, not a corner case. A gate that skipped itself on that report would leave the
		// takeoff roll as the one path to `init()` with no acceptance behind it, which is exactly the
		// ordering this goal is required to close. The ungated form is also the one used one block
		// above: the pre-handoff alignment hold runs whenever the handoff is not ready, with no
		// `_landed` in it, so this gate is now consistent with the block it sits under.
		if (!_runway_takeoff.isInitialized() && _param_p5g_en.get()
		    && !phase5_release_installed(now)) {
			const fixed_wing_longitudinal_setpoint_s release_hold_longitudinal_sp = {
				.timestamp = now,
				.altitude = _current_altitude,
				.height_rate = NAN,
				.equivalent_airspeed = takeoff_airspeed,
				.pitch_direct = 0.f,
				.throttle_direct = 0.f
			};
			_longitudinal_ctrl_sp_pub.publish(release_hold_longitudinal_sp);

			fixed_wing_runway_control_s release_hold_runway_control{};
			release_hold_runway_control.timestamp = now;
			release_hold_runway_control.runway_takeoff_state = RunwayTakeoffState::THROTTLE_RAMP;
			release_hold_runway_control.wheel_steering_enabled = false;
			release_hold_runway_control.wheel_steering_neutral = true;
			release_hold_runway_control.wheel_steering_nudging_rate = 0.f;
			release_hold_runway_control.wheel_steering_heading_rad = NAN;
			publish_runway_control(release_hold_runway_control);
			return;
		}

		if (!_runway_takeoff.isInitialized()) {
			// The Phase 3 wheel-heading target is cached by the attitude controller.
			// Publish one neutral native-cycle sample so its reset path runs before
			// stock runway takeoff begins publishing an unspecified wheel heading.
			_runway_takeoff.init(now);
			_takeoff_init_position = global_position;
			_takeoff_ground_alt = _current_altitude;
			_launch_current_yaw = _yaw;
			// _airspeed_slew_rate_controller.setForcedValue(takeoff_airspeed); // TODO

			events::send(events::ID("fixedwing_position_control_takeoff"), events::Log::Info, "Takeoff on runway");
		}

		if (_skipping_takeoff_detection) {
			_runway_takeoff.forceSetFlyState();
		}

		_runway_takeoff.update(now, takeoff_airspeed, _airspeed_eas, _current_altitude - _takeoff_ground_alt,
				       clearance_altitude_amsl - _takeoff_ground_alt);
		const RunwayTakeoffState post_update_runway_takeoff_state = _runway_takeoff.getState();

		const Vector2f start_pos_local = _global_local_proj_ref.project(_takeoff_init_position(0), _takeoff_init_position(1));
		const Vector2f takeoff_waypoint_local = _global_local_proj_ref.project(pos_sp_curr.lat, pos_sp_curr.lon);

		// by default set the takeoff bearing to the takeoff yaw, but override in a mission takeoff with bearing to takeoff WP
		float takeoff_bearing = _launch_current_yaw;

		if (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION) {
			// the bearing from runway start to the takeoff waypoint is followed until the clearance altitude is exceeded
			const Vector2f takeoff_bearing_vector = takeoff_waypoint_local - start_pos_local;

			if (takeoff_bearing_vector.norm() > FLT_EPSILON) {
				takeoff_bearing = atan2f(takeoff_bearing_vector(1), takeoff_bearing_vector(0));
			}
		}

		const GroundAlignment::CompletedHandoff &completed_handoff = _ground_alignment.completedHandoff();
		const bool use_completed_handoff_bearing = completed_handoff.valid
				&& post_update_runway_takeoff_state <= RunwayTakeoffState::CLIMBOUT;

		if (use_completed_handoff_bearing) {
			takeoff_bearing = completed_handoff.vehicle_heading_rad_ned;
		}

		phase4_handoff_bearing_status_s handoff_bearing_status{};
		handoff_bearing_status.timestamp = now;
		handoff_bearing_status.protocol_version = phase4_handoff_bearing_status_s::PROTOCOL_VERSION;
		handoff_bearing_status.source = use_completed_handoff_bearing ?
				phase4_handoff_bearing_status_s::SOURCE_COMPLETED_HANDOFF : phase4_handoff_bearing_status_s::SOURCE_STOCK;
		handoff_bearing_status.post_update_runway_takeoff_state = post_update_runway_takeoff_state;
		handoff_bearing_status.selected_bearing_rad_ned = takeoff_bearing;
		handoff_bearing_status.completed_handoff_valid = completed_handoff.valid;
		handoff_bearing_status.completed_handoff_timestamp = completed_handoff.timestamp;
		handoff_bearing_status.px4_boot_nonce = completed_handoff.px4_boot_nonce;
		handoff_bearing_status.accepted_sender_session_id = completed_handoff.accepted_sender_session_id;
		handoff_bearing_status.accepted_sequence = completed_handoff.accepted_sequence;
		handoff_bearing_status.completed_handoff_heading_rad_ned = completed_handoff.vehicle_heading_rad_ned;
		_phase4_handoff_bearing_status_pub.publish(handoff_bearing_status);

		const DirectionalGuidanceOutput sp = navigateLine(start_pos_local, takeoff_bearing, local_2D_position, ground_speed,
						     _wind_vel);

		fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
		fw_lateral_ctrl_sp.timestamp = now;
		fw_lateral_ctrl_sp.course = sp.course_setpoint;
		fw_lateral_ctrl_sp.lateral_acceleration = sp.lateral_acceleration_feedforward;

		_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);

		const float roll_wingtip_strike = getMaxRollAngleNearGround(_current_altitude, _takeoff_ground_alt);
		_ctrl_configuration_handler.setLateralAccelMax(rollAngleToLateralAccel(roll_wingtip_strike));

		const float pitch_max = _runway_takeoff.getMaxPitch(math::radians(_param_fw_p_lim_max.get()));
		const float pitch_min = _runway_takeoff.getMinPitch(math::radians(_takeoff_pitch_min.get()),
					math::radians(_param_fw_p_lim_min.get()));

		const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
			.timestamp = now,
			.altitude = altitude_setpoint_amsl,
			.height_rate = NAN,
			.equivalent_airspeed = takeoff_airspeed,
			.pitch_direct = _runway_takeoff.getPitch(),
			.throttle_direct = _runway_takeoff.getThrottle(_param_fw_thr_idle.get())
		};

		_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

		_ctrl_configuration_handler.setPitchMin(pitch_min);
		_ctrl_configuration_handler.setPitchMax(pitch_max);
		_ctrl_configuration_handler.setClimbRateTarget(_param_fw_t_clmb_max.get());
		_ctrl_configuration_handler.setDisableUnderspeedProtection(true);

		_flaps_setpoint = _param_fw_flaps_to_scl.get();

		// retract ladning gear once passed the climbout state
		if (_runway_takeoff.getState() > RunwayTakeoffState::CLIMBOUT) {
			_new_landing_gear_position = landing_gear_s::GEAR_UP;
		}

		fixed_wing_runway_control_s fw_runway_control{};
		fw_runway_control.timestamp = now;
		fw_runway_control.runway_takeoff_state = _runway_takeoff.getState();
		fw_runway_control.wheel_steering_enabled = true;
		// Keep the physically steered wheel on the completed Phase 3 heading for
		// every ground-roll state. Navigation already keeps that bearing through
		// CLIMBOUT, but without this wheel target the aircraft can yaw before
		// liftoff and the native controller then latches the drifted heading.
		const bool phase3_handoff_heading_hold = phase3_takeoff_cycle && completed_handoff.valid && _landed;
		// The steerable wheel is a physical Gazebo joint. Once airborne it must
		// remain neutral, rather than allowing the stock wheel controller to
		// latch an airborne yaw and actuate that joint.
		const bool phase3_handoff_wheel_neutral = phase3_takeoff_cycle && completed_handoff.valid && !_landed;
		const bool phase3_handoff_heading_release = _phase3_handoff_heading_hold_active && !phase3_handoff_heading_hold;

		if (phase3_handoff_heading_hold) {
			_phase3_handoff_heading_hold_active = true;

		} else if (phase3_handoff_heading_release) {
			// Clear the attitude controller's cached wheel-heading target in the
			// first control cycle for which land detection reports liftoff.
			_phase3_handoff_heading_hold_active = false;
		}

		fw_runway_control.wheel_steering_neutral = phase3_handoff_wheel_neutral;
		fw_runway_control.wheel_steering_nudging_rate = _param_rwto_nudge.get() ? _sticks.getYaw() : 0.f;
		fw_runway_control.wheel_steering_heading_rad = phase3_handoff_heading_hold ?
				completed_handoff.vehicle_heading_rad_ned : NAN;

		publish_runway_control(fw_runway_control);

	} else {
		/* Perform launch detection */
		if (!_skipping_takeoff_detection && _param_fw_laun_detcn_on.get() &&
		    _launchDetector.getLaunchDetected() < launch_detection_status_s::STATE_FLYING) {

			if (_control_mode.flag_armed) {
				/* Perform launch detection */

				/* Detect launch using body X (forward) acceleration */
				_launchDetector.update(control_interval, _body_acceleration_x);
			}

		} else	{
			/* no takeoff detection --> fly */
			_launchDetector.forceSetFlyState();
		}

		if (!_launch_detected && _launchDetector.getLaunchDetected() > launch_detection_status_s::STATE_WAITING_FOR_LAUNCH) {
			_launch_detected = true;
			_takeoff_init_position = global_position;
			_takeoff_ground_alt = _current_altitude;
			_launch_current_yaw = _yaw;
			_time_launch_detected = now;
		}

		const Vector2f launch_local_position = _global_local_proj_ref.project(_takeoff_init_position(0),
						       _takeoff_init_position(1));

		// by default set the takeoff bearing to the takeoff yaw, but override in a mission takeoff with bearing to takeoff WP
		float takeoff_bearing = _launch_current_yaw;
		const float distance_to_takeoff_wp = get_distance_to_next_waypoint(_takeoff_init_position(0), _takeoff_init_position(1),
						     pos_sp_curr.lat, pos_sp_curr.lon);

		if (pos_sp_curr.type == position_setpoint_s::SETPOINT_TYPE_TAKEOFF && distance_to_takeoff_wp > 10.f) {
			// if a takeoff waypoint is set (and not straight above current location), use the bearing to the takeoff waypoint
			const Vector2f takeoff_waypoint_local = _global_local_proj_ref.project(pos_sp_curr.lat, pos_sp_curr.lon);
			const Vector2f takeoff_bearing_vector = takeoff_waypoint_local - launch_local_position;

			if (takeoff_bearing_vector.norm() > FLT_EPSILON) {
				takeoff_bearing = atan2f(takeoff_bearing_vector(1), takeoff_bearing_vector(0));
			}
		}

		/* Set control values depending on the detection state */
		if (_launchDetector.getLaunchDetected() > launch_detection_status_s::STATE_WAITING_FOR_LAUNCH) {
			/* Launch has been detected, hence we have to control the plane. */

			const DirectionalGuidanceOutput sp = navigateLine(launch_local_position, takeoff_bearing, local_2D_position,
							     ground_speed,
							     _wind_vel);

			fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
			fw_lateral_ctrl_sp.timestamp = now;
			fw_lateral_ctrl_sp.course = sp.course_setpoint;
			fw_lateral_ctrl_sp.lateral_acceleration = sp.lateral_acceleration_feedforward;

			_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);

			const float roll_wingtip_strike = getMaxRollAngleNearGround(_current_altitude, _takeoff_ground_alt);
			_ctrl_configuration_handler.setLateralAccelMax(rollAngleToLateralAccel(roll_wingtip_strike));

			const float max_takeoff_throttle = (_launchDetector.getLaunchDetected() < launch_detection_status_s::STATE_FLYING) ?
							   _param_fw_thr_idle.get() : NAN;
			const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
				.timestamp = now,
				.altitude = NAN,
				.height_rate = _param_fw_t_clmb_max.get(),
				.equivalent_airspeed = takeoff_airspeed,
				.pitch_direct = NAN,
				.throttle_direct = NAN
			};

			_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

			_ctrl_configuration_handler.setPitchMin(radians(_takeoff_pitch_min.get()));
			_ctrl_configuration_handler.setThrottleMax(max_takeoff_throttle);
			_ctrl_configuration_handler.setClimbRateTarget(_param_fw_t_clmb_max.get());
			_ctrl_configuration_handler.setDisableUnderspeedProtection(true);

			//float yaw_body = _yaw; // yaw is not controlled, so set setpoint to current yaw

		} else {
			fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
			fw_lateral_ctrl_sp.timestamp = now;
			fw_lateral_ctrl_sp.lateral_acceleration = 0.f;
			/* Tell the attitude controller to stop integrating while we are waiting for the launch */
			_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);

			fixed_wing_longitudinal_setpoint_s long_control_sp{empty_longitudinal_control_setpoint};
			long_control_sp.timestamp = now;
			long_control_sp.pitch_direct = radians(_takeoff_pitch_min.get());
			long_control_sp.throttle_direct = _param_fw_thr_idle.get();
			_longitudinal_ctrl_sp_pub.publish(long_control_sp);
		}

		launch_detection_status_s launch_detection_status;
		launch_detection_status.timestamp = now;
		launch_detection_status.launch_detection_state = _launchDetector.getLaunchDetected();
		launch_detection_status.selected_control_surface_disarmed =
			hrt_elapsed_time(&_time_launch_detected) < _param_fw_laun_cs_lk_dy.get() * 1_s
			|| _time_launch_detected == 0;
		_launch_detection_status_pub.publish(launch_detection_status);
	}

	_flaps_setpoint = _param_fw_flaps_to_scl.get();

	if (!_vehicle_status.in_transition_to_fw) {
		publishLocalPositionSetpoint(pos_sp_curr);
	}
}

void
FixedWingModeManager::control_auto_takeoff_no_nav(const hrt_abstime &now, const float control_interval,
		const float current_setpoint_altitude_amsl)
{
	// A disarmed takeoff always starts a new cycle. GroundAlignment recreates its
	// pre-arm Wait state below when the isolated gate is enabled.
	if (!_control_mode.flag_armed) {
		reset_takeoff_state();
	}

	const float takeoff_airspeed = (_param_fw_tko_airspd.get() > FLT_EPSILON) ? _param_fw_tko_airspd.get() :
				       _param_fw_airspd_min.get();

	if (_runway_takeoff.runwayTakeoffEnabled()) {
		const bool phase3_takeoff_cycle = _phase3_ground_alignment_configured;

		if (phase3_takeoff_cycle) {
			const bool alignment_local_conditions = _control_mode.flag_control_auto_enabled && _param_fw_w_en.get()
							      && _vehicle_status.pre_flight_checks_pass;
			const float ground_speed = sqrtf(_local_pos.vx * _local_pos.vx + _local_pos.vy * _local_pos.vy);
			const float alignment_throttle_raw = _param_g3_align_thr.get();
			const bool alignment_throttle_valid = PX4_ISFINITE(alignment_throttle_raw)
								      && alignment_throttle_raw >= 0.f && alignment_throttle_raw <= 0.3f;
			const float alignment_throttle = alignment_throttle_valid ? alignment_throttle_raw : 0.f;
			const float stable_time_s = _param_g3_align_stb.get();
			const hrt_abstime stable_time_us = (PX4_ISFINITE(stable_time_s) && stable_time_s >= 0.01f
								    && stable_time_s <= 10.f) ?
							   static_cast<hrt_abstime>(stable_time_s * 1e6f) : 0;
			_ground_alignment.update(now, _param_g3_align_en.get(), _landed, _control_mode.flag_armed,
						 alignment_local_conditions && alignment_throttle_valid, ground_speed, _yaw, _param_g3_align_gspd.get(),
						 math::radians(_param_g3_align_tol.get()), stable_time_us);

		if (!_ground_alignment.handoffReady()) {
			fixed_wing_longitudinal_setpoint_s alignment_longitudinal_sp{empty_longitudinal_control_setpoint};
			alignment_longitudinal_sp.timestamp = now;
			alignment_longitudinal_sp.altitude = _current_altitude;
			alignment_longitudinal_sp.pitch_direct = 0.f;
			alignment_longitudinal_sp.throttle_direct = _ground_alignment.active() ? alignment_throttle : 0.f;
			_longitudinal_ctrl_sp_pub.publish(alignment_longitudinal_sp);

			fixed_wing_runway_control_s alignment_runway_control{};
			alignment_runway_control.timestamp = now;
			alignment_runway_control.runway_takeoff_state = RunwayTakeoffState::THROTTLE_RAMP;
			alignment_runway_control.wheel_steering_enabled = _ground_alignment.active();
			alignment_runway_control.wheel_steering_neutral = !_ground_alignment.active();
			alignment_runway_control.wheel_steering_nudging_rate = 0.f;
			alignment_runway_control.wheel_steering_heading_rad = _ground_alignment.active() ?
							_ground_alignment.targetHeading() : NAN;
			publish_runway_control(alignment_runway_control);
			return;
		}
		}

		// --- Phase 5 release handshake, no-navigator path -------------------------------------
		//
		// The same release the navigated path asks for, for the same reason, because this is a
		// second door onto the same takeoff roll: it is selected when `_local_pos.xy_valid` is
		// false, and the release decision does not become less load-bearing because the navigator
		// dropped out on the ground. Without this, an invalid local position would be a way to
		// reach `_runway_takeoff.init()` without ever consulting Commander.
		//
		// The hold is the same zero-throttle, neutral-wheel frame the alignment above holds with, and
		// like the navigated door's hold it is not conditioned on `_landed` -- see the note there.
		// Both doors onto the takeoff roll are closed the same way, or the one left ajar is the way
		// through.
		if (!_runway_takeoff.isInitialized() && _param_p5g_en.get()
		    && !phase5_release_installed(now)) {
			const fixed_wing_longitudinal_setpoint_s release_hold_longitudinal_sp = {
				.timestamp = now,
				.altitude = _current_altitude,
				.height_rate = NAN,
				.equivalent_airspeed = takeoff_airspeed,
				.pitch_direct = 0.f,
				.throttle_direct = 0.f
			};
			_longitudinal_ctrl_sp_pub.publish(release_hold_longitudinal_sp);

			fixed_wing_runway_control_s release_hold_runway_control{};
			release_hold_runway_control.timestamp = now;
			release_hold_runway_control.runway_takeoff_state = RunwayTakeoffState::THROTTLE_RAMP;
			release_hold_runway_control.wheel_steering_enabled = false;
			release_hold_runway_control.wheel_steering_neutral = true;
			release_hold_runway_control.wheel_steering_nudging_rate = 0.f;
			release_hold_runway_control.wheel_steering_heading_rad = NAN;
			publish_runway_control(release_hold_runway_control);
			return;
		}

		if (!_runway_takeoff.isInitialized()) {
			_runway_takeoff.init(now);
			_takeoff_ground_alt = _current_altitude;
			_launch_current_yaw = _yaw;
		}

		if (_skipping_takeoff_detection) {
			_runway_takeoff.forceSetFlyState();
		}

		const float clearance_altitude_amsl = _current_altitude + 20.f; // hard code it to 20m above takeoff point

		_runway_takeoff.update(now, takeoff_airspeed, _airspeed_eas, _current_altitude - _takeoff_ground_alt,
				       clearance_altitude_amsl - _takeoff_ground_alt);

		fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
		fw_lateral_ctrl_sp.timestamp = now;
		fw_lateral_ctrl_sp.lateral_acceleration = 0.f; // level wings

		_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);

		const float pitch_max = _runway_takeoff.getMaxPitch(math::radians(_param_fw_p_lim_max.get()));
		const float pitch_min = _runway_takeoff.getMinPitch(math::radians(_takeoff_pitch_min.get()),
					math::radians(_param_fw_p_lim_min.get()));

		const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
			.timestamp = now,
			.altitude = NAN,
			.height_rate = _param_fw_t_clmb_max.get(),
			.equivalent_airspeed = takeoff_airspeed,
			.pitch_direct = _runway_takeoff.getPitch(),
			.throttle_direct = _runway_takeoff.getThrottle(_param_fw_thr_idle.get())
		};

		_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

		_ctrl_configuration_handler.setPitchMin(pitch_min);
		_ctrl_configuration_handler.setPitchMax(pitch_max);
		_ctrl_configuration_handler.setDisableUnderspeedProtection(true);

		_flaps_setpoint = _param_fw_flaps_to_scl.get();

		// retract ladning gear once passed the climbout state
		if (_runway_takeoff.getState() > RunwayTakeoffState::CLIMBOUT) {
			_new_landing_gear_position = landing_gear_s::GEAR_UP;
		}

		fixed_wing_runway_control_s fw_runway_control{};
		fw_runway_control.timestamp = now;
		fw_runway_control.runway_takeoff_state = _runway_takeoff.getState();
		fw_runway_control.wheel_steering_enabled = true;
		fw_runway_control.wheel_steering_nudging_rate = _param_rwto_nudge.get() ? _sticks.getYaw() : 0.f;
		fw_runway_control.wheel_steering_heading_rad = NAN;

		publish_runway_control(fw_runway_control);

	} else {
		/* Perform launch detection */
		if (!_skipping_takeoff_detection && _param_fw_laun_detcn_on.get() &&
		    _launchDetector.getLaunchDetected() < launch_detection_status_s::STATE_FLYING) {

			if (_control_mode.flag_armed) {
				/* Detect launch using body X (forward) acceleration */
				_launchDetector.update(control_interval, _body_acceleration_x);
			}

		} else	{
			/* no takeoff detection --> fly */
			_launchDetector.forceSetFlyState();
		}

		if (!_launch_detected && _launchDetector.getLaunchDetected() > launch_detection_status_s::STATE_WAITING_FOR_LAUNCH) {
			_launch_detected = true;
			_takeoff_ground_alt = _current_altitude;
			_time_launch_detected = now;
		}

		/* Launch has been detected, hence we have to control the plane. */

		fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
		fw_lateral_ctrl_sp.timestamp = now;
		fw_lateral_ctrl_sp.lateral_acceleration = 0.f; // level wings

		_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);

		const float max_takeoff_throttle = (_launchDetector.getLaunchDetected() < launch_detection_status_s::STATE_FLYING) ?
						   _param_fw_thr_idle.get() : NAN;
		const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
			.timestamp = now,
			.altitude = NAN,
			.height_rate = _param_fw_t_clmb_max.get(),
			.equivalent_airspeed = takeoff_airspeed,
			.pitch_direct = NAN,
			.throttle_direct = NAN
		};

		_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

		_ctrl_configuration_handler.setPitchMin(radians(_takeoff_pitch_min.get()));
		_ctrl_configuration_handler.setThrottleMax(max_takeoff_throttle);
		_ctrl_configuration_handler.setClimbRateTarget(_param_fw_t_clmb_max.get());
		_ctrl_configuration_handler.setDisableUnderspeedProtection(true);

		launch_detection_status_s launch_detection_status;
		launch_detection_status.timestamp = now;
		launch_detection_status.launch_detection_state = _launchDetector.getLaunchDetected();
		launch_detection_status.selected_control_surface_disarmed =
			hrt_elapsed_time(&_time_launch_detected) < _param_fw_laun_cs_lk_dy.get() * 1_s
			|| _time_launch_detected == 0;
		_launch_detection_status_pub.publish(launch_detection_status);
	}

	_flaps_setpoint = _param_fw_flaps_to_scl.get();
}


void
FixedWingModeManager::control_auto_landing_straight(const hrt_abstime &now, const float control_interval,
		const Vector2f &ground_speed, const position_setpoint_s &pos_sp_prev, const position_setpoint_s &pos_sp_curr)
{
	const float airspeed_land = (_param_fw_lnd_airspd.get() > FLT_EPSILON) ? _param_fw_lnd_airspd.get() :
				    _param_fw_airspd_min.get();

	_ctrl_configuration_handler.setEnforceLowHeightCondition(true);

	// now handle position
	const Vector2f local_position{_local_pos.x, _local_pos.y};
	Vector2f local_land_point = _global_local_proj_ref.project(pos_sp_curr.lat, pos_sp_curr.lon);

	initializeAutoLanding(now, pos_sp_prev, pos_sp_curr.alt, local_position, local_land_point);

	// touchdown may get nudged by manual inputs
	local_land_point = calculateTouchdownPosition(control_interval, local_land_point);
	const Vector2f landing_approach_vector = calculateLandingApproachVector();

	// calculate the altitude setpoint based on the landing glide slope
	const float along_track_dist_to_touchdown = -landing_approach_vector.unit_or_zero().dot(
				local_position - local_land_point);
	const float glide_slope = _landing_approach_entrance_rel_alt / _landing_approach_entrance_offset_vector.norm();

	// NOTE: this relative altitude can go below zero, this is intentional. in the case the vehicle is tracking the glide
	// slope at an offset above the track, making the altitude setpoint constant on intersection with terrain causes
	// an increase in throttle (to slow down and smoothly intersect the flattened altitude setpoint), which is undesirable
	// directly before the flare. instead, we keep the steady state behavior, and let the flare get triggered once at
	// the desired altitude
	const float glide_slope_rel_alt = math::min(along_track_dist_to_touchdown * glide_slope,
					  _landing_approach_entrance_rel_alt);

	const bool abort_on_terrain_measurement_timeout = checkLandingAbortBitMask(_param_fw_lnd_abort.get(),
			position_controller_landing_status_s::TERRAIN_NOT_FOUND);
	const bool abort_on_terrain_timeout = checkLandingAbortBitMask(_param_fw_lnd_abort.get(),
					      position_controller_landing_status_s::TERRAIN_TIMEOUT);
	const float terrain_alt = getLandingTerrainAltitudeEstimate(now, pos_sp_curr.alt, abort_on_terrain_measurement_timeout,
				  abort_on_terrain_timeout);
	const float glide_slope_reference_alt = (_param_fw_lnd_useter.get() ==
						TerrainEstimateUseOnLanding::kFollowTerrainRelativeLandingGlideSlope) ? terrain_alt : pos_sp_curr.alt;

	float altitude_setpoint;

	if (_current_altitude > glide_slope_reference_alt + glide_slope_rel_alt) {
		// descend to the glide slope
		altitude_setpoint = glide_slope_reference_alt + glide_slope_rel_alt;

	} else {
		// continue horizontally
		altitude_setpoint = _current_altitude;
	}

	// flare at the maximum of the altitude determined by the time before touchdown and a minimum flare altitude
	const float flare_rel_alt = math::max(_param_fw_lnd_fl_time.get() * _local_pos.vz, _param_fw_lnd_flalt.get());


	// the terrain estimate (if enabled) is always used to determine the flaring altitude
	if ((_current_altitude < terrain_alt + flare_rel_alt) || _flare_states.flaring) {
		// flare and land with minimal speed

		// flaring is a "point of no return"
		if (!_flare_states.flaring) {
			_flare_states.flaring = true;
			_flare_states.start_time = now;
			_flare_states.initial_height_rate_setpoint = -_local_pos.vz;
			_flare_states.initial_pitch = _pitch;
			_flare_states.initial_throttle = math::min(_throttle, _param_fw_thr_max.get());
			events::send(events::ID("fixedwing_position_control_landing_flaring"), events::Log::Info,
				     "Landing, flaring");
		}

		// ramp in flare limits and setpoints with the flare time, command a soft touchdown
		const float seconds_since_flare_start = hrt_elapsed_time(&_flare_states.start_time) * 1.e-6f;
		const float flare_ramp_interpolator = math::constrain(seconds_since_flare_start / _param_fw_lnd_fl_time.get(), 0.0f,
						      1.0f);

		/* lateral guidance first, because npfg will adjust the airspeed setpoint if necessary */
		const Vector2f local_approach_entrance = local_land_point - landing_approach_vector;

		const DirectionalGuidanceOutput sp = navigateLine(local_approach_entrance, local_land_point, local_position,
						     ground_speed,
						     _wind_vel);
		fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
		fw_lateral_ctrl_sp.timestamp = now;
		fw_lateral_ctrl_sp.course = sp.course_setpoint;
		fw_lateral_ctrl_sp.lateral_acceleration = sp.lateral_acceleration_feedforward;
		_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);

		const float roll_wingtip_strike = getMaxRollAngleNearGround(_current_altitude, _takeoff_ground_alt);
		_ctrl_configuration_handler.setLateralAccelMax(rollAngleToLateralAccel(roll_wingtip_strike));

		/* longitudinal guidance */

		const float flare_ramp_interpolator_sqrt = sqrtf(flare_ramp_interpolator);

		const float height_rate_setpoint = flare_ramp_interpolator_sqrt * (-_param_fw_lnd_fl_sink.get()) +
						   (1.0f - flare_ramp_interpolator_sqrt) * _flare_states.initial_height_rate_setpoint;

		float pitch_min_rad = flare_ramp_interpolator_sqrt * radians(_param_fw_lnd_fl_pmin.get()) +
				      (1.0f - flare_ramp_interpolator_sqrt) * _flare_states.initial_pitch;
		float pitch_max_rad = flare_ramp_interpolator_sqrt * radians(_param_fw_lnd_fl_pmax.get()) +
				      (1.0f - flare_ramp_interpolator_sqrt) * _flare_states.initial_pitch;

		if (_param_fw_lnd_td_time.get() > FLT_EPSILON) {
			const float touchdown_time = math::max(_param_fw_lnd_td_time.get(), _param_fw_lnd_fl_time.get());

			const float touchdown_interpolator = math::constrain((seconds_since_flare_start - touchdown_time) /
							     POST_TOUCHDOWN_CLAMP_TIME, 0.0f,
							     1.0f);

			pitch_max_rad = touchdown_interpolator * math::radians(_param_rwto_psp.get()) + (1.0f - touchdown_interpolator) *
					pitch_max_rad;
			pitch_min_rad = touchdown_interpolator * math::radians(_param_rwto_psp.get()) + (1.0f - touchdown_interpolator) *
					pitch_min_rad;
		}

		// idle throttle may be >0 for internal combustion engines
		// normally set to zero for electric motors
		// Ramp throttle from current value to idle over flare duration
		const float throttle_max = flare_ramp_interpolator_sqrt * _param_fw_thr_idle.get() +
					   (1.0f - flare_ramp_interpolator_sqrt) * _flare_states.initial_throttle;

		const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
			.timestamp = now,
			.altitude = altitude_setpoint,
			.height_rate = height_rate_setpoint,
			.equivalent_airspeed = airspeed_land,
			.pitch_direct = NAN,
			.throttle_direct = NAN
		};

		_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

		_ctrl_configuration_handler.setPitchMin(pitch_min_rad);
		_ctrl_configuration_handler.setPitchMax(pitch_max_rad);
		_ctrl_configuration_handler.setThrottleMax(throttle_max);
		_ctrl_configuration_handler.setThrottleMin(_param_fw_thr_idle.get());
		_ctrl_configuration_handler.setDisableUnderspeedProtection(true);

	} else {

		// follow the glide slope

		/* lateral guidance */

		const Vector2f local_approach_entrance = local_land_point - landing_approach_vector;

		const DirectionalGuidanceOutput sp = navigateLine(local_approach_entrance, local_land_point, local_position,
						     ground_speed,
						     _wind_vel);

		fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
		fw_lateral_ctrl_sp.timestamp = hrt_absolute_time();
		fw_lateral_ctrl_sp.course = sp.course_setpoint;
		fw_lateral_ctrl_sp.lateral_acceleration = sp.lateral_acceleration_feedforward;
		_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);

		_ctrl_configuration_handler.setLateralAccelMax(rollAngleToLateralAccel(getMaxRollAngleNearGround(_current_altitude,
				terrain_alt)));

		/* longitudinal guidance */

		// Open the desired max sink rate to encompass the glide slope.
		// x/sqrt(x^2+1) = sin(arctan(x))
		const float glide_slope_sink_rate = airspeed_land * glide_slope / sqrtf(glide_slope * glide_slope + 1.0f);
		const float desired_max_sinkrate = math::max(glide_slope_sink_rate, _param_sinkrate_target.get());

		const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
			.timestamp = hrt_absolute_time(),
			.altitude = altitude_setpoint,
			.height_rate = NAN,
			.equivalent_airspeed = airspeed_land,
			.pitch_direct = NAN,
			.throttle_direct = NAN
		};

		_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

		_ctrl_configuration_handler.setThrottleMin(_param_fw_thr_idle.get());
		_ctrl_configuration_handler.setThrottleMax(_landed ? _param_fw_thr_idle.get() : NAN);
		_ctrl_configuration_handler.setSinkRateTarget(desired_max_sinkrate);
	}

	fixed_wing_runway_control_s fw_runway_control{};
	fw_runway_control.timestamp = now;
	fw_runway_control.runway_takeoff_state = fixed_wing_runway_control_s::STATE_FLYING; // not in takeoff, use FLYING as default
	fw_runway_control.wheel_steering_enabled = true;
	fw_runway_control.wheel_steering_nudging_rate = _param_fw_lnd_nudge.get() > LandingNudgingOption::kNudgingDisabled ?
			_sticks.getYaw() : 0.f;
	fw_runway_control.wheel_steering_heading_rad = NAN;

	// Phase 5 wheel arbitration. Accepted final LAND can prepare a PX4-only frozen heading;
	// visual guidance and lateral rollout correction still wait for landed. It replaces wheel fields
	// that would otherwise leave the
	// attitude controller holding whatever heading it last cached. `NAN` above is not a release:
	// it is defined to *preserve* the cached setpoint, which is why the release path in the arbiter
	// costs an explicit `wheel_steering_neutral` cycle. The nudge rate, the takeoff state and the
	// whole longitudinal path -- including the native Landing throttle schedule published above --
	// are untouched.
	apply_phase5_rollout_wheel_control(fw_runway_control);

	publish_runway_control(fw_runway_control);

	_flaps_setpoint = _param_fw_flaps_lnd_scl.get();
	_spoilers_setpoint = _param_fw_spoilers_lnd.get();

	// deploy gear as soon as we're in land mode, if not already done before
	_new_landing_gear_position = landing_gear_s::GEAR_DOWN;

	if (!_vehicle_status.in_transition_to_fw) {
		publishLocalPositionSetpoint(pos_sp_curr);
	}

	landing_status_publish();
}

void
FixedWingModeManager::control_auto_landing_circular(const hrt_abstime &now, const float control_interval,
		const Vector2f &ground_speed, const position_setpoint_s &pos_sp_curr)
{
	if (_time_started_landing == 0) {
		// save time at which we started landing and reset landing abort status
		reset_landing_state();
		_time_started_landing = now;
	}

	const float airspeed_land = (_param_fw_lnd_airspd.get() > FLT_EPSILON) ? _param_fw_lnd_airspd.get() :
				    _param_fw_airspd_min.get();

	_ctrl_configuration_handler.setEnforceLowHeightCondition(true);


	const Vector2f local_position{_local_pos.x, _local_pos.y};

	if (!_local_landing_orbit_center.isAllFinite()) {
		_local_landing_orbit_center = _position_setpoint_current_valid
					      ? _global_local_proj_ref.project(pos_sp_curr.lat, pos_sp_curr.lon)
					      : local_position;
	}

	const bool abort_on_terrain_timeout = checkLandingAbortBitMask(_param_fw_lnd_abort.get(),
					      position_controller_landing_status_s::TERRAIN_TIMEOUT);
	const float terrain_alt = getLandingTerrainAltitudeEstimate(now, pos_sp_curr.alt, false, abort_on_terrain_timeout);

	// flare at the maximum of the altitude determined by the time before touchdown and a minimum flare altitude
	const float flare_rel_alt = math::max(_param_fw_lnd_fl_time.get() * _local_pos.vz, _param_fw_lnd_flalt.get());

	float loiter_radius = fabsf(pos_sp_curr.loiter_radius);
	bool loiter_direction_ccw = pos_sp_curr.loiter_direction_counter_clockwise;

	if (loiter_radius < FLT_EPSILON) {
		loiter_radius = fabsf(_param_nav_loiter_rad.get());
		loiter_direction_ccw = _param_nav_loiter_rad.get() < -FLT_EPSILON;
	}

	if ((_current_altitude < terrain_alt + flare_rel_alt) || _flare_states.flaring) {
		// flare and land with minimal speed

		// flaring is a "point of no return"
		if (!_flare_states.flaring) {
			_flare_states.flaring = true;
			_flare_states.start_time = now;
			_flare_states.initial_height_rate_setpoint = -_local_pos.vz;
			_flare_states.initial_pitch = _pitch;
			_flare_states.initial_throttle = math::min(_throttle, _param_fw_thr_max.get());
			events::send(events::ID("fixedwing_position_control_landing_circle_flaring"), events::Log::Info,
				     "Landing, flaring");
		}

		// ramp in flare limits and setpoints with the flare time, command a soft touchdown
		const float seconds_since_flare_start = hrt_elapsed_time(&_flare_states.start_time) * 1.e-6f;
		const float flare_ramp_interpolator = math::constrain(seconds_since_flare_start / _param_fw_lnd_fl_time.get(), 0.0f,
						      1.0f);

		/* lateral guidance first, because npfg will adjust the airspeed setpoint if necessary */
		const DirectionalGuidanceOutput sp = navigateLoiter(_local_landing_orbit_center, local_position, loiter_radius,
						     loiter_direction_ccw,
						     ground_speed, _wind_vel);
		fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
		fw_lateral_ctrl_sp.timestamp = now;
		fw_lateral_ctrl_sp.course = sp.course_setpoint;
		fw_lateral_ctrl_sp.lateral_acceleration = sp.lateral_acceleration_feedforward;

		_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);
		/* longitudinal guidance */

		const float flare_ramp_interpolator_sqrt = sqrtf(flare_ramp_interpolator);

		const float height_rate_setpoint = flare_ramp_interpolator_sqrt * (-_param_fw_lnd_fl_sink.get()) +
						   (1.0f - flare_ramp_interpolator_sqrt) * _flare_states.initial_height_rate_setpoint;

		float pitch_min_rad = flare_ramp_interpolator_sqrt * radians(_param_fw_lnd_fl_pmin.get()) +
				      (1.0f - flare_ramp_interpolator_sqrt) * _flare_states.initial_pitch;
		float pitch_max_rad = flare_ramp_interpolator_sqrt * radians(_param_fw_lnd_fl_pmax.get()) +
				      (1.0f - flare_ramp_interpolator_sqrt) * _flare_states.initial_pitch;

		if (_param_fw_lnd_td_time.get() > FLT_EPSILON) {
			const float touchdown_time = math::max(_param_fw_lnd_td_time.get(), _param_fw_lnd_fl_time.get());

			const float touchdown_interpolator = math::constrain((seconds_since_flare_start - touchdown_time) /
							     POST_TOUCHDOWN_CLAMP_TIME, 0.0f, 1.0f);

			pitch_max_rad = touchdown_interpolator * math::radians(_param_rwto_psp.get()) + (1.0f - touchdown_interpolator) *
					pitch_max_rad;
			pitch_min_rad = touchdown_interpolator * math::radians(_param_rwto_psp.get()) + (1.0f - touchdown_interpolator) *
					pitch_min_rad;
		}

		// idle throttle may be >0 for internal combustion engines
		// normally set to zero for electric motors
		// Ramp throttle from current value to idle over flare duration
		const float throttle_max = flare_ramp_interpolator_sqrt * _param_fw_thr_idle.get() +
					   (1.0f - flare_ramp_interpolator_sqrt) * _flare_states.initial_throttle;
		const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
			.timestamp = now,
			.altitude = NAN,
			.height_rate = height_rate_setpoint,
			.equivalent_airspeed = airspeed_land,
			.pitch_direct = NAN,
			.throttle_direct = NAN
		};

		_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

		_ctrl_configuration_handler.setPitchMin(pitch_min_rad);
		_ctrl_configuration_handler.setPitchMax(pitch_max_rad);
		_ctrl_configuration_handler.setThrottleMax(throttle_max);
		_ctrl_configuration_handler.setThrottleMin(_param_fw_thr_idle.get());
		_ctrl_configuration_handler.setDisableUnderspeedProtection(true);

	} else {

		// follow the glide slope
		const DirectionalGuidanceOutput sp = navigateLoiter(_local_landing_orbit_center, local_position, loiter_radius,
						     loiter_direction_ccw,
						     ground_speed, _wind_vel);
		fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
		fw_lateral_ctrl_sp.timestamp = now;
		fw_lateral_ctrl_sp.course = sp.course_setpoint;
		fw_lateral_ctrl_sp.lateral_acceleration = sp.lateral_acceleration_feedforward;

		_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);

		/* longitudinal guidance */

		// Open the desired max sink rate to encompass the glide slope.
		// x/sqrt(x^2+1) = sin(arctan(x))
		const float glide_slope = math::radians(_param_fw_lnd_ang.get());
		const float glide_slope_sink_rate = airspeed_land * glide_slope / sqrtf(glide_slope * glide_slope + 1.0f);
		const float desired_max_sinkrate = math::max(glide_slope_sink_rate, _param_sinkrate_target.get());

		const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
			.timestamp = now,
			.altitude = NAN,
			.height_rate = -glide_slope_sink_rate,
			.equivalent_airspeed = airspeed_land,
			.pitch_direct = NAN,
			.throttle_direct = NAN
		};

		_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

		_ctrl_configuration_handler.setThrottleMin(_param_fw_thr_idle.get());
		_ctrl_configuration_handler.setThrottleMax(_landed ? _param_fw_thr_idle.get() : NAN);
		_ctrl_configuration_handler.setSinkRateTarget(desired_max_sinkrate);
	}

	fixed_wing_runway_control_s fw_runway_control{};
	fw_runway_control.timestamp = now;
	fw_runway_control.runway_takeoff_state = fixed_wing_runway_control_s::STATE_FLYING; // not in takeoff, use FLYING as default
	fw_runway_control.wheel_steering_enabled = true;
	fw_runway_control.wheel_steering_nudging_rate = _param_fw_lnd_nudge.get() > LandingNudgingOption::kNudgingDisabled ?
			_sticks.getYaw() : 0.f;
	fw_runway_control.wheel_steering_heading_rad = NAN;

	// Phase 5 wheel arbitration. Accepted final LAND can prepare a PX4-only frozen heading;
	// visual guidance and lateral rollout correction still wait for landed. It replaces wheel fields
	// that would otherwise leave the
	// attitude controller holding whatever heading it last cached. `NAN` above is not a release:
	// it is defined to *preserve* the cached setpoint, which is why the release path in the arbiter
	// costs an explicit `wheel_steering_neutral` cycle. The nudge rate, the takeoff state and the
	// whole longitudinal path -- including the native Landing throttle schedule published above --
	// are untouched.
	apply_phase5_rollout_wheel_control(fw_runway_control);

	publish_runway_control(fw_runway_control);

	_ctrl_configuration_handler.setLateralAccelMax(rollAngleToLateralAccel(getMaxRollAngleNearGround(_current_altitude,
			terrain_alt)));

	_flaps_setpoint = _param_fw_flaps_lnd_scl.get();
	_spoilers_setpoint = _param_fw_spoilers_lnd.get();

	if (!_vehicle_status.in_transition_to_fw) {
		publishLocalPositionSetpoint(pos_sp_curr);
	}

	landing_status_publish();
	publishOrbitStatus(pos_sp_curr);
}

void
FixedWingModeManager::control_manual_altitude(const float control_interval, const Vector2d &curr_pos,
		const Vector2f &ground_speed)
{
	updateManualTakeoffStatus();

	const float height_rate_sp = getManualHeightRateSetpoint();

	// TECS may try to pitch down to gain airspeed if we underspeed, constrain the pitch when underspeeding if we are
	// just passed launch
	const float min_pitch = (_completed_manual_takeoff) ? NAN :
				MIN_PITCH_DURING_MANUAL_TAKEOFF;

	float throttle_max = NAN;

	// enable the operator to kill the throttle on ground
	if (_landed && (_manual_control_setpoint_for_airspeed < THROTTLE_THRESH)) {
		throttle_max = 0.0f;
	}

	const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
		.timestamp = hrt_absolute_time(),
		.altitude = NAN,
		.height_rate = height_rate_sp,
		.equivalent_airspeed = get_manual_airspeed_setpoint(),
		.pitch_direct = NAN,
		.throttle_direct = NAN
	};

	_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

	_ctrl_configuration_handler.setPitchMin(min_pitch);
	_ctrl_configuration_handler.setThrottleMax(throttle_max);

	const float roll_body = _sticks.getRoll() * radians(_param_fw_r_lim.get());
	const DirectionalGuidanceOutput sp = {.course_setpoint = NAN, .lateral_acceleration_feedforward = rollAngleToLateralAccel(roll_body)};
	fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
	fw_lateral_ctrl_sp.timestamp = hrt_absolute_time();
	fw_lateral_ctrl_sp.course = sp.course_setpoint;
	fw_lateral_ctrl_sp.lateral_acceleration = sp.lateral_acceleration_feedforward;
	_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);
}

void
FixedWingModeManager::control_manual_position(const hrt_abstime now, const float control_interval,
		const Vector2d &curr_pos,
		const Vector2f &ground_speed)
{
	updateManualTakeoffStatus();

	const float height_rate_sp = getManualHeightRateSetpoint();

	// TECS may try to pitch down to gain airspeed if we underspeed, constrain the pitch when underspeeding if we are
	// just passed launch
	const float min_pitch = (_completed_manual_takeoff) ? NAN :
				MIN_PITCH_DURING_MANUAL_TAKEOFF;

	float throttle_max = NAN;

	// enable the operator to kill the throttle on ground
	if (_landed && (_manual_control_setpoint_for_airspeed < THROTTLE_THRESH)) {
		throttle_max = 0.0f;
	}

	if (_local_pos.xy_reset_counter != _xy_reset_counter) {
		_time_last_xy_reset = now;
	}

	/* heading control */
	// TODO: either make it course hold (easier) or a real heading hold (minus all the complexity here)
	if (fabsf(_sticks.getRoll()) < HDG_HOLD_MAN_INPUT_THRESH &&
	    fabsf(_sticks.getYaw()) < HDG_HOLD_MAN_INPUT_THRESH) {

		/* heading / roll is zero, lock onto current heading */
		if (fabsf(_yawrate) < HDG_HOLD_YAWRATE_THRESH && !_yaw_lock_engaged) {
			// little yaw movement, lock to current heading
			_yaw_lock_engaged = true;
		}

		/* user tries to do a takeoff in heading hold mode, reset the yaw setpoint on every iteration
			to make sure the plane does not start rolling
		*/
		if (!_completed_manual_takeoff) {
			_hdg_hold_enabled = false;
			_yaw_lock_engaged = true;
		}

		if (_yaw_lock_engaged) {

			const Vector2f curr_pos_local{_local_pos.x, _local_pos.y};

			if (!_hdg_hold_enabled) {
				// just switched back from non heading-hold to heading hold
				_hdg_hold_enabled = true;
				_hdg_hold_yaw = _yaw;

				_hdg_hold_position = curr_pos_local;
			}

			// if there's a reset-by-fusion, the ekf needs some time to converge,
			// therefore we go into track holiding for 2 seconds
			if (now - _time_last_xy_reset < 2_s) {
				_hdg_hold_position = curr_pos_local;
			}

			const DirectionalGuidanceOutput sp = navigateLine(_hdg_hold_position, _hdg_hold_yaw, curr_pos_local, ground_speed,
							     _wind_vel);
			fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
			fw_lateral_ctrl_sp.timestamp = now;
			fw_lateral_ctrl_sp.course = sp.course_setpoint;
			fw_lateral_ctrl_sp.lateral_acceleration = sp.lateral_acceleration_feedforward;

			_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);
		}
	}

	const fixed_wing_longitudinal_setpoint_s fw_longitudinal_control_sp = {
		.timestamp = hrt_absolute_time(),
		.altitude = NAN,
		.height_rate = height_rate_sp,
		.equivalent_airspeed = get_manual_airspeed_setpoint(),
		.pitch_direct = NAN,
		.throttle_direct = NAN
	};

	_longitudinal_ctrl_sp_pub.publish(fw_longitudinal_control_sp);

	_ctrl_configuration_handler.setPitchMin(min_pitch);
	_ctrl_configuration_handler.setThrottleMax(throttle_max);

	if (!_yaw_lock_engaged || fabsf(_sticks.getRoll()) >= HDG_HOLD_MAN_INPUT_THRESH ||
	    fabsf(_sticks.getYaw()) >= HDG_HOLD_MAN_INPUT_THRESH) {

		_hdg_hold_enabled = false;
		_yaw_lock_engaged = false;

		const float roll_body = _sticks.getRoll() * radians(_param_fw_r_lim.get());
		fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
		fw_lateral_ctrl_sp.timestamp = hrt_absolute_time();
		fw_lateral_ctrl_sp.lateral_acceleration = rollAngleToLateralAccel(roll_body);
		_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);
	}
}

float FixedWingModeManager::rollAngleToLateralAccel(float roll_body) const
{
	return tanf(roll_body) * CONSTANTS_ONE_G;
}

void FixedWingModeManager::control_backtransition_heading_hold()
{
	if (!PX4_ISFINITE(_backtrans_heading)) {
		_backtrans_heading = _local_pos.heading;
	}

	fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
	fw_lateral_ctrl_sp.timestamp = hrt_absolute_time();
	fw_lateral_ctrl_sp.airspeed_direction = _backtrans_heading;
	_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);
}

void FixedWingModeManager::control_backtransition_line_follow(const Vector2f &ground_speed,
		const position_setpoint_s &pos_sp_curr)
{
	Vector2f curr_pos_local{_local_pos.x, _local_pos.y};
	Vector2f curr_wp_local = _global_local_proj_ref.project(pos_sp_curr.lat, pos_sp_curr.lon);

	// Set the position where the backtransition started the first ime we pass through here.
	// Will get reset if not in transition anymore.
	if (!_lpos_where_backtrans_started.isAllFinite()) {
		_lpos_where_backtrans_started = curr_pos_local;
	}

	DirectionalGuidanceOutput sp = {.course_setpoint = NAN, .lateral_acceleration_feedforward = 0.f};

	if (_control_mode.flag_control_position_enabled) {
		sp = navigateLine(_lpos_where_backtrans_started, curr_wp_local, curr_pos_local, ground_speed, _wind_vel);
	}

	fixed_wing_lateral_setpoint_s fw_lateral_ctrl_sp{empty_lateral_control_setpoint};
	fw_lateral_ctrl_sp.timestamp = hrt_absolute_time();
	fw_lateral_ctrl_sp.course = sp.course_setpoint;
	fw_lateral_ctrl_sp.lateral_acceleration = sp.lateral_acceleration_feedforward;
	_lateral_ctrl_sp_pub.publish(fw_lateral_ctrl_sp);
}

void
FixedWingModeManager::Run()
{
	if (should_exit()) {
		_local_pos_sub.unregisterCallback();
		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_loop_perf);

	_vehicle_status_sub.update(&_vehicle_status);

	/* only run controller if position changed and we are not running an external mode*/

	const bool is_external_nav_state = (_vehicle_status.nav_state >= vehicle_status_s::NAVIGATION_STATE_EXTERNAL1)
					   && (_vehicle_status.nav_state <= vehicle_status_s::NAVIGATION_STATE_EXTERNAL8);

	if (is_external_nav_state) {
		// this will cause the configuration handler to publish immediately the next time an internal flight
		// mode is active
		_ctrl_configuration_handler.resetLastPublishTime();

		// The approved Phase 3-to-mission chain is an internal-mode chain. An external
		// (Offboard/FlightTask) nav state is an exit from it, so the record is still evaluated on
		// this path even though no new estimate is available; any position offered here is stale by
		// construction and can therefore never extend a capture.
		update_landing_session(hrt_absolute_time());

		// The rollout arbiter is evaluated on this path too, so an exit from an internal mode ends
		// the arbitration in the same cycle rather than leaving the last verdict standing until the
		// next position update. There is no new estimate to re-evaluate the evidence against here,
		// and none is needed: leaving auto is itself the exit.
		update_phase5_rollout(hrt_absolute_time());
		// No controller runs on this path and none publishes the wheel topic, so the arbiter owns no
		// wheel content here whatever its verdict says. `_control_mode_current` is not read: it still
		// holds the last internal cycle's mode, and this path is precisely the one it does not describe.
		publish_phase5_rollout_status(hrt_absolute_time(), Phase5Rollout::PUBLISHER_ELSEWHERE);
		publish_phase5_landing_evidence_status(hrt_absolute_time());

	} else if (_local_pos_sub.update(&_local_pos)) {

		const hrt_abstime now = _local_pos.timestamp;

		const float control_interval = math::constrain((now - _last_time_position_control_called) * 1e-6f,
					       MIN_AUTO_TIMESTEP, MAX_AUTO_TIMESTEP);
		_last_time_position_control_called = now;

		// check for parameter updates
		if (_parameter_update_sub.updated()) {
			// clear update
			parameter_update_s pupdate;
			_parameter_update_sub.copy(&pupdate);

			// update parameters from storage
			parameters_update();
		}

		vehicle_global_position_s gpos;

		if (_global_pos_sub.update(&gpos)) {
			_current_latitude = gpos.lat;
			_current_longitude = gpos.lon;
			_current_global_position_timestamp = gpos.timestamp;
		}

		if (_local_pos.z_global && PX4_ISFINITE(_local_pos.ref_alt)) {
			_reference_altitude = _local_pos.ref_alt;

		} else {
			_reference_altitude = 0.f;
		}

		_current_altitude = -_local_pos.z + _reference_altitude; // Altitude AMSL in meters

		// handle estimator reset events. we only adjust setpoins for manual modes
		if (_control_mode.flag_control_manual_enabled) {
			// adjust navigation waypoints in position control mode
			if (_control_mode.flag_control_altitude_enabled && _control_mode.flag_control_velocity_enabled
			    && _local_pos.xy_reset_counter != _xy_reset_counter) {

				// reset heading hold flag, which will re-initialise position control
				_hdg_hold_enabled = false;
			}
		}

		// Convert Local setpoints to global setpoints
		if (!_global_local_proj_ref.isInitialized()
		    || (_global_local_proj_ref.getProjectionReferenceTimestamp() != _local_pos.ref_timestamp)
		    || (_local_pos.xy_reset_counter != _xy_reset_counter)) {

			double reference_latitude = 0.;
			double reference_longitude = 0.;

			if (_local_pos.xy_global && PX4_ISFINITE(_local_pos.ref_lat) && PX4_ISFINITE(_local_pos.ref_lon)) {
				reference_latitude = _local_pos.ref_lat;
				reference_longitude = _local_pos.ref_lon;
			}

			_global_local_proj_ref.initReference(reference_latitude, reference_longitude,
							     _local_pos.ref_timestamp);
		}

		if (_control_mode.flag_control_offboard_enabled) {
			trajectory_setpoint_s trajectory_setpoint;

			if (_trajectory_setpoint_sub.update(&trajectory_setpoint)) {
				bool valid_setpoint = false;
				_pos_sp_triplet = {}; // clear any existing
				_pos_sp_triplet.timestamp = trajectory_setpoint.timestamp;
				_pos_sp_triplet.current.timestamp = trajectory_setpoint.timestamp;
				_pos_sp_triplet.current.cruising_speed = NAN; // ignored
				_pos_sp_triplet.current.cruising_throttle = NAN; // ignored
				_pos_sp_triplet.current.vx = NAN;
				_pos_sp_triplet.current.vy = NAN;
				_pos_sp_triplet.current.vz = NAN;
				_pos_sp_triplet.current.lat = static_cast<double>(NAN);
				_pos_sp_triplet.current.lon = static_cast<double>(NAN);
				_pos_sp_triplet.current.alt = NAN;

				if (Vector3f(trajectory_setpoint.position).isAllFinite()) {
					if (_global_local_proj_ref.isInitialized()) {
						double lat;
						double lon;
						_global_local_proj_ref.reproject(trajectory_setpoint.position[0], trajectory_setpoint.position[1], lat, lon);
						valid_setpoint = true;
						_pos_sp_triplet.current.type = position_setpoint_s::SETPOINT_TYPE_POSITION;
						_pos_sp_triplet.current.lat = lat;
						_pos_sp_triplet.current.lon = lon;
						_pos_sp_triplet.current.alt = _reference_altitude - trajectory_setpoint.position[2];
					}

				}

				if (Vector3f(trajectory_setpoint.velocity).isAllFinite()) {
					valid_setpoint = true;
					_pos_sp_triplet.current.type = position_setpoint_s::SETPOINT_TYPE_POSITION;
					_pos_sp_triplet.current.vx = trajectory_setpoint.velocity[0];
					_pos_sp_triplet.current.vy = trajectory_setpoint.velocity[1];
					_pos_sp_triplet.current.vz = trajectory_setpoint.velocity[2];

					if (Vector3f(trajectory_setpoint.acceleration).isAllFinite()) {
						Vector2f velocity_sp_2d(trajectory_setpoint.velocity[0], trajectory_setpoint.velocity[1]);
						Vector2f normalized_velocity_sp_2d = velocity_sp_2d.normalized();
						Vector2f acceleration_sp_2d(trajectory_setpoint.acceleration[0], trajectory_setpoint.acceleration[1]);
						Vector2f acceleration_normal = acceleration_sp_2d - acceleration_sp_2d.dot(normalized_velocity_sp_2d) *
									       normalized_velocity_sp_2d;
						float direction = -normalized_velocity_sp_2d.cross(acceleration_normal.normalized());
						_pos_sp_triplet.current.loiter_radius = direction * velocity_sp_2d.norm() * velocity_sp_2d.norm() /
											acceleration_normal.norm();

					} else {
						_pos_sp_triplet.current.loiter_radius = NAN;
					}
				}

				_position_setpoint_current_valid = valid_setpoint;
			}

		} else {
			if (_pos_sp_triplet_sub.update(&_pos_sp_triplet)) {

				_position_setpoint_previous_valid = PX4_ISFINITE(_pos_sp_triplet.previous.lat)
								    && PX4_ISFINITE(_pos_sp_triplet.previous.lon)
								    && PX4_ISFINITE(_pos_sp_triplet.previous.alt);

				_position_setpoint_current_valid = PX4_ISFINITE(_pos_sp_triplet.current.lat)
								   && PX4_ISFINITE(_pos_sp_triplet.current.lon)
								   && PX4_ISFINITE(_pos_sp_triplet.current.alt);

				_position_setpoint_next_valid = PX4_ISFINITE(_pos_sp_triplet.next.lat)
								&& PX4_ISFINITE(_pos_sp_triplet.next.lon)
								&& PX4_ISFINITE(_pos_sp_triplet.next.alt);

				// reset the altitude foh (first order hold) logic
				_min_current_sp_distance_xy = FLT_MAX;
			}
		}

		airspeed_poll();
		manual_control_setpoint_poll();
		vehicle_attitude_poll();
		vehicle_attitude_setpoint_poll();
		vehicle_command_poll();
		vehicle_control_mode_poll();
		wind_poll(now);

		if (_vehicle_land_detected_sub.updated()) {
			vehicle_land_detected_s vehicle_land_detected;

			if (_vehicle_land_detected_sub.update(&vehicle_land_detected)) {
				_landed = vehicle_land_detected.landed;
				// Kept so the Phase 5 gate can tell "down" from "no longer being told". Both the flag
				// and the sample's own hrt stamp are the land detector's; nothing here re-stamps them
				// with a local clock, which would make a silent publisher look live forever.
				_landed_timestamp = vehicle_land_detected.timestamp;
			}
		}

		// Phase 5 session record. Evaluated here, after `_vehicle_status_sub.update`,
		// `vehicle_control_mode_poll` and the global position update, so the arming edge, the
		// navigation state and the vehicle_global_position sample are all from the same cycle. It
		// runs in every mode rather than inside the takeoff controller, so the pre-Arm capture
		// reflects the actual estimate observed while disarmed and does not depend on
		// GroundAlignment's takeoff-only reset.
		//
		// The cycle is identified by `now` — the same stamp this cycle hands to `_ground_alignment`
		// below, and therefore the same one it writes into an accepted completed handoff. The record
		// resolves that stamp back to the estimate it observed on that cycle, so the handoff capture
		// is the position at acceptance rather than one the vehicle has moved on from since. It also
		// must be evaluated before the mode dispatch: leaving the takeoff mode below calls
		// `reset_takeoff_state()`, which clears the completed handoff the record still has to read.
		update_landing_session(now);

		// Phase 5 rollout arbitration, immediately after the record it is scoped to. Evaluated here
		// rather than inside the landing controllers so the disarm approval is a property of the
		// flight: a rollout does not stop being a rollout because the LAND item has just completed
		// and the landing controllers have stopped running.
		update_phase5_rollout(now);
		// The rollout status is published at the end of the cycle instead, beside the wheel publish it
		// describes: the publisher it has to name is this cycle's dispatched mode, and
		// `set_control_mode_current()` has not run yet at this point. Publishing it here would report
		// the previous cycle's publisher as this cycle's ownership.
		publish_phase5_landing_evidence_status(now);

		if (!_vehicle_status.in_transition_mode) {
			// reset position of backtransition start if not in transition
			_lpos_where_backtrans_started = Vector2f(NAN, NAN);
			_backtrans_heading = NAN;
		}


		Vector2d curr_pos(_current_latitude, _current_longitude);
		Vector2f ground_speed(_local_pos.vx, _local_pos.vy);

		set_control_mode_current(now);

		update_in_air_states(now);

		// restore nominal TECS parameters in case changed intermittently (e.g. in landing handling)

		// restore lateral-directional guidance parameters (changed in takeoff mode)
		_directional_guidance.setPeriod(_param_npfg_period.get());

		// by default no flaps/spoilers, is overwritten below in certain modes
		_flaps_setpoint = 0.f;
		_spoilers_setpoint = 0.f;

		// by default set speed weight to the param value, can be overwritten inside the methods below
		_ctrl_configuration_handler.setSpeedWeight(_param_t_spdweight.get());

		if (_control_mode_current != FW_POSCTRL_MODE_AUTO_LANDING_STRAIGHT
		    && _control_mode_current != FW_POSCTRL_MODE_AUTO_LANDING_CIRCULAR) {
			reset_landing_state();
		}

		if (_control_mode_current != FW_POSCTRL_MODE_AUTO_TAKEOFF
		    && _control_mode_current != FW_POSCTRL_MODE_AUTO_TAKEOFF_NO_NAV) {
			reset_takeoff_state();
		}

		int8_t old_landing_gear_position = _new_landing_gear_position;
		_new_landing_gear_position = landing_gear_s::GEAR_KEEP; // is overwritten in Takeoff and Land

		switch (_control_mode_current) {
		case FW_POSCTRL_MODE_AUTO: {
				control_auto(control_interval, curr_pos, ground_speed, _pos_sp_triplet.previous, _pos_sp_triplet.current,
					     _pos_sp_triplet.next);
				break;
			}

		case FW_POSCTRL_MODE_AUTO_ALTITUDE: {
				control_auto_fixed_bank_alt_hold();
				break;
			}

		case FW_POSCTRL_MODE_AUTO_CLIMBRATE: {
				control_auto_descend();
				break;
			}

		case FW_POSCTRL_MODE_AUTO_LANDING_STRAIGHT: {
				control_auto_landing_straight(now, control_interval, ground_speed, _pos_sp_triplet.previous,
							      _pos_sp_triplet.current);
				break;
			}

		case FW_POSCTRL_MODE_AUTO_LANDING_CIRCULAR: {
				control_auto_landing_circular(now, control_interval, ground_speed, _pos_sp_triplet.current);
				break;
			}

		case FW_POSCTRL_MODE_AUTO_PATH: {
				control_auto_path(control_interval, curr_pos, ground_speed, _pos_sp_triplet.current);
				break;
			}

		case FW_POSCTRL_MODE_AUTO_TAKEOFF: {
				control_auto_takeoff(now, control_interval, curr_pos, ground_speed, _pos_sp_triplet.current);
				break;
			}

		case FW_POSCTRL_MODE_AUTO_TAKEOFF_NO_NAV: {
				control_auto_takeoff_no_nav(_local_pos.timestamp, control_interval, _pos_sp_triplet.current.alt);
				break;
			}

		case FW_POSCTRL_MODE_MANUAL_POSITION: {
				control_manual_position(now, control_interval, curr_pos, ground_speed);
				break;
			}

		case FW_POSCTRL_MODE_MANUAL_ALTITUDE: {
				control_manual_altitude(control_interval, curr_pos, ground_speed);
				break;
			}

		case FW_POSCTRL_MODE_OTHER: {
				break;
			}

		case FW_POSCTRL_MODE_TRANSITION_TO_HOVER_LINE_FOLLOW: {
				control_backtransition_line_follow(ground_speed, _pos_sp_triplet.current);
				break;
			}

		case FW_POSCTRL_MODE_TRANSITION_TO_HOVER_HEADING_HOLD: {
				control_backtransition_heading_hold();
				break;
			}
		}

		// The rollout publisher, after the dispatch so it knows which controller published this
		// cycle. It publishes nothing on any cycle a controller already owns -- see the gate -- so
		// this is a no-op before the LAND item completes, through a takeoff ground roll, and whenever
		// the arbiter is not the authority.
		publish_phase5_rollout_wheel_control(now);

		// The rollout status, once the cycle's publisher is known. Same cycle, same `now`, and after
		// every controller that could have written the wheel topic -- so the ownership it reports is
		// the one the topic actually carries rather than the arbiter's own belief about it.
		publish_phase5_rollout_status(now, phase5_rollout_wheel_publisher());

		if (_control_mode_current != FW_POSCTRL_MODE_OTHER) {
			_ctrl_configuration_handler.update(now);
		}

		// only publish status in full FW mode
		if (_vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING
		    || _vehicle_status.in_transition_mode) {
			publish_lateral_guidance_status(now);

		}

		// if there's any change in landing gear setpoint publish it
		if (_new_landing_gear_position != old_landing_gear_position
		    && _new_landing_gear_position != landing_gear_s::GEAR_KEEP) {

			landing_gear_s landing_gear = {};
			landing_gear.landing_gear = _new_landing_gear_position;
			landing_gear.timestamp = now;
			_landing_gear_pub.publish(landing_gear);
		}

		// In Manual modes flaps and spoilers are directly controlled in the Attitude controller and not published here
		if (_control_mode.flag_control_auto_enabled
		    && _vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) {
			normalized_unsigned_setpoint_s flaps_setpoint;
			flaps_setpoint.normalized_setpoint = _flaps_setpoint;
			flaps_setpoint.timestamp = now;
			_flaps_setpoint_pub.publish(flaps_setpoint);

			normalized_unsigned_setpoint_s spoilers_setpoint;
			spoilers_setpoint.normalized_setpoint = _spoilers_setpoint;
			spoilers_setpoint.timestamp = now;
			_spoilers_setpoint_pub.publish(spoilers_setpoint);
		}

		_xy_reset_counter = _local_pos.xy_reset_counter;

		perf_end(_loop_perf);
	}
}

void
FixedWingModeManager::reset_takeoff_state()
{
	_runway_takeoff.reset();
	_ground_alignment.reset();
	_phase3_handoff_heading_hold_active = false;

	_launchDetector.reset();

	_launch_detected = false;

	_time_launch_detected = 0;

	_takeoff_ground_alt = _current_altitude;
}

void
FixedWingModeManager::reset_landing_state()
{
	_time_started_landing = 0;

	_flare_states = FlareStates{};

	_local_landing_orbit_center.setNaN();
	_lateral_touchdown_position_offset = 0.0f;

	_last_time_terrain_alt_was_valid = 0;

	// reset abort land, unless loitering after an abort
	if ((_landing_abort_status && (_pos_sp_triplet.current.type != position_setpoint_s::SETPOINT_TYPE_LOITER)) ||
	    (_landing_abort_status && _param_fw_lnd_abort.get() == 0)) {

		updateLandingAbortStatus(position_controller_landing_status_s::NOT_ABORTED);
	}
}

float FixedWingModeManager::getMaxRollAngleNearGround(const float altitude, const float terrain_altitude) const
{
	if (!PX4_ISFINITE(altitude) || !PX4_ISFINITE(terrain_altitude)) {
		return math::radians(_param_fw_r_lim.get());
	}

	// we want the wings level when at the wing height above ground
	const float height_above_ground = math::max(altitude - (terrain_altitude + _param_fw_wing_height.get()), 0.0f);

	// this is a conservative (linear) approximation of the roll angle that would cause wing tip strike
	// roll strike = arcsin( 2 * height / span )
	// d(roll strike)/d(height) = 2 / span / cos(2 * height / span)
	// d(roll strike)/d(height) (@height=0) = 2 / span
	// roll strike ~= 2 * height / span

	return  math::constrain(2.f * height_above_ground / _param_fw_wing_span.get(), 0.f,
				math::radians(_param_fw_r_lim.get()));
}


void
FixedWingModeManager::initializeAutoLanding(const hrt_abstime &now, const position_setpoint_s &pos_sp_prev,
		const float land_point_altitude, const Vector2f &local_position, const Vector2f &local_land_point)
{
	if (_time_started_landing == 0) {

		float height_above_land_point;
		Vector2f local_approach_entrance;

		// set the landing approach entrance location when we have just started the landing and store it
		// NOTE: the landing approach vector is relative to the land point. ekf resets may cause a local frame
		// jump, so we reference to the land point, which is globally referenced and will update
		if (_position_setpoint_previous_valid) {
			height_above_land_point = pos_sp_prev.alt - land_point_altitude;
			local_approach_entrance = _global_local_proj_ref.project(pos_sp_prev.lat, pos_sp_prev.lon);

		} else {
			// no valid previous waypoint, construct one from the glide slope and direction from current
			// position to land point

			// NOTE: this is not really a supported use case at the moment, this is just bandaiding any
			// ill-advised usage of the current implementation

			// TODO: proper handling of on-the-fly landing points would need to involve some more sophisticated
			// landing pattern generation and corresponding logic

			height_above_land_point = _current_altitude - land_point_altitude;
			local_approach_entrance = local_position;
		}

		_landing_approach_entrance_rel_alt = math::max(height_above_land_point, FLT_EPSILON);

		const Vector2f landing_approach_vector = local_land_point - local_approach_entrance;
		float landing_approach_distance = landing_approach_vector.norm();

		const float max_glide_slope = tanf(math::radians(_param_fw_lnd_ang.get()));
		const float glide_slope = _landing_approach_entrance_rel_alt / landing_approach_distance;

		if (glide_slope > max_glide_slope) {
			// rescale the landing distance - this will have the same effect as dropping down the approach
			// entrance altitude on the vehicle's behavior. if we reach here.. it means the navigator checks
			// didn't work, or something is using the control_auto_landing_straight() method inappropriately
			landing_approach_distance = _landing_approach_entrance_rel_alt / max_glide_slope;
		}

		if (landing_approach_vector.norm_squared() > FLT_EPSILON) {
			_landing_approach_entrance_offset_vector = -landing_approach_vector.unit_or_zero() * landing_approach_distance;

		} else {
			// land in direction of airframe
			_landing_approach_entrance_offset_vector = Vector2f({cosf(_yaw), sinf(_yaw)}) * landing_approach_distance;
		}

		// save time at which we started landing and reset landing abort status
		reset_landing_state();
		_time_started_landing = now;
	}
}

Vector2f
FixedWingModeManager::calculateTouchdownPosition(const float control_interval, const Vector2f &local_land_position)
{
	if (fabsf(_sticks.getYaw()) > MANUAL_TOUCHDOWN_NUDGE_INPUT_DEADZONE
	    && _param_fw_lnd_nudge.get() > LandingNudgingOption::kNudgingDisabled
	    && !_flare_states.flaring) {
		// laterally nudge touchdown location with yaw stick
		// positive is defined in the direction of a right hand turn starting from the approach vector direction
		const float signed_deadzone_threshold = MANUAL_TOUCHDOWN_NUDGE_INPUT_DEADZONE * math::signNoZero(
				_sticks.getYaw());
		_lateral_touchdown_position_offset += (_sticks.getYaw() - signed_deadzone_threshold) *
						      MAX_TOUCHDOWN_POSITION_NUDGE_RATE * control_interval;
		_lateral_touchdown_position_offset = math::constrain(_lateral_touchdown_position_offset, -_param_fw_lnd_td_off.get(),
						     _param_fw_lnd_td_off.get());
	}

	const Vector2f approach_unit_vector = -_landing_approach_entrance_offset_vector.unit_or_zero();
	const Vector2f approach_unit_normal_vector{-approach_unit_vector(1), approach_unit_vector(0)};

	return local_land_position + approach_unit_normal_vector * _lateral_touchdown_position_offset;
}

Vector2f
FixedWingModeManager::calculateLandingApproachVector() const
{
	Vector2f landing_approach_vector = -_landing_approach_entrance_offset_vector;
	const Vector2f approach_unit_vector = landing_approach_vector.unit_or_zero();
	const Vector2f approach_unit_normal_vector{-approach_unit_vector(1), approach_unit_vector(0)};

	if (_param_fw_lnd_nudge.get() == LandingNudgingOption::kNudgeApproachAngle) {
		// nudge the approach angle -- i.e. we adjust the approach vector to reach from the original approach
		// entrance position to the newly nudged touchdown point
		// NOTE: this lengthens the landing distance.. which will adjust the glideslope height slightly
		landing_approach_vector += approach_unit_normal_vector * _lateral_touchdown_position_offset;
	}

	// if _param_fw_lnd_nudge.get() == LandingNudgingOption::kNudgingDisabled, no nudging

	// if _param_fw_lnd_nudge.get() == LandingNudgingOption::kNudgeApproachPath, the full path (including approach
	// entrance point) is nudged with the touchdown point, which does not require any additions to the approach vector

	return landing_approach_vector;
}

float
FixedWingModeManager::getLandingTerrainAltitudeEstimate(const hrt_abstime &now, const float land_point_altitude,
		const bool abort_on_terrain_measurement_timeout, const bool abort_on_terrain_timeout)
{
	if (_param_fw_lnd_useter.get() > TerrainEstimateUseOnLanding::kDisableTerrainEstimation) {

		if (_local_pos.dist_bottom_valid) {

			const float terrain_estimate = _reference_altitude + -_local_pos.z - _local_pos.dist_bottom;
			_last_valid_terrain_alt_estimate = terrain_estimate;
			_last_time_terrain_alt_was_valid = now;

			return terrain_estimate;
		}

		if (_last_time_terrain_alt_was_valid == 0) {

			const bool terrain_first_measurement_timed_out = (now - _time_started_landing) > TERRAIN_ALT_FIRST_MEASUREMENT_TIMEOUT;

			if (terrain_first_measurement_timed_out && abort_on_terrain_measurement_timeout) {
				updateLandingAbortStatus(position_controller_landing_status_s::TERRAIN_NOT_FOUND);
			}

			return land_point_altitude;
		}

		if (!_local_pos.dist_bottom_valid) {

			const bool terrain_timed_out = (now - _last_time_terrain_alt_was_valid) > TERRAIN_ALT_TIMEOUT;

			if (terrain_timed_out && abort_on_terrain_timeout) {
				updateLandingAbortStatus(position_controller_landing_status_s::TERRAIN_TIMEOUT);
			}

			return _last_valid_terrain_alt_estimate;
		}
	}

	return land_point_altitude;
}

bool FixedWingModeManager::checkLandingAbortBitMask(const uint8_t automatic_abort_criteria_bitmask,
		uint8_t landing_abort_criterion)
{
	// landing abort status contains a manual criterion at abort_status==1, need to subtract 2 to directly compare
	// to automatic criteria bits from the parameter FW_LND_ABORT
	if (landing_abort_criterion <= 1) {
		return false;
	}

	landing_abort_criterion -= 2;

	return ((1 << landing_abort_criterion) & automatic_abort_criteria_bitmask) == (1 << landing_abort_criterion);
}

void FixedWingModeManager::publishLocalPositionSetpoint(const position_setpoint_s &current_waypoint)
{
	vehicle_local_position_setpoint_s local_position_setpoint{};
	local_position_setpoint.timestamp = hrt_absolute_time();

	Vector2f current_setpoint;

	current_setpoint = _closest_point_on_path;

	local_position_setpoint.x = current_setpoint(0);
	local_position_setpoint.y = current_setpoint(1);
	local_position_setpoint.z = _reference_altitude - current_waypoint.alt;
	local_position_setpoint.yaw = NAN;
	local_position_setpoint.yawspeed = NAN;
	local_position_setpoint.vx = NAN;
	local_position_setpoint.vy = NAN;
	local_position_setpoint.vz = NAN;
	local_position_setpoint.acceleration[0] = NAN;
	local_position_setpoint.acceleration[1] = NAN;
	local_position_setpoint.acceleration[2] = NAN;
	_local_pos_sp_pub.publish(local_position_setpoint);
}

void FixedWingModeManager::publishOrbitStatus(const position_setpoint_s pos_sp)
{
	orbit_status_s orbit_status{};
	orbit_status.timestamp = hrt_absolute_time();
	float loiter_radius = pos_sp.loiter_radius * (pos_sp.loiter_direction_counter_clockwise ? -1.f : 1.f);

	if (fabsf(loiter_radius) < FLT_EPSILON) {
		loiter_radius = _param_nav_loiter_rad.get();
	}

	orbit_status.radius = loiter_radius;
	orbit_status.frame = 0; // MAV_FRAME::MAV_FRAME_GLOBAL
	orbit_status.x = static_cast<double>(pos_sp.lat);
	orbit_status.y = static_cast<double>(pos_sp.lon);
	orbit_status.z = pos_sp.alt;
	orbit_status.yaw_behaviour = orbit_status_s::ORBIT_YAW_BEHAVIOUR_HOLD_FRONT_TANGENT_TO_CIRCLE;
	_orbit_status_pub.publish(orbit_status);
}

DirectionalGuidanceOutput FixedWingModeManager::navigateWaypoints(const Vector2f &start_waypoint,
		const Vector2f &end_waypoint,
		const Vector2f &vehicle_pos, const Vector2f &ground_vel, const Vector2f &wind_vel)
{
	const Vector2f start_waypoint_to_end_waypoint = end_waypoint - start_waypoint;
	const Vector2f start_waypoint_to_vehicle = vehicle_pos - start_waypoint;
	const Vector2f end_waypoint_to_vehicle = vehicle_pos - end_waypoint;

	if (start_waypoint_to_end_waypoint.norm() < FLT_EPSILON) {
		// degenerate case: the waypoints are on top of each other, this should only happen when someone uses this
		// method incorrectly. just as a safe guard, call the singular waypoint navigation method.
		return navigateWaypoint(end_waypoint, vehicle_pos, ground_vel, wind_vel);
	}

	if ((start_waypoint_to_end_waypoint.dot(start_waypoint_to_vehicle) < -FLT_EPSILON)
	    && (start_waypoint_to_vehicle.norm() > _directional_guidance.switchDistance(500.0f))) {
		// we are in front of the start waypoint, fly directly to it until we are within switch distance
		return navigateWaypoint(start_waypoint, vehicle_pos, ground_vel, wind_vel);
	}

	if (start_waypoint_to_end_waypoint.dot(end_waypoint_to_vehicle) > FLT_EPSILON) {
		// we are beyond the end waypoint, fly back to it
		// NOTE: this logic ideally never gets executed, as a waypoint switch should happen before passing the
		// end waypoint. however this included here as a safety precaution if any navigator (module) switch condition
		// is missed for any reason. in the future this logic should all be handled in one place in a dedicated
		// flight mode state machine.
		return navigateWaypoint(end_waypoint, vehicle_pos, ground_vel, wind_vel);
	}

	// follow the line segment between the start and end waypoints
	return navigateLine(start_waypoint, end_waypoint, vehicle_pos, ground_vel, wind_vel);
}

DirectionalGuidanceOutput FixedWingModeManager::navigateWaypoint(const Vector2f &waypoint_pos,
		const Vector2f &vehicle_pos,
		const Vector2f &ground_vel, const Vector2f &wind_vel)
{
	const Vector2f vehicle_to_waypoint = waypoint_pos - vehicle_pos;

	if (vehicle_to_waypoint.norm() < FLT_EPSILON) {
		// degenerate case: the vehicle is on top of the single waypoint. (can happen). maintain the last npfg command.
		return DirectionalGuidanceOutput{};
	}

	const Vector2f unit_path_tangent = vehicle_to_waypoint.normalized();
	_closest_point_on_path = waypoint_pos;

	const float path_curvature = 0.f;
	DirectionalGuidanceOutput sp = _directional_guidance.guideToPath(vehicle_pos, ground_vel, wind_vel, unit_path_tangent,
				       _closest_point_on_path, path_curvature);

	return sp;
}

DirectionalGuidanceOutput FixedWingModeManager::navigateLine(const Vector2f &point_on_line_1,
		const Vector2f &point_on_line_2,
		const Vector2f &vehicle_pos, const Vector2f &ground_vel, const Vector2f &wind_vel)
{
	const Vector2f line_segment = point_on_line_2 - point_on_line_1;

	if (line_segment.norm() <= FLT_EPSILON) {
		// degenerate case: line segment has zero length. maintain the last npfg command.
		return DirectionalGuidanceOutput{};
	}

	const Vector2f unit_path_tangent = line_segment.normalized();

	const Vector2f point_1_to_vehicle = vehicle_pos - point_on_line_1;
	_closest_point_on_path = point_on_line_1 + point_1_to_vehicle.dot(unit_path_tangent) * unit_path_tangent;

	const float path_curvature = 0.f;
	const DirectionalGuidanceOutput sp = _directional_guidance.guideToPath(vehicle_pos, ground_vel, wind_vel,
					     unit_path_tangent,
					     _closest_point_on_path, path_curvature);

	return sp;
}

DirectionalGuidanceOutput FixedWingModeManager::navigateLine(const Vector2f &point_on_line,
		const float line_bearing,
		const Vector2f &vehicle_pos, const Vector2f &ground_vel, const Vector2f &wind_vel)
{
	const Vector2f unit_path_tangent{cosf(line_bearing), sinf(line_bearing)};

	const Vector2f point_on_line_to_vehicle = vehicle_pos - point_on_line;
	_closest_point_on_path = point_on_line + point_on_line_to_vehicle.dot(unit_path_tangent) * unit_path_tangent;

	const float path_curvature = 0.f;
	const DirectionalGuidanceOutput sp = _directional_guidance.guideToPath(vehicle_pos, ground_vel, wind_vel,
					     unit_path_tangent,
					     _closest_point_on_path, path_curvature);

	return sp;
}

DirectionalGuidanceOutput FixedWingModeManager::navigateLoiter(const Vector2f &loiter_center,
		const Vector2f &vehicle_pos,
		float radius, bool loiter_direction_counter_clockwise, const Vector2f &ground_vel, const Vector2f &wind_vel)
{
	const float loiter_direction_multiplier = loiter_direction_counter_clockwise ? -1.f : 1.f;

	Vector2f vector_center_to_vehicle = vehicle_pos - loiter_center;
	const float dist_to_center = vector_center_to_vehicle.norm();

	// find the direction from the circle center to the closest point on its perimeter
	// from the vehicle position
	Vector2f unit_vec_center_to_closest_pt;

	if (dist_to_center < 0.1f) {
		// the logic breaks down at the circle center, employ some mitigation strategies
		// until we exit this region
		if (ground_vel.norm() < 0.1f) {
			// arbitrarily set the point in the northern top of the circle
			unit_vec_center_to_closest_pt = Vector2f{1.0f, 0.0f};

		} else {
			// set the point in the direction we are moving
			unit_vec_center_to_closest_pt = ground_vel.normalized();
		}

	} else {
		// set the point in the direction of the aircraft
		unit_vec_center_to_closest_pt = vector_center_to_vehicle.normalized();
	}

	// 90 deg clockwise rotation * loiter direction
	const Vector2f unit_path_tangent = loiter_direction_multiplier * Vector2f{-unit_vec_center_to_closest_pt(1), unit_vec_center_to_closest_pt(0)};

	const float path_curvature = loiter_direction_multiplier / radius;
	_closest_point_on_path = unit_vec_center_to_closest_pt * radius + loiter_center;
	return _directional_guidance.guideToPath(vehicle_pos, ground_vel, wind_vel, unit_path_tangent,
			loiter_center + unit_vec_center_to_closest_pt * radius, path_curvature);
}

DirectionalGuidanceOutput FixedWingModeManager::navigatePathTangent(const matrix::Vector2f &vehicle_pos,
		const matrix::Vector2f &position_setpoint,
		const matrix::Vector2f &tangent_setpoint,
		const matrix::Vector2f &ground_vel, const matrix::Vector2f &wind_vel, const float &curvature)
{
	if (tangent_setpoint.norm() <= FLT_EPSILON) {
		// degenerate case: no direction. maintain the last npfg command.
		return DirectionalGuidanceOutput{};
	}

	const Vector2f unit_path_tangent{tangent_setpoint.normalized()};
	_closest_point_on_path = position_setpoint;
	return _directional_guidance.guideToPath(vehicle_pos, ground_vel, wind_vel, tangent_setpoint.normalized(),
			position_setpoint,
			curvature);
}

DirectionalGuidanceOutput FixedWingModeManager::navigateBearing(const matrix::Vector2f &vehicle_pos, float bearing,
		const Vector2f &ground_vel, const Vector2f &wind_vel)
{
	const Vector2f unit_path_tangent = Vector2f{cosf(bearing), sinf(bearing)};
	_closest_point_on_path = vehicle_pos;
	return _directional_guidance.guideToPath(vehicle_pos, ground_vel, wind_vel, unit_path_tangent, vehicle_pos, 0.0f);
}

void FixedWingModeManager::publish_lateral_guidance_status(const hrt_abstime now)
{
	fixed_wing_lateral_guidance_status_s fixed_wing_lateral_guidance_status{};

	fixed_wing_lateral_guidance_status.timestamp = now;
	fixed_wing_lateral_guidance_status.course_setpoint = _directional_guidance.getCourseSetpoint();
	fixed_wing_lateral_guidance_status.lateral_acceleration_ff = _directional_guidance.getLateralAccelerationSetpoint();
	fixed_wing_lateral_guidance_status.bearing_feas = _directional_guidance.getBearingFeasibility();
	fixed_wing_lateral_guidance_status.bearing_feas_on_track = _directional_guidance.getBearingFeasibilityOnTrack();
	fixed_wing_lateral_guidance_status.signed_track_error = _directional_guidance.getSignedTrackError();
	fixed_wing_lateral_guidance_status.track_error_bound = _directional_guidance.getTrackErrorBound();
	fixed_wing_lateral_guidance_status.adapted_period = _directional_guidance.getAdaptedPeriod();
	fixed_wing_lateral_guidance_status.wind_est_valid = _wind_valid;

	_fixed_wing_lateral_guidance_status_pub.publish(fixed_wing_lateral_guidance_status);
}

int FixedWingModeManager::task_spawn(int argc, char *argv[])
{
	FixedWingModeManager *instance = new FixedWingModeManager();

	if (instance) {
		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;

	return PX4_ERROR;
}

int FixedWingModeManager::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int FixedWingModeManager::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
This implements the setpoint generation for all PX4-internal fixed-wing modes, height-rate control and higher.
It takes the current mode state of the vehicle as input and outputs setpoints consumed by the fixed-wing
lateral-longitudinal controller and and controllers below that (attitude, rate).

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("fw_mode_manager", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

bool
FixedWingModeManager::phase5_ground_release_blocked(const hrt_abstime now)
{
	using runwaytakeoff::Phase5LandingPlan;

	// The feature is off by default, and off means the uploaded mission is flown exactly as it
	// always was. This is the only way to release without a validated landing geometry, which is why
	// it is a parameter an operator has to set rather than a fallback the geometry may pick.
	if (!_param_p5g_en.get()) {
		_phase5_inhibit_alarm_sent = false;
		return false;
	}

	phase5_landing_target_s target{};

	if (_phase5_landing_target_sub.update(&target)) {
		_phase5_plan_valid = target.valid;
		_phase5_plan_reason = target.reason;
		_phase5_plan_provenance.armed_session_id = target.armed_session_id;
		_phase5_plan_provenance.px4_boot_nonce = target.px4_boot_nonce;
		_phase5_plan_provenance.mission_id = target.mission_id;
		// Receipt time, not `target.timestamp`. Both are `hrt_absolute_time()` on the same clock, so
		// they agree to within a publication, but the age that matters here is the age of *this
		// manager's knowledge*: a verdict whose publisher stopped is exactly the case the bound has to
		// catch, and a publisher-stamped time would keep looking fresh for as long as the publisher
		// chose. The stamp says when it was made; this says when it was still being made.
		_phase5_plan_provenance.timestamp = now;
	}

	// The flight the vehicle is in now, against the flight the cached verdict was derived for. The
	// armed session is read from the record this module publishes itself -- a rearm produces a new
	// one -- and the mission from the uploaded mission topic, which a re-upload in the same armed
	// session replaces.
	Phase5LandingPlan::PlanProvenance current{};
	current.armed_session_id = _landing_session.record().armed_session_id;
	current.px4_boot_nonce = _px4_boot_nonce;
	// `update()` first: `SubscriptionData::get()` hands back the cached sample, and the mission topic
	// is published on change rather than continuously, so a re-upload between two gate evaluations
	// would otherwise be invisible until something else refreshed the subscription.
	_mission_sub.update();
	current.mission_id = _mission_sub.get().mission_id;

	// A verdict that does not describe this flight is not a verdict about it, however recent: a plan
	// is derived from the captures of one armed session and the items of one mission, so carrying one
	// across is asserting an identity that does not hold. Treated as "nothing published for this
	// flight yet", which fails closed below and alarms as pending -- which is the truth, because this
	// flight has no verdict.
	const bool plan_available = Phase5LandingPlan::provenanceMatches(_phase5_plan_provenance, current,
				   now, kPhase5PlanMaxAgeUs);

	// `plan_available` distinguishes "the navigator has published nothing yet for this flight" from
	// "the navigator published a refusal for it". Both hold the release; only the second is a fault
	// the operator has to fix, and the alarm below says which one it is.
	const bool blocked = Phase5LandingPlan::groundReleaseBlocked(true, plan_available,
			      plan_available && _phase5_plan_valid);

	if (blocked) {
		if (!_phase5_inhibit_alarm_sent) {
			_phase5_inhibit_alarm_sent = true;

			if (plan_available) {
				// The reason is hoisted into a named `int32_t` and the argument type is given in
				// the template: the event source parser reads these call sites textually, takes the
				// argument types from the template list, and accepts neither a cast expression nor
				// an untyped format argument.
				const int32_t p5g_reason = static_cast<int32_t>(_phase5_plan_reason);

				events::send<int32_t>(events::ID("fixedwing_position_control_p5g_landing_geometry_refused"),
						      events::Log::Critical,
						      "Phase 5 landing geometry refused (reason {1}), takeoff held at ground release",
						      p5g_reason);
				PX4_ERR("Phase 5 landing geometry refused (%s), takeoff held",
					runwaytakeoff::Phase5LandingPlan::reasonToken(_phase5_plan_reason));

			} else {
				events::send(events::ID("fixedwing_position_control_p5g_landing_geometry_pending"),
					     events::Log::Critical,
					     "Phase 5 landing geometry not established, takeoff held at ground release");
				PX4_ERR("Phase 5 landing geometry not established, takeoff held");
			}
		}

	} else {
		_phase5_inhibit_alarm_sent = false;
	}

	return blocked;
}

bool
FixedWingModeManager::phase5_release_installed(const hrt_abstime now)
{
	using runwaytakeoff::Phase5DisarmHandshake;

	// This flight, in the terms the handshake matches on. The armed session id comes from the record
	// this module publishes itself -- a rearm produces a new one -- and the nonce is the boot
	// identity, which is the only thing that tells two boots' session ids apart.
	const runwaytakeoff::LandingSession::Record &session = _landing_session.record();

	Phase5DisarmHandshake::Identity identity{};
	identity.px4_boot_nonce = _px4_boot_nonce;
	identity.armed_session_id = session.armed_session_id;

	// A flight with no identity has nothing to bind an installation to, and a release taken on one
	// would be a release Commander could not have matched. The geometry gate above already refuses
	// this flight, so reaching here without an identity means the gate's own inputs moved between
	// the two calls; hold rather than ask.
	if (identity.px4_boot_nonce == 0 || identity.armed_session_id == 0) {
		return false;
	}

	if (!_phase5_release_identity.matches(identity)) {
		// A different flight. The attempt counter restarts with it, so the transaction this flight
		// asks under is not a transaction the previous flight's answer can be mistaken for.
		_phase5_release_identity = identity;
		_phase5_release_attempt = 0;
		_phase5_release_transaction = 0;
		_phase5_release_generation = 0;
		_phase5_release_arm_edge = 0;
		_phase5_release_installed_us = 0;
		_phase5_release_alarm_sent = false;
	}

	// This flight, as this side reads it without asking anyone. The armed state and the arm-cycle
	// stamp come from `vehicle_status` -- Commander's own publication -- so they are the one part of
	// this exchange that no message on the handshake topics can assert, and they are what both the
	// install and the hold below are judged against.
	//
	// The generation is deliberately left unstated. The only generation this side ever has is the one
	// the answer echoed back, so filling it in here would compare the answer with itself: it agrees
	// unconditionally, and an installation held on it survives the end of the very arm cycle it was
	// granted in. What replaces it is the cycle itself, which is the same fact in a form this side can
	// read for itself.
	Phase5DisarmHandshake::Flight flight{};
	flight.armed = _vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED;
	flight.identity = identity;
	flight.armed_since_us = _vehicle_status.armed_time;

	// Read the answer before deciding whether to ask again. `update()` rather than `copy()`: the
	// answer is published on request rather than continuously, so a cycle that found nothing must
	// not latch "nothing" -- the newest answer has to come from the topic rather than from whatever
	// the subscription happened to hold at construction.
	phase5_disarm_handshake_ack_s ack{};
	_phase5_disarm_handshake_ack_sub.update(&ack);

	if (_phase5_release_transaction == 0) {
		_phase5_release_transaction = Phase5DisarmHandshake::transactionFor(identity,
					    _phase5_release_attempt);
	}

	// An installation already held for this flight stays held while it remains current and while the
	// arm cycle it was granted in is still the one the vehicle is in. The comparison is against
	// `vehicle_status`, read above, and never against the generation the answer carried: a disarm
	// inside one armed life ends the cycle the acceptance was granted in while leaving every *name*
	// on the topic -- the boot, the session id, the transaction -- exactly as it was, and a rearm
	// between two of this module's cycles moves the cycle without this module ever minting a new
	// session for it. Both are invisible to any check that reads its own cached answer back.
	if (_phase5_release_installed_us != 0) {
		if (Phase5DisarmHandshake::installationHolds(identity, _phase5_release_arm_edge, flight, now,
				_phase5_release_installed_us)) {
			return true;
		}

		// The held installation has lapsed. Ask again under a fresh attempt rather than reusing the
		// transaction, so the answer that lapsed cannot be read as the answer to the new request.
		_phase5_release_installed_us = 0;
		_phase5_release_generation = 0;
		_phase5_release_arm_edge = 0;
		++_phase5_release_attempt;
		_phase5_release_transaction = Phase5DisarmHandshake::transactionFor(identity, _phase5_release_attempt);
	}

	Phase5DisarmHandshake::AckView view{};
	view.received = ack.timestamp != 0;
	view.timestamp = ack.timestamp;
	view.protocol_version = ack.protocol_version;
	view.transaction_id = ack.transaction_id;
	view.identity.px4_boot_nonce = ack.px4_boot_nonce;
	view.identity.armed_session_id = ack.armed_session_id;
	view.armed_generation = ack.armed_generation;
	view.armed_since_us = ack.armed_since_us;
	view.accepted = ack.accepted;
	view.refusal = ack.refusal;

	// Installed only if the answer names the arm cycle this vehicle is in *now*, read above from
	// `vehicle_status`. The arm edge it is recorded under is the answer's, which the predicate has
	// just cross-checked against that independent read -- so from here on the installation stands on a
	// fact this side can re-check every cycle without consulting the answer again.
	if (Phase5DisarmHandshake::releaseInstalled(view, identity, flight, _phase5_release_transaction, now)) {
		_phase5_release_installed_us = now;
		_phase5_release_generation = ack.armed_generation;
		_phase5_release_arm_edge = ack.armed_since_us;
		_phase5_release_refusal = Phase5DisarmHandshake::REFUSAL_NONE;
		_phase5_release_alarm_sent = false;

		const int32_t generation = static_cast<int32_t>(_phase5_release_generation);

		events::send<int32_t>(events::ID("fixedwing_position_control_p5g_release_installed"),
				      events::Log::Info,
				      "Phase 5 ground release installed by Commander (armed generation {1})", generation);
		return true;
	}

	// Not installed. Publish the request -- the same transaction for as long as the flight has not
	// changed, which is what makes a repeat an affirmation rather than a new installation.
	phase5_disarm_handshake_request_s request{};
	request.timestamp = now;
	request.protocol_version = Phase5DisarmHandshake::kProtocolVersion;
	request.transaction_id = _phase5_release_transaction;
	// The attempt the transaction above was derived from, published beside it because the id alone
	// carries no order. Commander holds an installation across the whole waiting period, so a request
	// from an earlier attempt and this one are the same message to it unless the order travels; it
	// re-derives nothing, and it must not have to.
	request.attempt = _phase5_release_attempt;
	request.px4_boot_nonce = identity.px4_boot_nonce;
	request.armed_session_id = identity.armed_session_id;
	_phase5_disarm_handshake_request_pub.publish(request);

	// An answer that is *for* this transaction and says no is a refusal the operator has to act on;
	// silence is only absence. Recording which one it is is what makes the alarm below say the right
	// thing, and the alarm fires on the edge so a held takeoff is reported once rather than every
	// cycle.
	const bool answered = view.received && view.protocol_version == Phase5DisarmHandshake::kProtocolVersion
			      && view.transaction_id == _phase5_release_transaction
			      && identity.matches(view.identity);
	_phase5_release_refusal = static_cast<uint8_t>(answered ? ack.refusal
				 : static_cast<uint8_t>(Phase5DisarmHandshake::REFUSAL_NOT_RECEIVED));

	if (!_phase5_release_alarm_sent) {
		_phase5_release_alarm_sent = true;

		const int32_t refusal = static_cast<int32_t>(_phase5_release_refusal);

		events::send<int32_t>(events::ID("fixedwing_position_control_p5g_release_refused"),
				      events::Log::Critical,
				      "Phase 5 ground release not installed ({1}), takeoff held", refusal);
		PX4_ERR("Phase 5 ground release not installed (%s), takeoff held",
			Phase5DisarmHandshake::refusalToken(_phase5_release_refusal));
	}

	return false;
}

bool
FixedWingModeManager::phase5_rollout_manual_override() const
{
	// The yaw axis, which is the same operator input the native landing path hands to the wheel as a
	// nudge rate. The threshold is deliberately a deliberate-input threshold rather than a noise
	// floor: releasing visual authority costs a reset cycle, and a stick that is merely resting off
	// centre should not spend one. It is deliberately not gated on `FW_LND_NUDGE`: whether the native
	// path would act on the input is a different question from whether the operator is asking.
	return fabsf(_sticks.getYaw()) > 0.1f;
}

void
FixedWingModeManager::update_phase5_rollout(const hrt_abstime now)
{
	const runwaytakeoff::LandingSession::Record &session = _landing_session.record();

	Phase5Rollout::Inputs inputs{};
	inputs.enabled = _param_p5r_en.get() != 0;

	// The wheel-consumer registration facility, attached only while Phase 5 is enabled. The facility is
	// a process-global that outlives any one mode manager, so a build with the feature switched off must
	// not touch it at all: with the pointer left null the arbiter takes the Phase 3 baseline path
	// byte-for-byte, and no instance, obligation or token is ever created -- a disabled feature cannot
	// leave a durable record behind for a later session to find.
	if (inputs.enabled) {
		// The process identity, settled from the boot nonce the flight session already carries. This is
		// what separates "a new PX4 process" from "a new object inside the same process": the former
		// changes the identity, the latter only moves the instance sequence, and a rebuild that claimed
		// to be a restart would be granted the previous process's ownership.
		runwaytakeoff::phase5WheelConsumerRegistry().settleProcessIdentity(_px4_boot_nonce);
		inputs.phase5_registry = &runwaytakeoff::phase5WheelConsumerRegistry();
	}

	inputs.armed = _control_mode.flag_armed;
	inputs.auto_enabled = _control_mode.flag_control_auto_enabled;

	// Keep the actual PX4 landed estimate for visual admission and stop/disarm. PX4-only
	// wheel-heading preparation has a separate final LAND window below, not a fake landed flag.
	inputs.landed = _landed;

	// The session record is the flight identity: it is invalidated by rearm, reboot, manual abort,
	// disarm and any exit from the approved Phase 3-to-mission chain, so `valid` alone already
	// answers "does this flight have a session at all". `session_matches` adds the boot identity, so
	// a record left over from a previous boot cannot be read as this one's.
	inputs.session_valid = session.valid;
	inputs.session_matches = session.valid && session.px4_boot_nonce != 0
				 && session.px4_boot_nonce == _px4_boot_nonce;
	inputs.session_key = session.armed_session_id;

	inputs.manual_override = phase5_rollout_manual_override();

	const bool speed_valid = _local_pos.v_xy_valid && PX4_ISFINITE(_local_pos.vx) && PX4_ISFINITE(_local_pos.vy);
	inputs.speed_valid = speed_valid;
	inputs.ground_speed_m_s = speed_valid ? sqrtf(_local_pos.vx * _local_pos.vx + _local_pos.vy * _local_pos.vy) : NAN;
	// The estimator's own stamp for the sample, not this cycle's clock. `_local_pos` is a latest-value
	// topic, so re-reading the cached sample has to make it *older*, not fresh again -- passing
	// `now` here would let a stopped estimator keep supplying a settled sample for as long as the
	// mode manager kept running, and the dwell would approve a disarm on it. The arbiter owns the
	// freshness rule; this side only supplies the fact it is judged on.
	inputs.speed_sample_us = speed_valid ? _local_pos.timestamp_sample : 0;

	// Both stop-criterion parameters are passed through as they are: the arbiter clamps them to the
	// plan's own values, and it is the arbiter that owns that rule. Converting units here and
	// clamping there keeps the policy in one place, which is the only way the host suite can execute
	// it. An unset value reads as 0 and is clamped rather than special-cased.
	const float stop_dwell_s = _param_p5r_stop_dwell.get();
	inputs.stop_dwell_us = PX4_ISFINITE(stop_dwell_s)
			       ? static_cast<uint64_t>(static_cast<double>(stop_dwell_s) * 1e6) : 0;
	inputs.stop_speed_m_s = _param_p5r_stop_spd.get();

	// Evidence. Read from the Phase 5 topic through its own subscription cursor -- a topic the Phase 3
	// takeoff path neither publishes to nor reads, so no request on either side can be drained by the
	// other's consumer.
	//
	// The admissibility rules are `Phase5Evidence`'s and nowhere else: protocol version, PX4 boot
	// identity, armed flight session, sender session, sequence, the heading sample's own timestamp,
	// the heading interval, and the declared TTL. They are executed on the host by
	// `test/phase5_evidence_admission_test.py`, which is why they live in that type rather than
	// inline here -- an inline predicate of this size is one no suite can run and no single reviewer
	// can hold. What this function owns is the translation from the topic into that type's `Inputs`
	// and from its `Verdict` into the arbiter's.
	//
	// What the message buys is a lease, not a permanent grant: a heading does not become usable once
	// and stay usable, and a message whose TTL has run out is not evidence PX4 may still steer on.
	phase5_landing_evidence_s evidence{};
	const bool evidence_arrived = _phase5_evidence_sub.update(&evidence);

	Phase5Evidence::Inputs admission{};
	admission.enabled = inputs.enabled;
	admission.armed = inputs.armed;
	admission.landed = inputs.landed;
	// The stamp the land detector published alongside that flag, never a local stamp: the question the
	// gate asks is whether the estimate is still being produced, and a clock read here would answer
	// "yes" for a detector that had stopped.
	admission.landed_timestamp = _landed_timestamp;
	admission.session_valid = inputs.session_valid;
	admission.session_key = inputs.session_key;
	admission.px4_boot_nonce = _px4_boot_nonce;
	admission.evidence_received = evidence_arrived;
	// The receiver's own hrt stamp, which is the only clock any of this is measured against. A
	// sender-supplied instant would let a bridge with a wrong clock hold a heading indefinitely.
	admission.receive_time_us = evidence.timestamp;
	admission.protocol_version = evidence.protocol_version;
	admission.message_boot_nonce = evidence.px4_boot_nonce;
	admission.flight_session_id = evidence.flight_session_id;
	admission.sender_session_id = evidence.sender_session_id;
	admission.sequence = evidence.sequence;
	admission.vehicle_heading_timestamp = evidence.vehicle_heading_timestamp;
	admission.target_heading_rad_ned = evidence.target_ground_heading_rad_ned;
	admission.relative_ttl_us = evidence.relative_ttl_us;

	_phase5_evidence_verdict = Phase5Evidence::evaluate(admission, now, _phase5_evidence_state);

	inputs.evidence_received = evidence_arrived;
	inputs.evidence_fresh = _phase5_evidence_verdict.evidence_fresh;
	inputs.evidence_valid = _phase5_evidence_verdict.evidence_valid;
	inputs.evidence_session_matches = _phase5_evidence_verdict.evidence_session_matches;
	inputs.evidence_heading_rad_ned = _phase5_evidence_verdict.evidence_heading_rad_ned;

	// The wheel controller's heartbeat. `update()` refreshes it when the controller has published and
	// leaves the last sample in place when it has not, which is the question the arbiter is asking --
	// how recent the controller's last run was, not whether it ran this cycle. A topic nobody has
	// published yet leaves the stamp at zero, and zero holds the reset rather than ending it.
	//
	// The stamp is the controller's own `hrt_absolute_time()`, the same clock as `now`, so the
	// comparison the arbiter makes is between two readings of one clock and not between two epochs.
	_landing_gear_wheel_sub.update();
	inputs.wheel_consumer_heartbeat_us = _landing_gear_wheel_sub.get().timestamp;

	// What the consumer reported on that frame, read before the arbiter runs so that a cleanup which
	// closed an obligation last cycle is already in the ledger when this cycle decides whether to
	// reserve a new one. Latest-value topic, so this is the newest report and never an old one replayed:
	// a receipt is acted on in the cycle after it was published and in no later cycle.
	if (inputs.phase5_registry != nullptr) {
		settle_phase5_wheel_ledger(now);
	}

	// Whether a neutral issued this cycle would actually become the topic's content, and how old the
	// topic's newest frame is. Both are needed to say what the wheel controller was handed rather than
	// what the arbiter decided.
	//
	// `_control_mode_current` is still last cycle's here -- `set_control_mode_current` runs after this
	// evaluation, because the landing controllers have to apply the verdict inside their own frame
	// during the dispatch. So the publisher named here is the one that published the *previous* cycle.
	// That is sound rather than approximate: a mode change is itself one of the things that ends the
	// consumption epoch, so inside any epoch the mode is stable and last cycle's publisher is this
	// cycle's. A caller reading the two together gets the previous cycle's publisher and the previous
	// cycle's frame, which is the pair the arbiter's accounting is defined over.
	inputs.publisher = phase5_rollout_wheel_publisher();
	inputs.prelanding_neutral = _phase5_evidence_state.airborne_seen
		&& _phase5_evidence_state.session_key == session.armed_session_id
		&& _pos_sp_triplet.current.valid
		&& _pos_sp_triplet.current.type == position_setpoint_s::SETPOINT_TYPE_LAND;
	inputs.last_wheel_publish_us = _last_runway_control_publish_us;

	// Vision remains inspectable but cannot own the wheel in PX4 line mode.
	inputs.line_tracking_enabled = _param_p5r_line_en.get() != 0;
	inputs.line_prelanding_window = inputs.prelanding_neutral && !inputs.landed
		&& inputs.publisher == Phase5Rollout::PUBLISHER_LANDING;
	const bool landed_sample_fresh = _landed_timestamp != 0 && _landed_timestamp <= now
		&& now - _landed_timestamp <= Phase5Evidence::kMaxLandedSampleAgeUs;
	_phase5_line_target_sub.update();
	_phase5_line_mission_sub.update();
	const auto &line_target = _phase5_line_target_sub.get();
	const bool target_bound = line_target.enabled && line_target.valid && line_target.locked
		&& line_target.pattern_present
		&& line_target.protocol_version == phase5_landing_target_s::PROTOCOL_VERSION
		&& line_target.px4_boot_nonce == _px4_boot_nonce && _px4_boot_nonce != 0
		&& line_target.armed_session_id == session.armed_session_id
		&& line_target.handoff_timestamp == session.handoff_timestamp && session.handoff_valid
		&& line_target.mission_id == _phase5_line_mission_sub.get().mission_id
		&& line_target.timestamp != 0 && line_target.timestamp <= now
		&& now - line_target.timestamp <= LandingSession::kSampleTtlUs;

	// Refuse an estimator heading reset rather than reinterpret a frozen bearing.
	if (session.valid && session.handoff_valid) {
		if (_phase5_line_session_key != session.armed_session_id || _phase5_line_boot_key != _px4_boot_nonce) {
			_phase5_line_session_key = session.armed_session_id;
			_phase5_line_boot_key = _px4_boot_nonce;
			_phase5_line_heading_reset_counter = _local_pos.heading_reset_counter;
			_phase5_line_heading_reset_refused = false;
		} else if (_local_pos.heading_reset_counter != _phase5_line_heading_reset_counter) {
			_phase5_line_heading_reset_refused = true;
		}
	}

	LandingSession::Origin line_origin{};
	line_origin.valid = _local_pos.xy_global && _local_pos.ref_timestamp != 0
		&& PX4_ISFINITE(_local_pos.ref_lat) && PX4_ISFINITE(_local_pos.ref_lon);
	line_origin.latitude_deg = _local_pos.ref_lat;
	line_origin.longitude_deg = _local_pos.ref_lon;
	line_origin.timestamp = _local_pos.ref_timestamp;
	line_origin.xy_reset_counter = _local_pos.xy_reset_counter;
	Phase5RolloutLine::Inputs line{};
	line.eligible = inputs.line_tracking_enabled && inputs.enabled && inputs.armed && inputs.auto_enabled
		&& inputs.session_valid && inputs.session_matches
		&& (_phase5_evidence_verdict.landing_eligible
		    || (inputs.line_prelanding_window && landed_sample_fresh))
		&& !inputs.manual_override && target_bound && line_origin.valid
		&& !_phase5_line_heading_reset_refused
		&& (inputs.publisher == Phase5Rollout::PUBLISHER_LANDING || inputs.publisher == Phase5Rollout::PUBLISHER_NONE);
	// Before the real landed report only the frozen heading is prepared. Position correction
	// starts on the existing post-takeoff landed gate; the approach flight path is unchanged.
	line.heading_only = !inputs.landed;
	line.position_valid = _local_pos.xy_valid;
	line.velocity_valid = speed_valid;
	line.heading_valid = PX4_ISFINITE(_yaw) && _local_pos.heading_good_for_control;
	line.position_timestamp = _local_pos.timestamp_sample;
	line.heading_timestamp = _attitude_timestamp;
	line.x = _local_pos.x;
	line.y = _local_pos.y;
	line.vx = _local_pos.vx;
	line.vy = _local_pos.vy;
	line.locked_heading = session.handoff_heading_rad_ned;
	line.lookahead_time = _param_p5r_line_t.get();
	line.max_correction_rad = math::radians(_param_p5r_line_ang.get());
	if (target_bound && line_origin.valid) {
		LandingSession::projectToLocal(line_origin, line_target.effective_land_latitude_deg,
					     line_target.effective_land_longitude_deg, line.origin_x, line.origin_y);
	}
	_phase5_line_verdict = Phase5RolloutLine::evaluate(line, now);
	inputs.line_guidance_valid = _phase5_line_verdict.valid;
	inputs.line_stopped = _phase5_line_verdict.stopped;
	inputs.line_heading_rad_ned = _phase5_line_verdict.heading;


	_phase5_rollout_verdict = Phase5Rollout::evaluate(inputs, now, _phase5_rollout_state);
	raise_phase5_rollout_alarms();
}

void
FixedWingModeManager::raise_phase5_rollout_alarms()
{
	// Visual authority was lost after having been usable. The condition already existed on the
	// verdict; what did not exist was a carrier for it that reaches an operator. See the header.
	if (!_phase5_rollout_verdict.alarm) {
		_phase5_rollout_evidence_alarm_sent = false;

	} else if (!_phase5_rollout_evidence_alarm_sent) {
		_phase5_rollout_evidence_alarm_sent = true;

		if (_param_p5r_line_en.get()) {
			events::send(events::ID("fixedwing_position_control_p5r_line_released"), events::Log::Critical,
				     "Phase 5 rollout: locked-line guidance unavailable, wheel released");
			PX4_ERR("Phase 5 rollout: locked-line guidance unavailable, wheel released");
		} else {
		events::send(events::ID("fixedwing_position_control_p5r_visual_heading_released"),
			     events::Log::Critical,
			     "Phase 5 rollout: visual heading evidence lost, native steering resumed");
		PX4_ERR("Phase 5 rollout: visual heading evidence lost, native steering resumed");
		}
	}

	// The stop criterion cannot be measured while the disarm deferral is being asked for. This is the
	// state spec criterion 6 requires to reach the operator, and without this event it reaches no one:
	// Commander reads the deferral and discards it, and nothing streams the status topic.
	//
	// Alarm only. Releasing the deferral here would hand the decision to Commander's landed-only
	// timer, which disarms without ever measuring a stop.
	if (!_phase5_rollout_verdict.stop_evidence_alarm) {
		_phase5_rollout_stop_alarm_sent = false;

	} else if (!_phase5_rollout_stop_alarm_sent) {
		_phase5_rollout_stop_alarm_sent = true;

		events::send(events::ID("fixedwing_position_control_p5r_stop_evidence_invalid"),
			     events::Log::Critical,
			     "Phase 5 rollout: no valid ground speed, landing auto-disarm is being held");
		PX4_ERR("Phase 5 rollout: no valid ground speed, landing auto-disarm held");
	}

	// The arbiter spent its whole budget trying to establish that a cached visual heading is gone and
	// never could. This is the one Phase 5 state that does not clear itself: the arbiter stops sending
	// the neutral, refuses new visual heading evidence, and leaves the wheel to native. Nothing in the
	// flight stack can resolve it, so it has to reach the operator -- and it is reported separately
	// from the two alarms above because its remedy is neither "restore the bridge" nor "fix the speed
	// estimate" but "stop trusting this wheel controller and land under native control".
	//
	// The alarm is deliberately not a release: releasing anything here would put a heading back on a
	// controller the arbiter has just admitted it cannot talk to.
	if (!_phase5_rollout_verdict.cleanup_fault) {
		_phase5_rollout_cleanup_fault_sent = false;

	} else if (!_phase5_rollout_cleanup_fault_sent) {
		_phase5_rollout_cleanup_fault_sent = true;

		events::send(events::ID("fixedwing_position_control_p5r_cache_unconfirmed"),
			     events::Log::Emergency,
			     "Phase 5 rollout: cached visual heading could not be cleared, visual steering refused");
		PX4_ERR("Phase 5 rollout: cached visual heading unconfirmed (%u neutral frames sent), visual steering refused",
			(unsigned)_phase5_rollout_verdict.neutral_frames_sent);
	}

	// A cleanup that is owed and has nowhere to be published. Not a fault -- the obligation is intact
	// and will be spent on the first cycle that can carry it -- but the window the clear would have
	// used is gone, and an operator watching the wheel has to know the difference between a rollout
	// whose wheel was released and one whose release is still owed.
	if (!_phase5_rollout_verdict.cleanup_suspended || _phase5_rollout_verdict.cleanup_fault) {
		_phase5_rollout_cleanup_suspended_sent = false;

	} else if (!_phase5_rollout_cleanup_suspended_sent) {
		_phase5_rollout_cleanup_suspended_sent = true;

		events::send(events::ID("fixedwing_position_control_p5r_cleanup_suspended"),
			     events::Log::Warning,
			     "Phase 5 rollout: wheel cleanup owed but no window to publish it on");
		PX4_ERR("Phase 5 rollout: wheel cleanup owed, no safe publish window");
	}

	// The ownership ledger's own fault, which is not the same failure as the arbiter's cleanup fault
	// above: the arbiter could not clear a cached heading, while here the facility could not establish
	// who owns the wheel at all -- or could not record what it was asked to record about one. It forbids
	// every later Phase 5 ownership, so the only remedy is an operator deciding the wheel is finished
	// with.
	//
	// Raised here rather than left on the status topic because that topic is ULog-only: a fault that
	// forbids all further Phase 5 steering and reaches no one is exactly the silent degradation this
	// goal exists to remove. Reported at Emergency and with the refusal that caused it, so the log names
	// which check failed rather than only that one did.
	//
	// The edge re-arms when the verdict stops carrying the fault, which in a latched facility means the
	// feature was switched off: the flag is cleared so that switching it back on reports the same
	// unremedied fault again rather than leaving the operator with one warning from an earlier episode.
	if (!_phase5_rollout_verdict.registry_fault) {
		_phase5_registry_fault_sent = false;

	} else if (!_phase5_registry_fault_sent) {
		_phase5_registry_fault_sent = true;

		events::send(events::ID("fixedwing_position_control_p5r_wheel_ownership_fault"),
			     events::Log::Emergency,
			     "Phase 5 rollout: wheel ownership ledger faulted, visual steering refused");
		PX4_ERR("Phase 5 rollout: wheel ownership ledger faulted (%s), visual steering refused",
			runwaytakeoff::Phase5WheelConsumerRegistry::refusalToken(
				runwaytakeoff::phase5WheelConsumerRegistry().faultReason()));
	}
}

void
FixedWingModeManager::settle_phase5_wheel_ledger(const hrt_abstime now)
{
	runwaytakeoff::Phase5WheelConsumerRegistry &registry = runwaytakeoff::phase5WheelConsumerRegistry();
	const landing_gear_wheel_s &frame = _landing_gear_wheel_sub.get();

	// --- the ordinary route: a receipt the consumer published -------------------------------------
	//
	// A frame that names no purpose, carries no result or names no token is not a receipt. That covers
	// the Phase 3 baseline, the disabled build and every cycle the consumer did nothing, and it is
	// checked here rather than at the point of use because "no receipt" is the common case and must
	// cost nothing.
	if (frame.wheel_consumer_purpose == landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_PHASE5_CLEANUP
	    && frame.wheel_consumer_result != landing_gear_wheel_s::WHEEL_CONSUMER_RESULT_NONE
	    && frame.wheel_consumer_owner_token != 0) {

		// The double snapshot, with the frame's content read between the two halves. A registration
		// that moved while the receipt was being read is one this receipt cannot be attributed to: the
		// instance that produced it may be gone, and the one that replaced it may never have owned
		// anything. The instance in the receipt is checked against the ledger by `recordReceipt` as
		// well; what the pair adds is that the two reads describe one state, so a receipt cannot be
		// matched against a registration that changed underneath the match.
		const RegistrationSnapshot before = registry.snapshot();

		CleanupReceipt receipt{};
		receipt.owner_token = frame.wheel_consumer_owner_token;
		receipt.process_id = frame.wheel_consumer_process_id;
		receipt.consumer_instance = frame.wheel_consumer_instance;
		receipt.owner = frame.wheel_consumer_owner;
		receipt.result = frame.wheel_consumer_result;

		const RegistrationSnapshot after = registry.snapshot();

		if (registrationUnchanged(before, after)) {
			uint8_t refusal = REGISTRY_OK;
			registry.recordReceipt(receipt, now, refusal);
			// A refusal is not an error here and is not raised: the cleanup frames are held and
			// re-sent for as long as the obligation is open, so a receipt that could not be
			// attributed this cycle is replaced by one that can be. The refusal is left on the
			// ledger's own diagnostics for the status topic and the tests.
		}
	}

	// --- the recovery route: a rebuild proof ------------------------------------------------------
	//
	// A consumer that was destroyed and replaced while an obligation was open cannot close it with a
	// receipt: the receipt would have to come from an instance that no longer exists, and a receipt
	// from the new one would be a different object answering for a wheel it never held. The only
	// closure that is true in that case is a proof that the old instance stopped and the new one
	// cleared the residue -- and the closure is recorded as such rather than as an acknowledgement.
	//
	// Closed only from a stable registration. The proof itself lives inside the facility, so there is no
	// second source to read between the two snapshots -- what the pair establishes here is that the
	// ledger was not mid-change when the proof was offered, which the sequence being odd on either side
	// makes visible. Everything the proof has to agree with -- the process, the old and new instances,
	// the token, the monotonic rebuild sequence -- is checked by the facility against its own records,
	// not against anything this side believes.
	if (registry.rebuildProofHeld()) {
		const RegistrationSnapshot before = registry.snapshot();
		const RegistrationSnapshot after = registry.snapshot();

		if (registrationUnchanged(before, after)) {
			uint8_t refusal = REGISTRY_OK;
			registry.offerRebuildProof(now, refusal);
		}
	}
}

Phase5Rollout::WheelPublisher
FixedWingModeManager::phase5_rollout_wheel_publisher() const
{
	// The mapping from the dispatched mode to "which controller is about to publish this topic",
	// which is the fact the gate is written against. It is exhaustive over the four publishing modes
	// and refuses everything else.
	//
	// The default is deliberately `PUBLISHER_ELSEWHERE` rather than `PUBLISHER_NONE`, so that the
	// gate fails closed. Only one mode is the rollout window -- `FW_POSCTRL_MODE_AUTO`, which is
	// where Navigator's post-LAND IDLE setpoint lands (`control_auto()` publishes nothing) -- and
	// naming it explicitly means a mode nobody enumerated, including one added later, is refused
	// rather than silently becoming a publisher. `FW_POSCTRL_MODE_OTHER` is the case that makes this
	// concrete: it has no publisher either, so a `default: PUBLISHER_NONE` would hand the arbiter
	// the wheel in a fallback mode that is not its window.
	switch (_control_mode_current) {
	case FW_POSCTRL_MODE_AUTO:
		return Phase5Rollout::PUBLISHER_NONE;

	case FW_POSCTRL_MODE_AUTO_TAKEOFF:
	case FW_POSCTRL_MODE_AUTO_TAKEOFF_NO_NAV:
		return Phase5Rollout::PUBLISHER_TAKEOFF;

	case FW_POSCTRL_MODE_AUTO_LANDING_STRAIGHT:
	case FW_POSCTRL_MODE_AUTO_LANDING_CIRCULAR:
		return Phase5Rollout::PUBLISHER_LANDING;

	default:
		return Phase5Rollout::PUBLISHER_ELSEWHERE;
	}
}

void
FixedWingModeManager::publish_runway_control(const fixed_wing_runway_control_s &control)
{
	// One place that knows every frame this module puts on the topic, and therefore the one place the
	// arbiter's staleness question can be answered from. The consumer's own freshness bound is applied
	// to the stamp it finds on the topic, so the arbiter has to know when the newest frame was
	// written -- not when this cycle is, which keeps advancing whether or not anything was published.
	// A cycle that publishes nothing leaves the record where it was and lets the topic age, which is
	// exactly the condition that forces the consumer down its disabled branch.
	//
	// Written through a helper rather than repeated at the eight publish sites because the eight
	// would drift: a site added later that forgot to record its stamp would make the topic look older
	// than it is, and the arbiter would read a proof of clearance the consumer never gave.
	_last_runway_control_publish_us = control.timestamp;
	_fixed_wing_runway_control_pub.publish(control);
}

void
FixedWingModeManager::publish_phase5_rollout_wheel_control(const hrt_abstime now)
{
	if (!Phase5Rollout::wheelPublishAllowed(_phase5_rollout_verdict, phase5_rollout_wheel_publisher())) {
		return;
	}

	// Only the wheel fields differ from a stock landing publish. `runway_takeoff_state` is the value
	// the landing controllers publish for the same reason they publish it -- the vehicle is not in a
	// takeoff -- so the land detector's early-takeoff latch and every other reader of this topic see
	// what they would have seen had a landing controller still been running. The nudge rate carries
	// the operator's yaw stick exactly as the landing path carries it, so a manual input keeps
	// reaching the wheel after the LAND item completes instead of being silently dropped.
	fixed_wing_runway_control_s fw_runway_control{};
	fw_runway_control.timestamp = now;
	fw_runway_control.runway_takeoff_state = fixed_wing_runway_control_s::STATE_FLYING;
	fw_runway_control.wheel_steering_nudging_rate = _param_fw_lnd_nudge.get() > LandingNudgingOption::kNudgingDisabled ?
			_sticks.getYaw() : 0.f;

	// Sets `wheel_steering_enabled`, `wheel_steering_neutral` and `wheel_steering_heading_rad` from
	// the verdict; the initialisers above are the values it overwrites.
	apply_phase5_rollout_wheel_control(fw_runway_control);

	publish_runway_control(fw_runway_control);
}

void
FixedWingModeManager::apply_phase5_rollout_wheel_control(fixed_wing_runway_control_s &control) const
{
	if (!_phase5_rollout_verdict.authoritative) {
		return;
	}

	control.wheel_steering_enabled = _phase5_rollout_verdict.wheel_enabled;
	control.wheel_steering_neutral = _phase5_rollout_verdict.wheel_neutral;
	control.wheel_steering_heading_rad = _phase5_rollout_verdict.wheel_heading_rad;
}

void
FixedWingModeManager::publish_phase5_rollout_status(const hrt_abstime now, const Phase5Rollout::WheelPublisher publisher)
{
	// The ownership is the one the topic carries, not the one the arbiter believes it has. The
	// publisher is what separates them: `landed` is *forced* true through the early takeoff phase by
	// `FixedwingLandDetector`, so the verdict is authoritative through a takeoff ground roll while
	// the takeoff controller -- which publishes wheel fields of its own and never applies the
	// verdict -- is the one that ran. Reported straight from the verdict, the topic would
	// claim ownership of another controller's frame, with a heading that is not the one in force.
	const bool arbiter_owns_wheel = Phase5Rollout::arbiterOwnsWheelContent(_phase5_rollout_verdict, publisher);

	phase5_rollout_status_s status{};
	status.timestamp = now;
	status.protocol_version = phase5_rollout_status_s::PROTOCOL_VERSION;
	phase5_rollout_line_status_s line_status{};
	line_status.timestamp = now;
	line_status.protocol_version = phase5_rollout_line_status_s::PROTOCOL_VERSION;
	line_status.armed_session_id = _landing_session.record().armed_session_id;
	line_status.px4_boot_nonce = _px4_boot_nonce;
	line_status.enabled = _param_p5r_line_en.get() != 0;
	line_status.valid = _phase5_line_verdict.valid;
	line_status.stopped = _phase5_line_verdict.stopped;
	line_status.reason = _phase5_line_verdict.reason;
	line_status.cross_track_m = _phase5_line_verdict.cross_track;
	line_status.cross_speed_m_s = _phase5_line_verdict.cross_speed;
	line_status.heading_rad_ned = _phase5_line_verdict.heading;
	line_status.lookahead_m = _phase5_line_verdict.lookahead;
	_phase5_rollout_line_status_pub.publish(line_status);

	status.enabled = _param_p5r_en.get() != 0;
	status.session_active = _phase5_rollout_verdict.session_active;
	status.authoritative = arbiter_owns_wheel;

	status.owner = _phase5_rollout_verdict.owner;
	status.reason = _phase5_rollout_verdict.reason;
	snprintf(status.owner_token, sizeof(status.owner_token), "%s", Phase5Rollout::ownerToken(_phase5_rollout_verdict.owner));
	snprintf(status.reason_token, sizeof(status.reason_token), "%s", Phase5Rollout::reasonToken(_phase5_rollout_verdict.reason));

	status.wheel_enabled = _phase5_rollout_verdict.wheel_enabled;
	status.wheel_neutral = _phase5_rollout_verdict.wheel_neutral;
	status.wheel_heading_rad_ned = _phase5_rollout_verdict.wheel_heading_rad;

	if (!arbiter_owns_wheel) {
		// These three are documented as "the fields the arbiter published into
		// `fixed_wing_runway_control` this cycle". On a cycle it did not publish there are none, so
		// they are reported as absent rather than as the decision that never reached the controller.
		status.wheel_enabled = false;
		status.wheel_neutral = false;
		status.wheel_heading_rad_ned = NAN;
	}

	status.vision_authority = _phase5_rollout_verdict.vision_authority;
	status.neutral_reset_issued = _phase5_rollout_verdict.neutral_reset_issued;
	// Reported outside the clearing block above, together with the three cleanup fields below it, for
	// the same reason `reset_pending` is: the obligation is a property of the session rather than of
	// the cycle. A cycle the arbiter did not publish on still has a wheel controller holding a heading
	// it was never told to drop, and that is precisely the cycle an operator most needs told.
	status.reset_pending = _phase5_rollout_verdict.reset_pending;
	status.cleanup_suspended = _phase5_rollout_verdict.cleanup_suspended;
	status.cleanup_fault = _phase5_rollout_verdict.cleanup_fault;
	status.neutral_frames_sent = _phase5_rollout_verdict.neutral_frames_sent;
	status.alarm = _phase5_rollout_verdict.alarm;
	status.stop_evidence_alarm = _phase5_rollout_verdict.stop_evidence_alarm;

	status.defer_disarm = _phase5_rollout_verdict.defer_disarm;
	status.disarm_ready = _phase5_rollout_verdict.disarm_ready;
	status.stop_dwell_elapsed_us = _phase5_rollout_verdict.stop_dwell_elapsed_us;
	status.stop_dwell_bound_us = Phase5Rollout::stopDwellBound(
					     PX4_ISFINITE(_param_p5r_stop_dwell.get()) && _param_p5r_stop_dwell.get() > 0.f
					     ? static_cast<uint64_t>(static_cast<double>(_param_p5r_stop_dwell.get()) * 1e6) : 0);

	status.landed = _landed;
	status.speed_valid = _local_pos.v_xy_valid && PX4_ISFINITE(_local_pos.vx) && PX4_ISFINITE(_local_pos.vy);
	status.ground_speed_m_s = status.speed_valid ? sqrtf(_local_pos.vx * _local_pos.vx + _local_pos.vy * _local_pos.vy) : NAN;
	// The sample's own stamp and the age the stop criterion is actually judged on, reported beside
	// the value so the disarm approval can be audited rather than trusted. `speed_valid` alone does
	// not say whether the dwell is running on a measurement of *now*; an operator looking at a
	// rollout whose estimator had stopped would otherwise see a valid zero speed and a dwell that
	// never approving, with nothing to say why.
	status.speed_sample_us = status.speed_valid ? _local_pos.timestamp_sample : 0;
	status.speed_age_us = (status.speed_sample_us != 0 && now >= status.speed_sample_us)
			      ? static_cast<uint64_t>(now - status.speed_sample_us) : 0;

	// The release `disarm_ready` above is an approval of, so that Commander can match it against the
	// one it installed instead of acting on a bool. Both values are the ones the boundary's own
	// installation holds: the transaction is the one it asked under and Commander accepted, and the
	// generation is the one Commander's answer carried back. Neither is recomputed here, because a
	// value this side derived from its own state would be this side agreeing with itself -- the
	// whole point is that they are the *other* module's numbers, carried back unchanged. They are
	// zero whenever no release is installed, which Commander reads as an approval of nothing.
	status.disarm_transaction_id = _phase5_release_transaction;
	status.disarm_armed_generation = _phase5_release_generation;

	status.reset_cycles = _phase5_rollout_state.reset_cycles;
	status.evidence_received = _phase5_evidence_verdict.evidence_received;
	status.evidence_fresh = _phase5_evidence_verdict.evidence_fresh;
	status.evidence_valid = _phase5_evidence_verdict.evidence_valid;
	status.evidence_session_matches = _phase5_evidence_verdict.evidence_session_matches;

	status.armed_session_id = _landing_session.record().armed_session_id;
	status.px4_boot_nonce = _px4_boot_nonce;

	// The visual sample this cycle is judging, taken from the evidence latch rather than from the
	// four booleans above. The age is a subtraction of two readings of the mode manager's own clock
	// -- the sample's receive stamp and this cycle's `now` -- and it keeps running after the lease
	// expires, because "the evidence has gone stale" is the condition the release that follows is a
	// response to. It is zero only when there is no sample to age.
	status.vision_quality = _phase5_evidence_verdict.vision_quality;
	status.vision_sample_us = _phase5_evidence_verdict.vision_sample_us;
	status.vision_sample_age_us = (status.vision_sample_us != 0 && now >= status.vision_sample_us)
				      ? static_cast<uint64_t>(now - status.vision_sample_us) : 0;

	// This topic's own identity, and the landed edge counted against this flight rather than against
	// the boot. The count is of the publications that saw the level rise, so a bounce shorter than a
	// cycle is not observable here and is not claimed; the level itself is still reported every
	// cycle above, so nothing is lost but the count.
	if (status.armed_session_id != _phase5_rollout_session_key) {
		_phase5_rollout_session_key = status.armed_session_id;
		_phase5_landed_transitions = 0;
		_phase5_landed_transition_us = 0;
		_phase5_landed_previous = status.landed;
	}

	if (status.landed && !_phase5_landed_previous) {
		_phase5_landed_transitions++;
		_phase5_landed_transition_us = now;
	}

	_phase5_landed_previous = status.landed;

	status.cycle_sequence = ++_phase5_rollout_cycle_sequence;
	status.landed_transitions = _phase5_landed_transitions;
	status.landed_transition_us = _phase5_landed_transition_us;

	// The ownership ledger, as the status topic reports it. The purpose and the token are gated on the
	// same fact the three wheel fields above are: they describe a frame this arbiter put on
	// `fixed_wing_runway_control` for a consumer to act on, and on a cycle it published nothing there
	// was no such frame. Reporting the purpose anyway would tell the consumer to clear a wheel on the
	// strength of a neutral that never reached it -- and, on the vision side, would let the ledger
	// record an ownership as consumed when no heading was handed over.
	//
	// The ledger's own fields are reported unconditionally, because they are facts about the ledger
	// rather than about the cycle: an obligation is open, a fault is latched and an allocation happened
	// whether or not this cycle carried anything, and a cycle the arbiter did not publish on is exactly
	// the cycle an operator most needs to see one in.
	const bool ledger_attached = _param_p5r_en.get() != 0;

	if (ledger_attached) {
		const runwaytakeoff::Phase5WheelConsumerRegistry &registry = runwaytakeoff::phase5WheelConsumerRegistry();

		if (arbiter_owns_wheel) {
			status.frame_purpose = _phase5_rollout_verdict.frame_purpose;
			status.ownership_token = _phase5_rollout_verdict.ownership_token;
		}

		status.ownership_allocated = _phase5_rollout_verdict.ownership_allocated;
		status.ownership_refused = _phase5_rollout_verdict.ownership_refused;
		status.registry_refusal = _phase5_rollout_verdict.ownership_refusal;
		status.registry_obligation = _phase5_rollout_verdict.registry_obligation;
		status.registry_fault = _phase5_rollout_verdict.registry_fault;
		status.registry_residue_marked = registry.residueMarked();
		status.wheel_consumer_process_id = registry.processId();
		status.wheel_consumer_instance = registry.consumerInstance();
		status.wheel_consumer_rebuild_sequence = registry.rebuildSequence();
		status.wheel_consumer_registration_us = registry.lastChangeUs();
	}

	_phase5_rollout_status_pub.publish(status);
}

void
FixedWingModeManager::publish_phase5_landing_evidence_status(const hrt_abstime now)
{
	// Every field here is a copy of a decision made somewhere else: the eligibility and the admission
	// result come from `Phase5Evidence`'s verdict, the flight identity from the session record, and
	// the heading from the same `vehicle_attitude` sample the takeoff path steers on. Nothing is
	// recomputed, so the bridge cannot be told an eligibility PX4 does not act on, or handed a
	// heading this build would not steer with.
	//
	// Published on every cycle in every mode, disabled ones included: a bridge that is told
	// "eligible: no, and here is why" can behave, while a bridge told nothing can only guess, and the
	// one guess that matters -- assuming eligibility -- is the one that must not be available.
	phase5_landing_evidence_status_s status{};
	status.timestamp = now;
	status.protocol_version = phase5_landing_evidence_status_s::PROTOCOL_VERSION;

	status.acknowledgment = _phase5_evidence_verdict.acknowledgment;
	status.state = _phase5_evidence_verdict.state;
	status.reason = _phase5_evidence_verdict.reason;

	status.landing_eligible = _phase5_evidence_verdict.landing_eligible;
	status.accepted_sender_session_id = _phase5_evidence_verdict.accepted_sender_session_id;
	status.accepted_sequence = _phase5_evidence_verdict.accepted_sequence;

	// The heading and its sample time travel together, and only while there is a sample to speak of.
	// A zero timestamp means no attitude has been observed yet, which the bridge must read as "no
	// basis for a target" rather than as an old one, so the heading is NaN rather than a stale yaw.
	const bool heading_usable = _attitude_timestamp != 0 && PX4_ISFINITE(_yaw);
	status.vehicle_heading_timestamp = heading_usable ? _attitude_timestamp : 0;
	status.vehicle_heading_rad_ned = heading_usable ? _yaw : NAN;

	status.armed_session_id = _landing_session.record().armed_session_id;
	status.px4_boot_nonce = _px4_boot_nonce;

	_phase5_landing_evidence_status_pub.publish(status);
}

void
FixedWingModeManager::update_landing_session(const hrt_abstime now)
{
	// Phase 5 session record. `_landing_session` is evaluated on every cycle in every mode so its
	// lifetime is independent of both GroundAlignment's takeoff-only reset and the position
	// controller's mode dispatch.

	// The PX4-owned boot identity is published by GroundAlignment. Until a consumer publishes one
	// there is no identity to share, and the record treats "no identity" as "not yet proven" rather
	// than as a match.
	ground_alignment_status_s alignment_status{};

	if (_ground_alignment_status_sub.update(&alignment_status) && alignment_status.px4_boot_nonce != 0) {
		_px4_boot_nonce = alignment_status.px4_boot_nonce;
	}

	// Only the actual estimate is ever offered to the record. PX4 Home (the estimator origin the
	// EKF publishes on `vehicle_local_position`) and the QGC planned home position are never read
	// here: `_current_latitude`/`_current_longitude` come from `vehicle_global_position`, which is
	// the fused estimate itself, so the record cannot mistake Home for the vehicle. Which *cycle*
	// of that estimate a capture may come from is the record's own policy: it freezes the newest
	// estimate it observed while disarmed, and resolves a handoff back to the cycle that accepted
	// it, so neither capture can be taken from a cycle the record did not observe.
	runwaytakeoff::LandingSession::Sample sample{};

	const bool origin_usable = _local_pos.xy_global && _current_global_position_timestamp != 0
				   && PX4_ISFINITE(_local_pos.ref_lat) && PX4_ISFINITE(_local_pos.ref_lon);
	const bool global_position_usable = origin_usable
					    && PX4_ISFINITE(_current_latitude) && PX4_ISFINITE(_current_longitude);

	// Freshness is bounded by *both* estimator inputs, so a stall in the global position can never
	// be masked by a still-fresh local position. `timestamp == 0` means no estimate has been
	// observed yet, which the record reports as "no valid position" rather than as a stale one.
	if (_local_pos.timestamp == 0 || _current_global_position_timestamp == 0) {
		sample.timestamp = 0;

	} else {
		sample.timestamp = (_current_global_position_timestamp < _local_pos.timestamp)
				   ? _current_global_position_timestamp : _local_pos.timestamp;
	}

	sample.valid = global_position_usable && _local_pos.xy_valid
		       && PX4_ISFINITE(_local_pos.x) && PX4_ISFINITE(_local_pos.y);
	sample.latitude_deg = _current_latitude;
	sample.longitude_deg = _current_longitude;
	sample.local_x_m = _local_pos.x;
	sample.local_y_m = _local_pos.y;
	sample.origin.valid = origin_usable;
	sample.origin.latitude_deg = _local_pos.ref_lat;
	sample.origin.longitude_deg = _local_pos.ref_lon;
	sample.origin.timestamp = _local_pos.ref_timestamp;
	sample.origin.xy_reset_counter = _local_pos.xy_reset_counter;

	// The mission's own ending, for the chain test below. Read from the topic Commander reads before
	// it commands the change out of `AUTO_MISSION`, and read on the terms that ask the question the
	// chain test actually has: *was this completion reported before this flight entered loiter*.
	//
	// What is stored is the report's own stamp rather than a flag, and that is the fix. The navigator
	// publishes `finished` and Commander commands `AUTO_LOITER` in answer to it, but those are two
	// independent publications and this module reads them on its own schedule -- so asking "was the
	// vehicle in `AUTO_MISSION` when I read this" is asking which of two readers happened to run
	// first, not asking about the flight. Lose that race and the completion is read from a loiter the
	// vehicle has already entered, the latch never sets, and the session is closed at the end of every
	// nominal mission -- precisely where the landing rollout this chain exists to supervise begins.
	// The stamps are ordered by the flight itself, so no interleaving of the two readers can change
	// the answer. `update()` is called by hand because the topic is published on change: the
	// completion is read once, at its publication, and the chain test has to be answerable on every
	// cycle after that, which is what the stamp is for.
	if (_mission_result_sub.update()) {
		const mission_result_s &mission_result = _mission_result_sub.get();

		if (_control_mode.flag_armed && mission_result.finished && !mission_result.failure) {
			_phase5_mission_finished_us = mission_result.timestamp;
		}
	}

	// The loiter this side is in, stamped at the edge into it rather than read as a state. Two loiters
	// separated by another mode are two different answers to the completion question, and a stamp
	// carried across the gap would make the second look like it had begun with the first. Both stamps
	// are scoped to the episode, not just the one this comment is about: the loiter stamp is set at
	// the edge, and the completion is cleared when the loiter it answered ends, because a completion
	// kept across the gap is ordered against an entry that came later and answers it. The previous
	// state is kept for the same reason the stamp is an edge: "the state I am in" is not one.
	//
	// The stamp is Commander's own publication time for the transition -- the stamp on the
	// `vehicle_status` whose `nav_state` this branch is reading -- and *which* stamp it is, is the
	// whole of the correction. Ordering the completion against the cycle's `now` asked the right
	// question of the wrong clock, and on the only path that can reach this branch there is no other
	// clock it could have used: the two callers above are the internal one at `_local_pos.timestamp`
	// (the estimator's sample) and the external-nav-state one at `hrt_absolute_time()`, and the
	// latter runs *because* the navigation state is an external one, so `nav_state` cannot be
	// `AUTO_LOITER` there and this branch is not entered. Inside one iteration the estimator publishes
	// before the navigator publishes the result that commanded the transition, so that sample is
	// stamped *earlier* than the completion it has to be ordered after, by more than the completion
	// is, and a chain test that read the order off it closed the session at the end of every nominal
	// mission -- the same failure the state-gated latch produced, arrived at from the other clock. The
	// pair that does answer the question is the flight's own two publications: the navigator's result
	// and Commander's transition, which is published after Commander acted on that result. Both are
	// read by this module whenever they arrive and neither moves because of when it did.
	//
	// Leaving loiter ends the episode the completion above was ordered against, so the completion goes
	// with it. Without this the stamp outlives its loiter, and it is the *next* entry that pays: that
	// entry is stamped later still, so a completion the first loiter already answered orders before it
	// too, `finished < loiter_since` holds again, and the second loiter is read as the mission's own.
	// That is the same error as the race above reached from the other side -- the association is again
	// to a transition the completion did not answer -- and it is the direction that never lets go: the
	// session stops closing for the rest of the armed flight, so an operator's later departure is no
	// longer an exit. One completion answers one transition, and that transition is the loiter that
	// follows it. (The clearing is written here rather than inside the branch below because the branch
	// is pinned, as an exact form, by `test/phase5_session_record_snapshot_test.py`.)
	if (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER) {
		if (_phase5_previous_nav_state != vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER) {
			_phase5_loiter_since_us = _vehicle_status.timestamp;
		}

	} else {
		if (_phase5_previous_nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER) {
			_phase5_mission_finished_us = 0;
		}

		_phase5_loiter_since_us = 0;
	}

	_phase5_previous_nav_state = _vehicle_status.nav_state;

	// The latch belongs to one armed flight, and disarm is where a flight ends. Clearing it here
	// rather than only on a new takeoff keeps a completed mission from being inherited as the next
	// flight's, which is the one way this latch could outlive the thing it is about. The loiter stamp
	// goes with it: an entry into loiter that outlived the flight it was stamped in would order itself
	// against the next flight's completion and answer a question about a mission it never saw.
	if (!_control_mode.flag_armed) {
		_phase5_mission_finished_us = 0;
		_phase5_loiter_since_us = 0;
		_phase5_previous_nav_state = vehicle_status_s::NAVIGATION_STATE_MAX;
	}

	// The approved Phase 3-to-mission chain. Leaving it is an abort of the chain, not a normal end
	// of it, so the record is closed rather than carried into whatever the operator does next.
	//
	// `AUTO_LOITER` is part of the chain when the mission finished into it. That is not a concession
	// to the state's name: it is the state Commander itself commands on a completed mission
	// (`Commander.cpp:2124-2129`), so a chain test that stopped at `AUTO_MISSION` would invalidate
	// the session at the end of every nominal flight -- and at the worst possible moment, because
	// what comes next is precisely the landing rollout this chain exists to supervise. A landing
	// rollout after a normal mission completion still belongs to Phase 5; only an ending that is not
	// the mission's own is an exit.
	//
	// The two stamps are the fact that separates them, and they are compared by the clock rather than
	// by the state, for the reason given where they are set -- including which stamp *each* of them is,
	// which is the half of this correction that a running PX4, and not the battery, is the witness to.
	// `finished_us < loiter_since_us` says the completion was published before this flight's transition
	// into loiter was, so the loiter is what answered it -- which is true whichever of the two readers
	// ran first, and whichever position sample this module happened to consume while it ran. Strictly
	// before: a completion published at or after the transition was not answered by it. That is the one
	// case the comparison has to reject, and it is the operator's loiter rather than the mission's --
	// the vehicle was already there for some other reason when the completion arrived, so the chain is
	// over and leaving it is an exit.
	const bool mission_finished_into_loiter = _phase5_mission_finished_us != 0 && _phase5_loiter_since_us != 0
			&& _phase5_mission_finished_us < _phase5_loiter_since_us;
	const bool chain_ok = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF)
			      || (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION)
			      || mission_finished_into_loiter;
	const bool manual_abort = (_landing_abort_status != position_controller_landing_status_s::NOT_ABORTED);

	_landing_session.update(now, _control_mode.flag_armed, chain_ok, manual_abort, _px4_boot_nonce, sample);

	// Extend the same session with the accepted Phase 3 handoff. The claim carries the cycle
	// GroundAlignment accepted it on and the accepted yaw; the record supplies the position from
	// its own observation of that cycle, so the acceptance cannot be paired with a newer estimate.
	// `latchHandoff` validates the claim against the open armed session and the capture origin
	// before it publishes anything.
	const GroundAlignment::CompletedHandoff &completed_handoff = _ground_alignment.completedHandoff();

	if (completed_handoff.valid) {
		runwaytakeoff::LandingSession::Handoff handoff{};
		handoff.valid = true;
		handoff.accepted_cycle = completed_handoff.timestamp;
		handoff.px4_boot_nonce = completed_handoff.px4_boot_nonce;
		handoff.sender_session_id = completed_handoff.accepted_sender_session_id;
		handoff.sequence = completed_handoff.accepted_sequence;
		handoff.heading_rad_ned = completed_handoff.vehicle_heading_rad_ned;

		_landing_session.latchHandoff(handoff, now);
	}

	const runwaytakeoff::LandingSession::Record &record = _landing_session.record();

	phase5_session_record_s record_msg{};
	record_msg.timestamp = now;
	record_msg.protocol_version = phase5_session_record_s::PROTOCOL_VERSION;
	record_msg.state = record.state;
	record_msg.reason = record.reason;
	record_msg.valid = record.valid;

	record_msg.px4_boot_nonce = record.px4_boot_nonce;
	record_msg.armed_session_id = record.armed_session_id;
	record_msg.arm_timestamp = record.arm_timestamp;

	record_msg.pre_arm_valid = record.pre_arm_valid;
	record_msg.pre_arm_timestamp = record.pre_arm_timestamp;
	record_msg.pre_arm_latitude_deg = record.pre_arm_latitude_deg;
	record_msg.pre_arm_longitude_deg = record.pre_arm_longitude_deg;
	record_msg.pre_arm_local_x_m = record.pre_arm_local_x_m;
	record_msg.pre_arm_local_y_m = record.pre_arm_local_y_m;

	record_msg.handoff_valid = record.handoff_valid;
	record_msg.handoff_timestamp = record.handoff_timestamp;
	record_msg.handoff_px4_boot_nonce = record.handoff_px4_boot_nonce;
	record_msg.handoff_sender_session_id = record.handoff_sender_session_id;
	record_msg.handoff_sequence = record.handoff_sequence;
	record_msg.handoff_heading_rad_ned = record.handoff_heading_rad_ned;
	record_msg.handoff_latitude_deg = record.handoff_latitude_deg;
	record_msg.handoff_longitude_deg = record.handoff_longitude_deg;
	record_msg.handoff_local_x_m = record.handoff_local_x_m;
	record_msg.handoff_local_y_m = record.handoff_local_y_m;

	record_msg.origin_valid = record.origin.valid;
	record_msg.origin_latitude_deg = record.origin.latitude_deg;
	record_msg.origin_longitude_deg = record.origin.longitude_deg;
	record_msg.origin_timestamp = record.origin.timestamp;
	record_msg.origin_xy_reset_counter = record.origin.xy_reset_counter;

	record_msg.origin_refresh_count = record.origin_refresh_count;
	record_msg.refreshed_valid = record.refreshed_valid;
	record_msg.refreshed_origin_latitude_deg = record.refreshed_origin.latitude_deg;
	record_msg.refreshed_origin_longitude_deg = record.refreshed_origin.longitude_deg;
	record_msg.refreshed_origin_timestamp = record.refreshed_origin.timestamp;
	record_msg.refreshed_xy_reset_counter = record.refreshed_origin.xy_reset_counter;
	record_msg.pre_arm_refreshed_local_x_m = record.pre_arm_refreshed_local_x_m;
	record_msg.pre_arm_refreshed_local_y_m = record.pre_arm_refreshed_local_y_m;
	record_msg.handoff_refreshed_local_x_m = record.handoff_refreshed_local_x_m;
	record_msg.handoff_refreshed_local_y_m = record.handoff_refreshed_local_y_m;

	_phase5_session_record_pub.publish(record_msg);
}

extern "C" __EXPORT int fw_mode_manager_main(int argc, char *argv[])
{
	return ModuleBase::main(FixedWingModeManager::desc, argc, argv);
}
