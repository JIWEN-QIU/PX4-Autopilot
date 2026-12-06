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


/**
 * @file FixedWingModeManager.hpp
 * Implementation of various fixed-wing control modes.
 */

#ifndef FIXEDWINGMODEMANAGER_HPP_
#define FIXEDWINGMODEMANAGER_HPP_

#include "launchdetection/LaunchDetector.h"
#include "runway_takeoff/RunwayTakeoff.h"
#include "runway_takeoff/GroundAlignment.h"
#include "runway_takeoff/LandingAbort.h"
#include "runway_takeoff/LandingSession.h"
#include "runway_takeoff/Phase5DisarmHandshake.h"
#include "runway_takeoff/Phase5Evidence.h"
#include "runway_takeoff/Phase5LandingPlan.h"
#include "runway_takeoff/Phase5Rollout.h"
#include "runway_takeoff/Phase5RolloutLine.hpp"
#include "ControllerConfigurationHandler.hpp"

#include <float.h>
#include <drivers/drv_hrt.h>
#include <lib/geo/geo.h>
#include <lib/atmosphere/atmosphere.h>
#include <lib/npfg/DirectionalGuidance.hpp>
#include <lib/mathlib/mathlib.h>
#include <lib/perf/perf_counter.h>
#include <lib/slew_rate/SlewRate.hpp>
#include <lib/sticks/Sticks.hpp>
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <uORB/uORB.h>

#include <uORB/Publication.hpp>
#include <uORB/PublicationMulti.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/airspeed_validated.h>
#include <uORB/topics/fixed_wing_lateral_setpoint.h>
#include <uORB/topics/fixed_wing_lateral_guidance_status.h>
#include <uORB/topics/fixed_wing_longitudinal_setpoint.h>
#include <uORB/topics/fixed_wing_runway_control.h>
#include <uORB/topics/ground_alignment_status.h>
#include <uORB/topics/mission.h>
#include <uORB/topics/mission_result.h>
#include <uORB/topics/phase4_handoff_bearing_status.h>
#include <uORB/topics/phase5_disarm_handshake_ack.h>
#include <uORB/topics/phase5_disarm_handshake_request.h>
#include <uORB/topics/phase5_landing_evidence.h>
#include <uORB/topics/phase5_landing_evidence_status.h>
#include <uORB/topics/phase5_landing_target.h>
#include <uORB/topics/phase5_rollout_status.h>
#include <uORB/topics/phase5_rollout_line_status.h>
#include <uORB/topics/phase5_session_record.h>
#include <uORB/topics/landing_gear.h>
#include <uORB/topics/landing_gear_wheel.h>
#include <uORB/topics/launch_detection_status.h>
#include <uORB/topics/normalized_unsigned_setpoint.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/position_controller_landing_status.h>
#include <uORB/topics/position_controller_status.h>
#include <uORB/topics/position_setpoint_triplet.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_local_position_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/wind.h>
#include <uORB/topics/orbit_status.h>

#ifdef CONFIG_FIGURE_OF_EIGHT
#include "figure_eight/FigureEight.hpp"
#include <uORB/topics/figure_eight_status.h>
#endif // CONFIG_FIGURE_OF_EIGHT

using namespace launchdetection;
using namespace runwaytakeoff;
using namespace time_literals;

using matrix::Vector2d;
using matrix::Vector2f;

// [m] initial distance of waypoint in front of plane in heading hold mode
static constexpr float HDG_HOLD_DIST_NEXT = 3000.0f;

// [rad/s] max yawrate at which plane locks yaw for heading hold mode
static constexpr float HDG_HOLD_YAWRATE_THRESH = 0.15f;

// [.] max manual roll/yaw normalized input from user which does not change the locked heading
static constexpr float HDG_HOLD_MAN_INPUT_THRESH = 0.01f;

// [us] time after which we abort landing if terrain estimate is not valid. this timer start whenever the terrain altitude
// was previously valid, and has changed to invalid.
static constexpr hrt_abstime TERRAIN_ALT_TIMEOUT = 1_s;

// [us] within this timeout, if a distance sensor measurement not yet made, the land waypoint altitude is used for terrain
// altitude. this timer starts at the beginning of the landing glide slope.
static constexpr hrt_abstime TERRAIN_ALT_FIRST_MEASUREMENT_TIMEOUT = 10_s;

// [.] max throttle from user which will not lead to motors spinning up in altitude controlled modes
static constexpr float THROTTLE_THRESH = -.9f;

// [us] time after which the wind estimate is disabled if no longer updating
static constexpr hrt_abstime WIND_EST_TIMEOUT = 10_s;

// [s] minimum time step between auto control updates
static constexpr float MIN_AUTO_TIMESTEP = 0.01f;

// [s] maximum time step between auto control updates
static constexpr float MAX_AUTO_TIMESTEP = 0.05f;

// [rad] minimum pitch while airspeed has not yet reached a controllable value in manual position controlled takeoff modes
static constexpr float MIN_PITCH_DURING_MANUAL_TAKEOFF = 0.0f;

// [m] arbitrary buffer altitude added to clearance altitude setpoint during takeoff to ensure aircraft passes the clearance
// altitude while waiting for navigator to flag it exceeded
static constexpr float kClearanceAltitudeBuffer = 10.0f;

// [m/s] maximum rate at which the touchdown position can be nudged
static constexpr float MAX_TOUCHDOWN_POSITION_NUDGE_RATE = 4.0f;

// [.] normalized deadzone threshold for manual nudging input
static constexpr float MANUAL_TOUCHDOWN_NUDGE_INPUT_DEADZONE = 0.15f;

// [s] time interval after touchdown for ramping in runway clamping constraints (touchdown is assumed at FW_LND_TD_TIME after start of flare)
static constexpr float POST_TOUCHDOWN_CLAMP_TIME = 0.5f;

// [] Stick deadzon
static constexpr float kStickDeadBand = 0.06f;

// [us] how long a published Phase 5 landing verdict may still be used by the ground-release gate.
//
// The navigator republishes the verdict on every navigator cycle, so this is not a bound on how often
// the geometry is derived -- it is a bound on how long the gate may keep acting on a verdict nobody
// is publishing any more. It is deliberately short: the gate's question is "is the landing geometry
// of *this* flight validated", and a navigator that has stopped answering has not answered. Same
// order as the airspeed-validity window above, for the same reason: a consumer gate that outlives its
// producer by more than a few cycles is deciding on the strength of its own memory.
static constexpr hrt_abstime kPhase5PlanMaxAgeUs = 1_s;

class FixedWingModeManager final : public ModuleBase, public ModuleParams,
	public px4::WorkItem
{
public:
	static Descriptor desc;

	FixedWingModeManager();
	~FixedWingModeManager() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	bool init();

private:
	void Run() override;

	uORB::SubscriptionCallbackWorkItem _local_pos_sub{this, ORB_ID(vehicle_local_position)};

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	uORB::Subscription _airspeed_validated_sub{ORB_ID(airspeed_validated)};
	uORB::Subscription _wind_sub{ORB_ID(wind)};
	uORB::Subscription _control_mode_sub{ORB_ID(vehicle_control_mode)};
	uORB::Subscription _global_pos_sub{ORB_ID(vehicle_global_position)};
	uORB::Subscription _pos_sp_triplet_sub{ORB_ID(position_setpoint_triplet)};
	uORB::Subscription _trajectory_setpoint_sub{ORB_ID(trajectory_setpoint)};
	uORB::Subscription _vehicle_angular_velocity_sub{ORB_ID(vehicle_angular_velocity)};
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_attitude_setpoint_sub{ORB_ID(vehicle_attitude_setpoint)};
	uORB::Subscription _vehicle_command_sub{ORB_ID(vehicle_command)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	// PX4-owned boot identity, published by GroundAlignment. The Phase 5 session record shares it
	// so a handoff from a different boot can never be accepted as this boot's.
	uORB::Subscription _ground_alignment_status_sub{ORB_ID(ground_alignment_status)};
	// Phase 5 effective landing plan, published by the navigator from the same derivation whose
	// overlay rewrites the mission items the position setpoints are made from. The ground-release
	// gate below reads it so "the landing geometry has been validated" is a property of the geometry
	// that is actually flown rather than of a second opinion about it.
	uORB::Subscription _phase5_landing_target_sub{ORB_ID(phase5_landing_target)};
	uORB::SubscriptionData<phase5_landing_target_s> _phase5_line_target_sub{ORB_ID(phase5_landing_target)};
	uORB::SubscriptionData<mission_s> _phase5_line_mission_sub{ORB_ID(mission)};
	runwaytakeoff::Phase5RolloutLine::Verdict _phase5_line_verdict{};
	uint64_t _phase5_line_session_key{0};
	uint64_t _phase5_line_boot_key{0};
	uint8_t _phase5_line_heading_reset_counter{0};
	bool _phase5_line_heading_reset_refused{false};

	// Commander's answer to the ground-release handshake. The boundary asks before it lets the
	// takeoff roll start and reads the answer here; the two topics exist because PX4 maps one `.msg`
	// to one topic, and the request and the answer have different publishers.
	uORB::Subscription _phase5_disarm_handshake_ack_sub{ORB_ID(phase5_disarm_handshake_ack)};
	// The uploaded mission, for its identity alone. The gate holds a verdict between publications and
	// has to be able to ask whether that verdict belongs to the mission loaded now; the armed session
	// is not enough on its own, because a re-upload inside one armed session keeps the session and
	// replaces the mission. `SubscriptionData` because the mission topic is published on change rather
	// than continuously, so the last value has to survive the cycles in between; the gate calls
	// `update()` itself, which is what makes `get()` the newest value rather than the one the
	// constructor found.
	uORB::SubscriptionData<mission_s> _mission_sub{ORB_ID(mission)};
	// Whether the mission reached its end while this flight was flying it. The approved chain ends
	// by the navigator leaving `AUTO_MISSION`, and it leaves it two ways -- because the mission
	// finished, or because somebody took the vehicle out of it. Only the first is a normal end, and
	// this is the fact that tells them apart: the same `mission_result.finished` Commander reads
	// before it commands the change to `AUTO_LOITER`. Latest-value and published on change, so
	// `update()` is called by hand and the latch, not the topic, is what carries across cycles.
	uORB::SubscriptionData<mission_result_s> _mission_result_sub{ORB_ID(mission_result)};

	// The wheel controller's own heartbeat, and the only way the rollout arbiter can know that a
	// reset it published was actually read. `fixed_wing_runway_control` is latest-value and
	// `FixedwingAttitudeControl` runs on a schedule of its own, so a neutral cycle can pass unseen --
	// and the heading it exists to clear then survives the native NAN publish, which preserves a
	// cached setpoint rather than clearing it. That controller is the topic's only publisher and
	// writes it once per one of its cycles, so its stamp is exactly "the wheel controller ran".
	//
	// `SubscriptionData` rather than `SubscriptionCallback`: the stamp has to survive the cycles
	// between the controller's publications, because what the arbiter compares is how recent the
	// consumer's last run was, not whether it ran on this particular cycle. Read-only; nothing here
	// publishes to it.
	uORB::SubscriptionData<landing_gear_wheel_s> _landing_gear_wheel_sub{ORB_ID(landing_gear_wheel)};

	uORB::Publication<vehicle_local_position_setpoint_s> _local_pos_sp_pub{ORB_ID(vehicle_local_position_setpoint)};
	uORB::Publication<position_controller_landing_status_s>	_pos_ctrl_landing_status_pub{ORB_ID(position_controller_landing_status)};
	uORB::Publication<launch_detection_status_s> _launch_detection_status_pub{ORB_ID(launch_detection_status)};
	uORB::PublicationMulti<orbit_status_s> _orbit_status_pub{ORB_ID(orbit_status)};
	uORB::Publication<landing_gear_s> _landing_gear_pub {ORB_ID(landing_gear)};
	uORB::Publication<normalized_unsigned_setpoint_s> _flaps_setpoint_pub{ORB_ID(flaps_setpoint)};
	uORB::Publication<normalized_unsigned_setpoint_s> _spoilers_setpoint_pub{ORB_ID(spoilers_setpoint)};
	uORB::PublicationData<fixed_wing_lateral_setpoint_s> _lateral_ctrl_sp_pub{ORB_ID(fixed_wing_lateral_setpoint)};
	uORB::PublicationData<fixed_wing_longitudinal_setpoint_s> _longitudinal_ctrl_sp_pub{ORB_ID(fixed_wing_longitudinal_setpoint)};
	uORB::Publication<fixed_wing_lateral_guidance_status_s> _fixed_wing_lateral_guidance_status_pub{ORB_ID(fixed_wing_lateral_guidance_status)};
	uORB::Publication<fixed_wing_runway_control_s> _fixed_wing_runway_control_pub{ORB_ID(fixed_wing_runway_control)};
	uORB::Publication<phase4_handoff_bearing_status_s> _phase4_handoff_bearing_status_pub{ORB_ID(phase4_handoff_bearing_status)};
	uORB::Publication<phase5_session_record_s> _phase5_session_record_pub{ORB_ID(phase5_session_record)};
	uORB::Publication<phase5_rollout_status_s> _phase5_rollout_status_pub{ORB_ID(phase5_rollout_status)};
	uORB::Publication<phase5_rollout_line_status_s> _phase5_rollout_line_status_pub{ORB_ID(phase5_rollout_line_status)};
	uORB::Publication<phase5_disarm_handshake_request_s> _phase5_disarm_handshake_request_pub{ORB_ID(phase5_disarm_handshake_request)};
	// The bridge-ward handshake: which flight this is, which way it is pointing, and whether
	// post-landed evidence may be formed for it at all. Published every cycle so the bridge never has
	// to infer an eligibility it cannot see, and so a bridge that has gone quiet is distinguishable
	// from one that is sending and being refused.
	uORB::Publication<phase5_landing_evidence_status_s> _phase5_landing_evidence_status_pub{ORB_ID(phase5_landing_evidence_status)};

	position_setpoint_triplet_s _pos_sp_triplet{};
	vehicle_control_mode_s _control_mode{};
	vehicle_local_position_s _local_pos{};
	vehicle_status_s _vehicle_status{};

	CombinedControllerConfigurationHandler _ctrl_configuration_handler;

	Vector2f _lpos_where_backtrans_started;

	bool _position_setpoint_previous_valid{false};
	bool _position_setpoint_current_valid{false};
	bool _position_setpoint_next_valid{false};

	perf_counter_t _loop_perf; // loop performance counter

	// [us] Last absolute time position control has been called
	hrt_abstime _last_time_position_control_called{0};

	uint8_t _position_sp_type{0};

	enum FW_POSCTRL_MODE {
		FW_POSCTRL_MODE_AUTO,
		FW_POSCTRL_MODE_AUTO_ALTITUDE,
		FW_POSCTRL_MODE_AUTO_CLIMBRATE,
		FW_POSCTRL_MODE_AUTO_TAKEOFF,
		FW_POSCTRL_MODE_AUTO_TAKEOFF_NO_NAV,
		FW_POSCTRL_MODE_AUTO_LANDING_STRAIGHT,
		FW_POSCTRL_MODE_AUTO_LANDING_CIRCULAR,
		FW_POSCTRL_MODE_AUTO_PATH,
		FW_POSCTRL_MODE_MANUAL_POSITION,
		FW_POSCTRL_MODE_MANUAL_ALTITUDE,
		FW_POSCTRL_MODE_TRANSITION_TO_HOVER_LINE_FOLLOW,
		FW_POSCTRL_MODE_TRANSITION_TO_HOVER_HEADING_HOLD,
		FW_POSCTRL_MODE_OTHER
	} _control_mode_current{FW_POSCTRL_MODE_OTHER}; // used to check if the mode has changed

	enum StickConfig {
		STICK_CONFIG_SWAP_STICKS_BIT = (1 << 0),
		STICK_CONFIG_ENABLE_AIRSPEED_SP_MANUAL_BIT = (1 << 1)
	};


	Sticks _sticks{this};

	// VEHICLE STATES

	double _current_latitude{0};
	double _current_longitude{0};
	// [us] Publication time of the vehicle_global_position sample behind the two values above. The
	// Phase 5 session record bounds the freshness of a capture by both estimator inputs, so a stall
	// in the global position can never be masked by a still-fresh local position.
	hrt_abstime _current_global_position_timestamp{0};
	float _current_altitude{0.f};

	float _yaw{0.0f};
	// [us] Publication time of the `vehicle_attitude` sample `_yaw` was taken from. The Phase 5
	// handshake publishes the heading together with its own sample time, so the bridge can tell a
	// heading that is merely present from one that is current, exactly as the Phase 3 handshake does.
	hrt_abstime _attitude_timestamp{0};
	float _yawrate{0.0f};
	float _pitch{0.0f}; // [rad] current pitch angle from attitude
	float _throttle{0.0f}; // [0-1] last set throttle

	float _body_acceleration_x{0.f};
	float _body_velocity_x{0.f};

	MapProjection _global_local_proj_ref{};

	float _reference_altitude{NAN}; // [m AMSL] altitude of the local projection reference point

	bool _landed{true};

	// When `_landed` was measured. The Phase 5 gate ages the estimate against this rather than
	// trusting the flag on its own: a subscriber keeps the last sample it was handed, so a flag with
	// no stamp cannot tell a landed vehicle from a land detector that stopped publishing.
	uint64_t _landed_timestamp{0};

	// MANUAL MODES

	// indicates whether we have completed a manual takeoff in a position control mode
	bool _completed_manual_takeoff{false};

	// [rad] yaw setpoint for manual position mode heading hold
	float _hdg_hold_yaw{0.0f};

	bool _hdg_hold_enabled{false}; // heading hold enabled
	bool _yaw_lock_engaged{false}; // yaw is locked for heading hold

	Vector2f _hdg_hold_position{}; // position where heading hold started

	// [.] normalized setpoint for manual altitude control [-1,1]; -1,0,1 maps to min,zero,max height rate commands
	float _manual_control_setpoint_for_height_rate{0.0f};

	// [.] normalized setpoint for manual airspeed control [-1,1]; -1,0,1 maps to min,cruise,max airspeed commands
	float _manual_control_setpoint_for_airspeed{0.0f};

	// [m/s] airspeed setpoint for manual modes commanded via MAV_CMD_DO_CHANGE_SPEED
	float _commanded_manual_airspeed_setpoint{NAN};

	// AUTO TAKEOFF

	// [m] ground altitude AMSL where the plane was launched
	float _takeoff_ground_alt{0.0f};

	// class handling launch detection methods for fixed-wing takeoff
	LaunchDetector _launchDetector;

	// true if a launch, specifically using the launch detector, has been detected
	bool _launch_detected{false};

	// [us] time stamp of (runway/catapult) launch detection
	hrt_abstime _time_launch_detected{0};

	// [deg] global position of the vehicle at the time launch is detected (using launch detector) or takeoff is started (runway)
	Vector2d _takeoff_init_position{0, 0};

	// [rad] current vehicle yaw at the time the launch is detected
	float _launch_current_yaw{0.f};

	// class handling runway takeoff for fixed-wing UAVs with steerable wheels
	RunwayTakeoff _runway_takeoff;
	GroundAlignment _ground_alignment;

	// PX4-owned Phase 5 landing-session record. Deliberately a sibling of GroundAlignment rather
	// than part of it: its lifetime must outlive GroundAlignment's takeoff-only reset so the
	// pre-Arm and handoff captures stay valid through takeoff and the landing mission.
	LandingSession _landing_session;
	// Last PX4-owned boot identity observed on `ground_alignment_status`. Latched here because the
	// uORB subscription only yields a value when the publisher emits, while the session record needs
	// the identity on every cycle it evaluates a capture.
	uint64_t _px4_boot_nonce{0};

	// Phase 5 landing-rollout arbitration. A sibling of the session record for the same reason: the
	// record says which flight this is, and this says who owns the nose wheel on it and when the
	// rollout has stopped. Evaluated on every cycle in every mode so the disarm approval is a
	// property of the flight rather than of whichever controller happens to be running.
	Phase5Rollout::State _phase5_rollout_state{};
	Phase5Rollout::Verdict _phase5_rollout_verdict{};
	// The stamp of the newest `fixed_wing_runway_control` frame this module published, from any of its
	// publish sites, or zero when it has published none since it started. The wheel controller decides
	// whether to follow a heading or clear itself from the age of that stamp, so this is the record the
	// arbiter needs to recognise the one condition in which the controller provably clears its own
	// cache without being told to. See `publish_runway_control`.
	uint64_t _last_runway_control_publish_us{0};
	// Post-landed rollout evidence from the Phase 5 bridge. A *dedicated* topic, not the Phase 3
	// request one: the two carry the same kind of thing but are bound to different flights -- this
	// one to an armed session, the Phase 3 one to a boot -- and a shared topic would let a Phase 3
	// takeoff-alignment request be drained as post-landed rollout evidence, or the reverse. Nothing
	// on this path can reach the takeoff request queue.
	//
	// The lease is the TTL the message itself declared, measured from PX4's own receive stamp, so a
	// bridge that stops releases the wheel instead of freezing the last heading it delivered. The
	// admissibility rules live in `Phase5Evidence`, which the host suite executes; this member is
	// only the state they carry between cycles.
	uORB::Subscription _phase5_evidence_sub{ORB_ID(phase5_landing_evidence)};
	Phase5Evidence::State _phase5_evidence_state{};   // the latch, lease and replay bookkeeping
	Phase5Evidence::Verdict _phase5_evidence_verdict{};
	// The rollout's two alarm edges, one per axis. Both conditions last for as long as their cause
	// does, so the operator event is raised on the transition into the condition rather than every
	// cycle at 50 Hz, and re-armed when the condition clears so a later episode is reported again.
	bool _phase5_rollout_evidence_alarm_sent{false};
	bool _phase5_rollout_stop_alarm_sent{false};
	// The cleanup axis' two edges. `cleanup_suspended` is the ordinary "owed but not yet publishable"
	// state and clears itself as soon as a window opens; `cleanup_fault` is the latched one that only
	// an operator can resolve. They are tracked separately because the fault is raised at Emergency
	// and must not be de-armed by a suspension that comes and goes underneath it.
	bool _phase5_rollout_cleanup_suspended_sent{false};
	bool _phase5_rollout_cleanup_fault_sent{false};
	// The ownership ledger's own fault, which is a different failure from the two above: the arbiter
	// could not establish which consumer owns the wheel, or the facility could not record what it was
	// asked to record. It is latched in the facility, sticky across sessions, and forbids a new Phase 5
	// owner -- so it is raised at Emergency on its edge and never de-armed, because nothing that happens
	// later makes it untrue.
	bool _phase5_registry_fault_sent{false};
	// Latch that this PX4 boot is configured for the isolated Phase 3 path.
	// It distinguishes the stock G3_ALIGN_EN=0 baseline from a Phase 3 cycle
	// whose local authorization is later revoked.
	bool _phase3_ground_alignment_configured{false};
	// True after the completed Phase 3 heading is actively held on the ground.
	// Post-liftoff Phase 3 cycles keep the wheel neutral so the physical steering
	// joint cannot be actuated in the air.
	bool _phase3_handoff_heading_hold_active{false};

	// Phase 5 ground-release gate. The last verdict the navigator published, with the flight it was
	// derived for. `timestamp == 0` means no verdict has been received at all, so "nothing has been
	// derived yet" is distinguishable from "the derivation refused"; both hold the release, but only
	// the second is a fault the operator has to fix, and the alarm text says which.
	//
	// The provenance is kept beside the verdict rather than assumed. A verdict outlives the cycle it
	// arrived on -- `update()` does not redeliver, so the cached values stand until the next
	// publication -- and without the identity of the flight it was derived for it would go on
	// speaking for whatever flight came next. `provenanceMatches()` is what decides whether it still
	// may. `_phase5_inhibit_alarm_sent` makes the alarm fire on the edge rather than every cycle.
	runwaytakeoff::Phase5LandingPlan::PlanProvenance _phase5_plan_provenance{};
	bool _phase5_plan_valid{false};
	uint8_t _phase5_plan_reason{0};
	bool _phase5_inhibit_alarm_sent{false};

	// Phase 5 ground-release handshake, the state the boundary keeps between cycles while it waits
	// for Commander's answer.
	//
	// The transaction is recomputed only when the flight it is about changes, so every request
	// published while the boundary waits carries the *same* id: a repeat asks Commander to re-affirm
	// an installation, not to start a new one. `_phase5_release_installed_us` is Commander's answer
	// as read by this side, and the arm cycle is carried with it because the installation is bound to
	// *that* cycle -- a rearm, or a disarm and rearm inside one armed life, is what makes an old answer
	// stop speaking for the flight. `_phase5_release_attempt` counts boundary entries within one
	// flight, so a release that was refused and then reattempted is a different transaction rather
	// than a replayed one.
	runwaytakeoff::Phase5DisarmHandshake::Identity _phase5_release_identity{};
	uint64_t _phase5_release_transaction{0};
	// Commander's generation, kept for the operator-facing message only. It is never compared against
	// a live flight: this side has no source for it but the answer it is validating, so a comparison
	// would be the answer agreeing with itself. The arm edge below is what the installation is held
	// against, because that is the one form of the same fact this side reads for itself.
	uint64_t _phase5_release_generation{0};
	// The moment the arm cycle the installation was granted in began, as `vehicle_status.armed_time`
	// stated it at install -- cross-checked against this side's own read of that topic before the
	// installation was taken, and re-checked against it every cycle the release is held.
	uint64_t _phase5_release_arm_edge{0};
	uint64_t _phase5_release_installed_us{0};
	uint32_t _phase5_release_attempt{0};
	uint8_t _phase5_release_refusal{runwaytakeoff::Phase5DisarmHandshake::REFUSAL_NOT_RECEIVED};
	bool _phase5_release_alarm_sent{false};

	// The rollout status topic's own identity and the landed edge it counts. Observation only:
	// nothing in the wheel path, the evidence gate or the disarm handshake reads any of these, and
	// the publisher is the only writer.
	//
	// `_phase5_rollout_cycle_sequence` is monotone for the life of the process, so it counts
	// publications rather than edges and never needs resetting. The landed edge is the opposite --
	// it is scoped to the armed session, because a count that carried across a disarm would be a
	// count of two flights -- so it is reset where the session key changes, in the publisher, which
	// is the one place the published session identity is in hand. `_phase5_landed_previous` is the
	// level the last publication saw, so the edge is the publisher's own observation and not an
	// inference from a timeline it did not witness.
	uint32_t _phase5_rollout_cycle_sequence{0};
	uint32_t _phase5_landed_transitions{0};
	uint64_t _phase5_landed_transition_us{0};
	uint64_t _phase5_rollout_session_key{0};
	bool _phase5_landed_previous{true};

	// The mission's own ending, recorded as the *instant it was reported* rather than as a flag, and
	// cleared with the flight. The chain test below reads it to keep the commander-commanded
	// `AUTO_LOITER` of a completed mission inside the approved chain, which is what makes a landing
	// rollout after a normal mission completion still Phase 5's.
	//
	// A stamp and not a bool, because the question is not "did a mission finish" but "did *this*
	// loiter answer a completion" -- and that is a question about order, which a bool cannot carry.
	// The navigator reports `finished` on the topic and Commander commands `AUTO_LOITER` in answer to
	// it, and those are two independent publications read by this module on its own schedule: the
	// state may already have changed by the time this side reads the result that caused the change.
	// Judging the completion by the state it was *seen from* therefore made the answer depend on which
	// of two readers won a race it was never meant to be part of -- and losing it cleared the session
	// at the end of every nominal flight, exactly where the rollout this chain supervises begins.
	// Judging it by the stamps instead asks the question that was always meant: the completion was
	// reported before this flight entered loiter, so the loiter is what answered it.
	//
	// Zero means no completion is standing. The arm edge below is the other half of the ordering: a
	// completion stamped before this flight armed is the previous flight's, and the comparison against
	// the stale stamp is what keeps it from being inherited.
	hrt_abstime _phase5_mission_finished_us{0};

	// The instant the transition into `AUTO_LOITER` was published, taken from the `vehicle_status` that
	// carried it, or zero when the vehicle is not in that state. Held as the transition instant rather
	// than as a bool so that it can be compared with the completion stamp above; re-stamped on each
	// entry into the state, because two loiters separated by another mode are two different answers and
	// a stamp carried across them would make the second one look like it had been running since the
	// first.
	//
	// It is the *publication's* stamp and not the cycle's `now` for the reason the comparison exists:
	// the estimator publishes before the navigator's result, so a completion ordered against the
	// sample is always ordered after -- which is the nominal ending read as an exit -- and the sample
	// is the only other clock available here, because the internal path (the sample) is the only one
	// that can be in `AUTO_LOITER` at all; the external-nav-state caller is in an external state by
	// construction. Commander publishes this message after acting on that result, so the two stamps
	// are the flight's own order.
	hrt_abstime _phase5_loiter_since_us{0};

	// The nav state this side saw last cycle, so that entering `AUTO_LOITER` is recognisable as an
	// edge. Without it the stamp above would be "since this module started", which is a bound on
	// nothing.
	uint8_t _phase5_previous_nav_state{vehicle_status_s::NAVIGATION_STATE_MAX};

	bool _skipping_takeoff_detection{false};

	// AUTO LANDING

	// corresponds to param FW_LND_NUDGE
	enum LandingNudgingOption {
		kNudgingDisabled = 0,
		kNudgeApproachAngle,
		kNudgeApproachPath
	};

	// [us] Start time of the landing approach. If a fixed-wing landing pattern is used, this timer starts *after any
	// orbit to altitude only when the aircraft has entered the final *straight approach.
	hrt_abstime _time_started_landing{0};

	Vector2f _local_landing_orbit_center{NAN, NAN};
	// [m] lateral touchdown position offset manually commanded during landing
	float _lateral_touchdown_position_offset{0.0f};

	// [m] relative vector from land point to approach entrance (NE)
	Vector2f _landing_approach_entrance_offset_vector{};

	// [m] relative height above land point
	float _landing_approach_entrance_rel_alt{0.0f};

	uint8_t _landing_abort_status{position_controller_landing_status_s::NOT_ABORTED};

	// organize flare states XXX: need to split into a separate class at some point!
	struct FlareStates {
		bool flaring{false};
		hrt_abstime start_time{0}; // [us]
		float initial_height_rate_setpoint{0.0f}; // [m/s]
		float initial_pitch{0.0f}; // [rad]
		float initial_throttle{0.0f}; // [0-1] throttle value when flare started
	} _flare_states;

	// [m] last terrain estimate which was valid
	float _last_valid_terrain_alt_estimate{0.0f};

	// [us] time at which we had last valid terrain alt
	hrt_abstime _last_time_terrain_alt_was_valid{0};

	enum TerrainEstimateUseOnLanding {
		kDisableTerrainEstimation = 0,
		kTriggerFlareWithTerrainEstimate,
		kFollowTerrainRelativeLandingGlideSlope
	};

	// AIRSPEED

	float _airspeed_eas{0.f};
	bool _airspeed_valid{false};

	// [us] last time airspeed was received. used to detect timeouts.
	hrt_abstime _time_airspeed_last_valid{0};

	// WIND

	// [m/s] wind velocity vector
	Vector2f _wind_vel{0.0f, 0.0f};

	bool _wind_valid{false};

	hrt_abstime _time_wind_last_received{0}; // [us]

	// VTOL / TRANSITION
	matrix::Vector2d _transition_waypoint{(double)NAN, (double)NAN};
	float _backtrans_heading{NAN};	// used to lock the initial heading for backtransition with no position control

	// ESTIMATOR RESET COUNTERS
	uint8_t _xy_reset_counter{0};
	uint64_t _time_last_xy_reset{0};

	// LATERAL-DIRECTIONAL GUIDANCE

	// CLosest point on path to track
	matrix::Vector2f _closest_point_on_path;

	// nonlinear path following guidance - lateral-directional position control
	DirectionalGuidance _directional_guidance;

	// LANDING GEAR
	int8_t _new_landing_gear_position{landing_gear_s::GEAR_KEEP};

	// FLAPS/SPOILERS
	float _flaps_setpoint{0.f};
	float _spoilers_setpoint{0.f};

	hrt_abstime _time_in_fixed_bank_loiter{0}; // [us]
	float _min_current_sp_distance_xy{FLT_MAX};

#ifdef CONFIG_FIGURE_OF_EIGHT
	/* Loitering */
	FigureEight _figure_eight;
	uORB::Publication<figure_eight_status_s> _figure_eight_status_pub {ORB_ID(figure_eight_status)};
	/**
	 * Vehicle control for the autonomous figure 8 mode.
	 *
	 * @param control_interval Time since last position control call [s]
	 * @param curr_pos the current 2D absolute position of the vehicle in [deg].
	 * @param ground_speed the 2D ground speed of the vehicle in [m/s].
	 * @param pos_sp_curr the current position setpoint.
	 */
	void controlAutoFigureEight(const float control_interval, const Vector2d &curr_pos, const Vector2f &ground_speed,
				    const position_setpoint_s &pos_sp_curr);

	void publishFigureEightStatus(const position_setpoint_s pos_sp);
#endif // CONFIG_FIGURE_OF_EIGHT

	// Update our local parameter cache.
	void parameters_update();

	// Update subscriptions
	void airspeed_poll();

	void manual_control_setpoint_poll();
	void vehicle_attitude_poll();
	void vehicle_attitude_setpoint_poll();
	void vehicle_command_poll();
	void vehicle_control_mode_poll();

	void wind_poll(const hrt_abstime now);

	void landing_status_publish();

	void publishLocalPositionSetpoint(const position_setpoint_s &current_waypoint);

	/**
	 * @brief Sets the landing abort status and publishes landing status.
	 *
	 * @param new_abort_status Either 0 (not aborted) or the singular bit >0 which triggered the abort
	 */
	void updateLandingAbortStatus(const uint8_t new_abort_status = position_controller_landing_status_s::NOT_ABORTED);

	/**
	 * @brief Checks if the automatic abort bitmask (from FW_LND_ABORT) contains the given abort criterion.
	 *
	 * @param automatic_abort_criteria_bitmask Bitmask containing all active abort criteria
	 * @param landing_abort_criterion The specifc criterion we are checking for
	 * @return true if the bitmask contains the criterion
	 */
	bool checkLandingAbortBitMask(const uint8_t automatic_abort_criteria_bitmask, uint8_t landing_abort_criterion);

	/**
	 * @brief Maps the manual control setpoint (pilot sticks) to height rate commands
	 *
	 * @return Manual height rate setpoint [m/s]
	 */
	float getManualHeightRateSetpoint();

	/**
	 * @brief Updates a state indicating whether a manual takeoff has been completed.
	 *
	 * Criteria include passing an airspeed threshold and not being in a landed state. VTOL airframes always pass.
	 */
	void updateManualTakeoffStatus();

	/**
	 * @brief Updates timing information for landed and in-air states.
	 *
	 * @param now Current system time [us]
	 */
	void update_in_air_states(const hrt_abstime now);

	/**
	 * @brief Moves the current position setpoint to a value far ahead of the current vehicle yaw when in  a VTOL
	 * transition.
	 *
	 * @param[in,out] current_sp Current position setpoint
	 */
	void move_position_setpoint_for_vtol_transition(position_setpoint_s &current_sp);

	/**
	 * @brief Changes the position setpoint type to achieve the desired behavior in some instances.
	 *
	 * @param pos_sp_curr Current position setpoint
	 * @return Adjusted position setpoint type
	 */
	uint8_t handle_setpoint_type(const position_setpoint_s &pos_sp_curr,
				     const position_setpoint_s &pos_sp_next);

	/* automatic control methods */

	/**
	 * @brief Automatic position control for waypoints, orbits, and velocity control
	 *
	 * @param control_interval Time since last position control call [s]
	 * @param curr_pos Current 2D local position vector of vehicle [m]
	 * @param ground_speed Local 2D ground speed of vehicle [m/s]
	 * @param pos_sp_prev previous position setpoint
	 * @param pos_sp_curr current position setpoint
	 * @param pos_sp_next next position setpoint
	 */
	void control_auto(const float control_interval, const Vector2d &curr_pos, const Vector2f &ground_speed,
			  const position_setpoint_s &pos_sp_prev, const position_setpoint_s &pos_sp_curr, const position_setpoint_s &pos_sp_next);

	/**
	 * @brief Controls altitude and airspeed for a fixed-bank loiter.
	 *
	 * Used as a failsafe mode after a lateral position estimate failure.
	 */
	void control_auto_fixed_bank_alt_hold();

	/**
	 * @brief Control airspeed with a fixed descent rate and roll angle.
	 *
	 * Used as a failsafe mode after a lateral position estimate failure.
	 */
	void control_auto_descend();

	/**
	 * @brief Vehicle control for position waypoints.
	 *
	 * @param control_interval Time since last position control call [s]
	 * @param curr_pos Current 2D local position vector of vehicle [m]
	 * @param ground_speed Local 2D ground speed of vehicle [m/s]
	 * @param pos_sp_prev previous position setpoint
	 * @param pos_sp_curr current position setpoint
	 */
	void control_auto_position(const float control_interval, const Vector2d &curr_pos, const Vector2f &ground_speed,
				   const position_setpoint_s &pos_sp_prev, const position_setpoint_s &pos_sp_curr);

	/**
	 * @brief Vehicle control for loiter waypoints.
	 *
	 * @param control_interval Time since last position control call [s]
	 * @param curr_pos Current 2D local position vector of vehicle [m]
	 * @param ground_speed Local 2D ground speed of vehicle [m/s]
	 * @param pos_sp_curr current position setpoint
	 * @param pos_sp_next next position setpoint
	 */
	void control_auto_loiter(const float control_interval, const Vector2d &curr_pos, const Vector2f &ground_speed,
				 const position_setpoint_s &pos_sp_curr, const position_setpoint_s &pos_sp_next);


	/**
	 * @brief Vehicle control for following a path.
	 *
	 * @param control_interval Time since last position control call [s]
	 * @param curr_pos Current 2D local position vector of vehicle [m]
	 * @param ground_speed Local 2D ground speed of vehicle [m/s]
	 * @param pos_sp_prev previous position setpoint
	 * @param pos_sp_curr current position setpoint
	 */
	void control_auto_path(const float control_interval, const Vector2d &curr_pos, const Vector2f &ground_speed,
			       const position_setpoint_s &pos_sp_curr);

	/**
	 * @brief Controls a desired airspeed, bearing, and height rate.
	 *
	 * @param control_interval Time since last position control call [s]
	 * @param curr_pos Current 2D local position vector of vehicle [m]
	 * @param ground_speed Local 2D ground speed of vehicle [m/s]
	 * @param pos_sp_curr current position setpoint
	 */
	void control_auto_velocity(const float control_interval, const Vector2d &curr_pos, const Vector2f &ground_speed,
				   const position_setpoint_s &pos_sp_curr);

	/**
	 * @brief Controls automatic takeoff.
	 *
	 * @param now Current system time [us]
	 * @param control_interval Time since last position control call [s]
	 * @param global_position Vechile global position [deg]
	 * @param ground_speed Local 2D ground speed of vehicle [m/s]
	 * @param pos_sp_curr current position setpoint
	 */
	void control_auto_takeoff(const hrt_abstime &now, const float control_interval, const Vector2d &global_position,
				  const Vector2f &ground_speed, const position_setpoint_s &pos_sp_curr);

	/**
	 * @brief Controls automatic takeoff without navigation.
	 *
	 * @param now Current system time [us]
	 * @param control_interval Time since last position control call [s]
	 * @param altitude_setpoint_amsl Altitude setpoint, AMSL [m]
	 */
	void control_auto_takeoff_no_nav(const hrt_abstime &now, const float control_interval,
					 const float altitude_setpoint_amsl);

	/**
	 * @brief Controls automatic landing with straight approach.
	 *
	 * To be used in Missions that contain a loiter down followed by a land waypoint.
	 *
	 * @param now Current system time [us]
	 * @param control_interval Time since last position control call [s]
	 * @param control_interval Time since the last position control update [s]
	 * @param ground_speed Local 2D ground speed of vehicle [m/s]
	 * @param pos_sp_prev previous position setpoint
	 * @param pos_sp_curr current position setpoint
	 */
	void control_auto_landing_straight(const hrt_abstime &now, const float control_interval, const Vector2f &ground_speed,
					   const position_setpoint_s &pos_sp_prev, const position_setpoint_s &pos_sp_curr);

	/**
	 * @brief Controls automatic landing with circular final appraoch.
	 *
	 * To be used outside of Mission landings. Vehicle will orbit down around the landing position setpoint until flaring.
	 *
	 * @param now Current system time [us]
	 * @param control_interval Time since last position control call [s]
	 * @param control_interval Time since the last position control update [s]
	 * @param ground_speed Local 2D ground speed of vehicle [m/s]
	 * @param pos_sp_curr current position setpoint
	 */
	void control_auto_landing_circular(const hrt_abstime &now, const float control_interval, const Vector2f &ground_speed,
					   const position_setpoint_s &pos_sp_curr);

	/* manual control methods */

	/**
	 * @brief Controls altitude and airspeed, user commands roll setpoint.
	 *
	 * @param control_interval Time since last position control call [s]
	 * @param curr_pos Current 2D local position vector of vehicle [m]
	 * @param ground_speed Local 2D ground speed of vehicle [m/s]
	 */
	void control_manual_altitude(const float control_interval, const Vector2d &curr_pos, const Vector2f &ground_speed);

	/**
	 * @brief Controls user commanded altitude, airspeed, and bearing.
	 *
	 * @param now Current system time [us]
	 * @param control_interval Time since last position control call [s]
	 * @param curr_pos Current 2D local position vector of vehicle [m]
	 * @param ground_speed Local 2D ground speed of vehicle [m/s]
	 */
	void control_manual_position(const hrt_abstime now, const float control_interval, const Vector2d &curr_pos,
				     const Vector2f &ground_speed);

	/**
	 * @brief Holds the initial heading during the course of a transition to hover. Used when there is no local
	 * position to do line following.
	 */
	void control_backtransition_heading_hold();

	/**
	 * @brief Controls flying towards a transition waypoint and then transitioning to MC mode.
	 *
	 * @param ground_speed Local 2D ground speed of vehicle [m/s]
	 * @param pos_sp_curr current position setpoint
	 */
	void control_backtransition_line_follow(const Vector2f &ground_speed,
						const position_setpoint_s &pos_sp_curr);

	float get_manual_airspeed_setpoint();

	/**
	 * @brief Advances and publishes the Phase 5 landing-session record.
	 *
	 * Runs every cycle in every mode, so the pre-Arm capture is taken from the actual estimate
	 * while disarmed and does not depend on the vehicle already being in a takeoff mode.
	 */
	void update_landing_session(const hrt_abstime now);

	// Phase 5 landing rollout. `update_phase5_rollout` evaluates the arbiter once per cycle and is
	// the only writer of `_phase5_rollout_verdict`; the landing controllers read that verdict and
	// never evaluate the policy themselves, so the disarm approval cannot be computed twice with two
	// different answers.
	void update_phase5_rollout(const hrt_abstime now);
	// Overwrite the wheel fields of a landing publish with the arbiter's decision. Returns without
	// touching anything when the arbiter is not the authority for this cycle, which is every cycle
	// before the vehicle is landed -- the stock landing publish is then byte for byte the pre-Phase 5
	// one. Nothing else in the message is modified: the nudge rate, the takeoff state and the whole
	// longitudinal path, including the native Landing throttle schedule, stay native.
	void apply_phase5_rollout_wheel_control(fixed_wing_runway_control_s &control) const;

	// The single writer of `fixed_wing_runway_control`, and the record of when it last wrote. Every
	// publish site in this module goes through it, so `_last_runway_control_publish_us` is the age of
	// the topic rather than of the cycle: a cycle that publishes nothing must leave the topic to age,
	// because that aging is what the wheel controller reads when it decides to clear its own cache.
	void publish_runway_control(const fixed_wing_runway_control_s &control);

	// The rollout publisher. `apply_phase5_rollout_wheel_control` can only reach the wheel from inside
	// a controller that already publishes `fixed_wing_runway_control`, and after the Navigator LAND
	// item completes no such controller runs: the setpoint becomes IDLE, `set_control_mode_current`
	// selects `FW_POSCTRL_MODE_AUTO`, and `control_auto()` publishes nothing. The topic then goes
	// stale, `FixedwingAttitudeControl` drops the cached setpoint and hands the wheel to the manual
	// yaw stick -- so the arbiter's release cycle and its native fallback never reach the actuator in
	// exactly the window they were written for.
	//
	// The plan requires that window to be covered: PRD step 5 (".omx/plans/prd-phase5-landing-heading.md")
	// -- "Keep the native rollout steering branch available even if Navigator advances/completes LAND
	// after landed=true" -- and its risk controls ("retain native steering across Mission
	// completion"), asserted by the test specification's "fallback+alarm persists after Mission
	// completion". This is that publisher, and it is the Phase 5 wiring PRD step 7 grants.
	//
	// It never adds a second writer to the topic: `Phase5Rollout::wheelPublishAllowed` refuses any
	// cycle on which a controller already published, and refuses the forced-`landed` takeoff ground
	// roll with it. With `P5R_EN` clear the verdict is never authoritative and this publishes nothing.
	void publish_phase5_rollout_wheel_control(const hrt_abstime now);
	Phase5Rollout::WheelPublisher phase5_rollout_wheel_publisher() const;

	// The bridge-ward half of the Phase 5 evidence path: it carries the flight identity, the heading
	// and its sample time, PX4's own `landing_eligible` answer, and the admission result of the last
	// message read. It runs on every cycle in every mode, so the bridge is told that post-landed
	// evidence is not yet formable rather than having to infer it from silence.
	//
	// The eligibility published here is `Phase5Evidence::landing_eligible`, and nothing else in the
	// tree may compute a second opinion about it: the bridge gates on this field, so a divergence
	// between what PX4 admits and what PX4 advertises would be a gate the bridge cannot see.
	void publish_phase5_landing_evidence_status(const hrt_abstime now);

	// The operator-facing half of the rollout arbitration: one arbitration decision per cycle, the
	// fields that decision produced, and the disarm approval.
	//
	// The publisher for the cycle is a *parameter* rather than a lookup, because the two run paths
	// call this at different points and only one of them has a publisher to name. The main path calls
	// it after the dispatch and after `publish_phase5_rollout_wheel_control()`, so
	// `phase5_rollout_wheel_publisher()` is this cycle's answer. The external-navigation path
	// dispatches no controller at all, so nothing publishes the wheel topic there and
	// `PUBLISHER_ELSEWHERE` -- a publisher that is not this arbiter's window -- is the honest value;
	// reading `_control_mode_current` on that path would report whatever the last internal cycle left
	// behind. The ownership published from this is `arbiterOwnsWheelContent`, never the verdict's own
	// `authoritative`, so the topic cannot claim a frame another controller wrote.
	void publish_phase5_rollout_status(const hrt_abstime now, Phase5Rollout::WheelPublisher publisher);
	bool phase5_rollout_manual_override() const;

	/**
	 * Read the wheel consumer's report back into the ownership ledger, and close what it closes.
	 *
	 * The consumer reports on the frame it already publishes, so this reads the newest one -- a report
	 * always describes a cycle that has already finished, never the one about to run. Two closures are
	 * possible: a receipt from the instance that held the wheel, and a rebuild proof when the instance
	 * that held it no longer exists. Both are the facility's to accept or refuse; this function only
	 * carries the frame to it, and the receipt is matched against a registration that is read on both
	 * sides of the match so that a registration which moved underneath it is seen to have moved.
	 */
	void settle_phase5_wheel_ledger(const hrt_abstime now);

	/**
	 * Raise the arbiter's alarms to the operator, once per episode, on the channel that reaches them.
	 *
	 * The verdict's `alarm` and `stop_evidence_alarm` fields state the two conditions, but the status
	 * topic that carries them is a log field: Commander reads four fields out of it and drops the
	 * rest, and nothing streams it to a ground station. A condition stated only there is a condition
	 * stated to nobody, so each axis also raises a critical event, which is what an operator actually
	 * sees. The events are edge-triggered because both conditions persist; the flags re-arm when the
	 * condition clears, so a second episode is reported rather than silenced by the first.
	 *
	 * Neither alarm changes a decision. In particular the stop-evidence alarm does not release the
	 * disarm deferral, because the fallback it would hand back to Commander disarms on the landing
	 * estimate alone and so would disarm an aircraft whose stop was never measured.
	 */
	void raise_phase5_rollout_alarms();

	/**
	 * Refresh the Phase 5 landing-plan subscription and answer whether the ground release is held.
	 *
	 * The decisions themselves are `Phase5LandingPlan::provenanceMatches()` and
	 * `Phase5LandingPlan::groundReleaseBlocked()`, so what this adds is the uORB plumbing, the
	 * identity of the current flight and the alarm; neither rule is restated here, and both are
	 * shared with the integration test rather than reimplemented beside it. Raises a rate-limited
	 * critical event on the transition into inhibition.
	 */
	bool phase5_ground_release_blocked(const hrt_abstime now);

	/**
	 * The Phase 5 ground-release handshake, as the boundary sees it: whether the release may be
	 * taken, asking Commander if it may not yet.
	 *
	 * Returns true once Commander has accepted this flight's request for this generation and the
	 * acceptance is still current. Until then it publishes the request (idempotently -- the same
	 * transaction for as long as the flight does not change) and returns false, so the caller holds.
	 *
	 * There is deliberately no true-by-timeout. What is being waited for is a takeoff, and what
	 * would be assumed by a timeout is a permission Commander never gave; a refusal or a silence
	 * keeps the release closed and raises an alarm the operator can act on. Raises a critical event
	 * on the edge into a refusal so a held takeoff is reported rather than looking like a hang.
	 */
	bool phase5_release_installed(const hrt_abstime now);

	void reset_takeoff_state();
	void reset_landing_state();

	/**
	 * @brief Decides which control mode to execute.
	 *
	 * May also change the position setpoint type depending on the desired behavior.
	 *
	 * @param now Current system time [us]
	 */
	void set_control_mode_current(const hrt_abstime &now);

	void publishOrbitStatus(const position_setpoint_s pos_sp);

	float getMaxRollAngleNearGround(const float altitude, const float terrain_altitude) const;

	/**
	 * @brief Calculates the touchdown position for landing with optional manual lateral adjustments.
	 *
	 * Manual inputs (from the remote) are used to command a rate at which the position moves and the integrated
	 * position is bounded. This is useful for manually adjusting the landing point in real time when map or GNSS
	 * errors cause an offset from the desired landing vector.
	 *
	 * @param control_interval Time since the last position control update [s]
	 * @param local_land_position Originally commanded local land position (NE) [m]
	 * @return (Nudged) Local touchdown position (NE) [m]
	 */
	Vector2f calculateTouchdownPosition(const float control_interval, const Vector2f &local_land_position);

	/**
	 * @brief Calculates the vector from landing approach entrance to touchdown point
	 *
	 * NOTE: calculateTouchdownPosition() MUST be called before this method
	 *
	 * @return Landing approach vector [m]
	 */
	Vector2f calculateLandingApproachVector() const;

	/**
	 * @brief Returns a terrain altitude estimate with consideration of altimeter measurements.
	 *
	 * @param now Current system time [us]
	 * @param land_point_altitude Altitude (AMSL) of the land point [m]
	 * @param abort_on_terrain_measurement_timeout Abort if distance to ground estimation doesn't get valid when we expect it to
	 * @param abort_on_terrain_timeout Abort if distance to ground estimation is invalid after being valid before
	 * @return Terrain altitude (AMSL) [m]
	 */
	float getLandingTerrainAltitudeEstimate(const hrt_abstime &now, const float land_point_altitude,
						const bool abort_on_terrain_measurement_timeout, const bool abort_on_terrain_timeout);

	/**
	 * @brief Initializes landing states
	 *
	 * @param now Current system time [us]
	 * @param pos_sp_prev Previous position setpoint
	 * @param land_point_alt Landing point altitude setpoint AMSL [m]
	 * @param local_position Local aircraft position (NE) [m]
	 * @param local_land_point Local land point (NE) [m]
	 */
	void initializeAutoLanding(const hrt_abstime &now, const position_setpoint_s &pos_sp_prev,
				   const float land_point_alt, const Vector2f &local_position, const Vector2f &local_land_point);

	/*
	 * Waypoint handling logic following closely to the ECL_L1_Pos_Controller
	 * method of the same name. Takes two waypoints, steering the vehicle to track
	 * the line segment between them.
	 *
	 * @param[in] start_waypoint Segment starting position in local coordinates. (N,E) [m]
	 * @param[in] end_waypoint Segment end position in local coordinates. (N,E) [m]
	 * @param[in] vehicle_pos Vehicle position in local coordinates. (N,E) [m]
	 * @param[in] ground_vel Vehicle ground velocity vector [m/s]
	 * @param[in] wind_vel Wind velocity vector [m/s]
	 */
	DirectionalGuidanceOutput navigateWaypoints(const matrix::Vector2f &start_waypoint,
			const matrix::Vector2f &end_waypoint,
			const matrix::Vector2f &vehicle_pos, const matrix::Vector2f &ground_vel,
			const matrix::Vector2f &wind_vel);

	/*
	 * Takes one waypoint and steers the vehicle towards this.
	 *
	 * NOTE: this *will lead to "flowering" behavior if no higher level state machine or
	 * switching condition changes the waypoint.
	 *
	 * @param[in] waypoint_pos Waypoint position in local coordinates. (N,E) [m]
	 * @param[in] vehicle_pos Vehicle position in local coordinates. (N,E) [m]
	 * @param[in] ground_vel Vehicle ground velocity vector [m/s]
	 * @param[in] wind_vel Wind velocity vector [m/s]
	 */
	DirectionalGuidanceOutput navigateWaypoint(const matrix::Vector2f &waypoint_pos, const matrix::Vector2f &vehicle_pos,
			const matrix::Vector2f &ground_vel, const matrix::Vector2f &wind_vel);

	/*
	 * Line (infinite) following logic. Two points on the line are used to define the
	 * line in 2D space (first to second point determines the direction). Determines the
	 * relevant parameters for evaluating the NPFG guidance law, then updates control setpoints.
	 *
	 * @param[in] point_on_line_1 Arbitrary first position on line in local coordinates. (N,E) [m]
	 * @param[in] point_on_line_2 Arbitrary second position on line in local coordinates. (N,E) [m]
	 * @param[in] vehicle_pos Vehicle position in local coordinates. (N,E) [m]
	 * @param[in] ground_vel Vehicle ground velocity vector [m/s]
	 * @param[in] wind_vel Wind velocity vector [m/s]
	 */
	DirectionalGuidanceOutput navigateLine(const Vector2f &point_on_line_1, const Vector2f &point_on_line_2,
					       const Vector2f &vehicle_pos,
					       const Vector2f &ground_vel, const Vector2f &wind_vel);

	/*
	 * Line (infinite) following logic. One point on the line and a line bearing are used to define
	 * the line in 2D space. Determines the relevant parameters for evaluating the NPFG guidance law,
	 * then updates control setpoints.
	 *
	 * @param[in] point_on_line Arbitrary position on line in local coordinates. (N,E) [m]
	 * @param[in] line_bearing Line bearing [rad] (from north)
	 * @param[in] vehicle_pos Vehicle position in local coordinates. (N,E) [m]
	 * @param[in] ground_vel Vehicle ground velocity vector [m/s]
	 * @param[in] wind_vel Wind velocity vector [m/s]
	 */
	DirectionalGuidanceOutput navigateLine(const Vector2f &point_on_line, const float line_bearing,
					       const Vector2f &vehicle_pos,
					       const Vector2f &ground_vel, const Vector2f &wind_vel);

	/*
	 * Loitering (unlimited) logic. Takes loiter center, radius, and direction and
	 * determines the relevant parameters for evaluating the NPFG guidance law,
	 * then updates control setpoints.
	 *
	 * @param[in] loiter_center The position of the center of the loiter circle [m]
	 * @param[in] vehicle_pos Vehicle position in local coordinates. (N,E) [m]
	 * @param[in] radius Loiter radius [m]
	 * @param[in] loiter_direction_counter_clockwise Specifies loiter direction
	 * @param[in] ground_vel Vehicle ground velocity vector [m/s]
	 * @param[in] wind_vel Wind velocity vector [m/s]
	 */
	DirectionalGuidanceOutput navigateLoiter(const matrix::Vector2f &loiter_center, const matrix::Vector2f &vehicle_pos,
			float radius, bool loiter_direction_counter_clockwise, const matrix::Vector2f &ground_vel,
			const matrix::Vector2f &wind_vel);

	/*
	 * Path following logic. Takes poisiton, path tangent, curvature and
	 * then updates control setpoints to follow a path setpoint.
	 *
	 * TODO: deprecate this function with a proper API to NPFG.
	 *
	 * @param[in] vehicle_pos vehicle_pos Vehicle position in local coordinates. (N,E) [m]
	 * @param[in] position_setpoint closest point on a path in local coordinates. (N,E) [m]
	 * @param[in] tangent_setpoint unit tangent vector of the path [m]
	 * @param[in] ground_vel Vehicle ground velocity vector [m/s]
	 * @param[in] wind_vel Wind velocity vector [m/s]
	 * @param[in] curvature of the path setpoint [1/m]
	 */
	DirectionalGuidanceOutput navigatePathTangent(const matrix::Vector2f &vehicle_pos,
			const matrix::Vector2f &position_setpoint,
			const matrix::Vector2f &tangent_setpoint,
			const matrix::Vector2f &ground_vel, const matrix::Vector2f &wind_vel, const float &curvature);

	/*
	 * Navigate on a fixed bearing.
	 *
	 * This only holds a certain (ground relative) direction and does not perform
	 * cross track correction. Helpful for semi-autonomous modes.
	 *
	 * @param[in] vehicle_pos vehicle_pos Vehicle position in local coordinates. (N,E) [m]
	 * @param[in] bearing Bearing angle [rad]
	 * @param[in] ground_vel Vehicle ground velocity vector [m/s]
	 * @param[in] wind_vel Wind velocity vector [m/s]
	 */
	DirectionalGuidanceOutput navigateBearing(const matrix::Vector2f &vehicle_pos, float bearing,
			const matrix::Vector2f &ground_vel,
			const matrix::Vector2f &wind_vel);

	void control_idle();
	void publish_lateral_guidance_status(const hrt_abstime now);

	float rollAngleToLateralAccel(float roll_body) const;

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::FW_R_LIM>) _param_fw_r_lim,

		(ParamFloat<px4::params::NPFG_PERIOD>) _param_npfg_period,
		(ParamFloat<px4::params::NPFG_DAMPING>) _param_npfg_damping,
		(ParamBool<px4::params::NPFG_LB_PERIOD>) _param_npfg_en_period_lb,
		(ParamBool<px4::params::NPFG_UB_PERIOD>) _param_npfg_en_period_ub,
		(ParamFloat<px4::params::NPFG_ROLL_TC>) _param_npfg_roll_time_const,
		(ParamFloat<px4::params::NPFG_SW_DST_MLT>) _param_npfg_switch_distance_multiplier,
		(ParamFloat<px4::params::NPFG_PERIOD_SF>) _param_npfg_period_safety_factor,

		(ParamFloat<px4::params::FW_LND_AIRSPD>) _param_fw_lnd_airspd,
		(ParamFloat<px4::params::FW_LND_ANG>) _param_fw_lnd_ang,
		(ParamFloat<px4::params::FW_LND_FL_PMAX>) _param_fw_lnd_fl_pmax,
		(ParamFloat<px4::params::FW_LND_FL_PMIN>) _param_fw_lnd_fl_pmin,
		(ParamFloat<px4::params::FW_LND_FLALT>) _param_fw_lnd_flalt,
		(ParamBool<px4::params::FW_LND_EARLYCFG>) _param_fw_lnd_earlycfg,
		(ParamInt<px4::params::FW_LND_USETER>) _param_fw_lnd_useter,

		(ParamFloat<px4::params::FW_P_LIM_MAX>) _param_fw_p_lim_max,
		(ParamFloat<px4::params::FW_P_LIM_MIN>) _param_fw_p_lim_min,
		(ParamFloat<px4::params::FW_T_CLMB_R_SP>) _param_climbrate_target,
		(ParamFloat<px4::params::FW_T_SINK_R_SP>) _param_sinkrate_target,
		(ParamFloat<px4::params::FW_THR_IDLE>) _param_fw_thr_idle,
		(ParamFloat<px4::params::FW_THR_MAX>) _param_fw_thr_max,
		(ParamFloat<px4::params::FW_THR_MIN>) _param_fw_thr_min,
		(ParamFloat<px4::params::FW_FLAPS_LND_SCL>) _param_fw_flaps_lnd_scl,
		(ParamFloat<px4::params::FW_FLAPS_TO_SCL>) _param_fw_flaps_to_scl,
		(ParamFloat<px4::params::FW_SPOILERS_LND>) _param_fw_spoilers_lnd,
		(ParamInt<px4::params::FW_POS_STK_CONF>) _param_fw_pos_stk_conf,
		(ParamInt<px4::params::FW_GPSF_LT>) _param_nav_gpsf_lt,
		(ParamFloat<px4::params::FW_GPSF_R>) _param_nav_gpsf_r,
		(ParamFloat<px4::params::FW_T_SPDWEIGHT>) _param_t_spdweight,

		// Launch detection parameters
		(ParamBool<px4::params::FW_LAUN_DETCN_ON>) _param_fw_laun_detcn_on,
		(ParamFloat<px4::params::FW_LAUN_CS_LK_DY>) _param_fw_laun_cs_lk_dy,

		// external parameters
		(ParamBool<px4::params::FW_USE_AIRSPD>) _param_fw_use_airspd,
		(ParamFloat<px4::params::NAV_LOITER_RAD>) _param_nav_loiter_rad,
		(ParamFloat<px4::params::FW_TKO_PITCH_MIN>) _takeoff_pitch_min,
		(ParamFloat<px4::params::NAV_FW_ALT_RAD>) _param_nav_fw_alt_rad,
		(ParamFloat<px4::params::FW_WING_SPAN>) _param_fw_wing_span,
		(ParamFloat<px4::params::FW_WING_HEIGHT>) _param_fw_wing_height,
		(ParamBool<px4::params::RWTO_NUDGE>) _param_rwto_nudge,
		(ParamBool<px4::params::P5G_EN>) _param_p5g_en,
		(ParamBool<px4::params::P5R_EN>) _param_p5r_en,
		(ParamBool<px4::params::P5R_LINE_EN>) _param_p5r_line_en,
		(ParamFloat<px4::params::P5R_LINE_T>) _param_p5r_line_t,
		(ParamFloat<px4::params::P5R_LINE_ANG>) _param_p5r_line_ang,
		(ParamFloat<px4::params::P5R_STOP_SPD>) _param_p5r_stop_spd,
		(ParamFloat<px4::params::P5R_STOP_DWELL>) _param_p5r_stop_dwell,
		(ParamBool<px4::params::G3_ALIGN_EN>) _param_g3_align_en,
		(ParamFloat<px4::params::G3_ALIGN_THR>) _param_g3_align_thr,
		(ParamFloat<px4::params::P3A_TOL>) _param_g3_align_tol,
		(ParamFloat<px4::params::P3A_STB>) _param_g3_align_stb,
		(ParamFloat<px4::params::P3A_GSPD>) _param_g3_align_gspd,
		(ParamBool<px4::params::FW_W_EN>) _param_fw_w_en,
		(ParamFloat<px4::params::FW_LND_FL_TIME>) _param_fw_lnd_fl_time,
		(ParamFloat<px4::params::FW_LND_FL_SINK>) _param_fw_lnd_fl_sink,
		(ParamFloat<px4::params::FW_LND_TD_TIME>) _param_fw_lnd_td_time,
		(ParamFloat<px4::params::FW_LND_TD_OFF>) _param_fw_lnd_td_off,
		(ParamInt<px4::params::FW_LND_NUDGE>) _param_fw_lnd_nudge,
		(ParamInt<px4::params::FW_LND_ABORT>) _param_fw_lnd_abort,
		(ParamFloat<px4::params::FW_TKO_AIRSPD>) _param_fw_tko_airspd,
		(ParamFloat<px4::params::RWTO_PSP>) _param_rwto_psp,
		(ParamFloat<px4::params::FW_AIRSPD_MAX>) _param_fw_airspd_max,
		(ParamFloat<px4::params::FW_AIRSPD_MIN>) _param_fw_airspd_min,
		(ParamFloat<px4::params::FW_AIRSPD_TRIM>) _param_fw_airspd_trim,
		(ParamFloat<px4::params::FW_T_CLMB_MAX>) _param_fw_t_clmb_max
	)
};

#endif // FIXEDWINGMODEMANAGER_HPP_
