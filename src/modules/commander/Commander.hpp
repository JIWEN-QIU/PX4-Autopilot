/****************************************************************************
 *
 *   Copyright (c) 2017-2023 PX4 Development Team. All rights reserved.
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

#pragma once

/*   Helper classes  */
#include "failsafe/failsafe.h"
#include "failure_detector/FailureDetector.hpp"
#include "HealthAndArmingChecks/HealthAndArmingChecks.hpp"
#include "HomePosition.hpp"
#include "ModeManagement.hpp"
#include "MulticopterThrowLaunch/MulticopterThrowLaunch.hpp"
#include "Safety.hpp"
#include "UserModeIntention.hpp"
#include "worker_thread.hpp"

#include <lib/hysteresis/hysteresis.h>
#include <lib/mathlib/mathlib.h>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>

// publications
#include <uORB/Publication.hpp>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/actuator_test.h>
#include <uORB/topics/vehicle_command_ack.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_status.h>

// Commander's accepted Phase 5 session and what it does to the landing auto-disarm. Header-only and
// free of PX4 headers, so what the auto-disarm decides is executed by a suite on the host rather
// than only read out of this file.
#include "Phase5DisarmAcceptance.h"

// subscriptions
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/SubscriptionMultiArray.hpp>
#include <uORB/topics/action_request.h>
#include <uORB/topics/airspeed.h>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/cpuload.h>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/iridiumsbd_status.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/mission_result.h>
#include <uORB/topics/offboard_control_mode.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/ground_alignment_status.h>
#include <uORB/topics/phase5_disarm_decision.h>
#include <uORB/topics/phase5_disarm_handshake_ack.h>
#include <uORB/topics/phase5_disarm_handshake_request.h>
#include <uORB/topics/phase5_landing_target.h>
#include <uORB/topics/phase5_rollout_status.h>
#include <uORB/topics/phase5_session_record.h>
#include <uORB/topics/power_button_state.h>
#include <uORB/topics/rtl_time_estimate.h>
#include <uORB/topics/sensor_gps.h>
#include <uORB/topics/system_power.h>
#include <uORB/topics/telemetry_status.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vtol_vehicle_status.h>

using math::constrain;
using systemlib::Hysteresis;

typedef enum {
	TRANSITION_DENIED = -1,
	TRANSITION_NOT_CHANGED = 0,
	TRANSITION_CHANGED
} transition_result_t;

using arm_disarm_reason_t = events::px4::enums::arm_disarm_reason_t;

using namespace time_literals;

class Commander : public ModuleBase, public ModuleParams
{
public:
	static Descriptor desc;

	Commander();
	~Commander();

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int run_trampoline(int argc, char *argv[]);

	/** @see ModuleBase */
	static Commander *instantiate(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	/** @see ModuleBase::run() */
	void run() override;

	/** @see ModuleBase::print_status() */
	int print_status() override;

	void enable_hil();

private:
	bool isArmed() const { return (_vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED); }
	static ModeChangeSource getSourceFromCommand(const vehicle_command_s &cmd);

	void answer_command(const vehicle_command_s &cmd, uint8_t result);

	transition_result_t arm(arm_disarm_reason_t calling_reason, bool run_preflight_checks = true);

	transition_result_t disarm(arm_disarm_reason_t calling_reason, bool forced = false);

	void battery_status_check();

	void control_status_leds(bool changed, const uint8_t battery_warning);

	/**
	 * Checks the status of all available data links and handles switching between different system telemetry states.
	 */
	void dataLinkCheck();

	void manualControlCheck();

	void offboardControlCheck();

	/**
	 * @brief Handle incoming vehicle command relavant to Commander
	 *
	 * It ignores irrelevant vehicle commands defined inside the switch case statement
	 * in the function.
	 *
	 * @param cmd 		Vehicle command to handle
	 */
	bool handle_command(const vehicle_command_s &cmd);

	unsigned handleCommandActuatorTest(const vehicle_command_s &cmd);

	void executeActionRequest(const action_request_s &action_request);

	void printRejectMode(uint8_t nav_state);

	void updateControlMode();

	void send_parachute_command();

	void checkForMissionUpdate();

	void handlePowerButtonState();

	void systemPowerUpdate();

	void landDetectorUpdate();

	void safetyButtonUpdate();

	bool isThrowLaunchInProgress() const;

	void throwLaunchUpdate();

	void vtolStatusUpdate();

	void updateTunes();

	void checkWorkerThread();

	bool getPrearmState() const;

	void handleAutoDisarm();

	// The Phase 5 accepted session and everything Commander does with it. One entry point, called
	// from `handleAutoDisarm()`, because the admission, the supervision and the approval are one
	// decision about one flight and splitting them across call sites is how they come to disagree.
	//
	// Returns the cycle's verdict, which the auto-disarm uses as: suppress the landing dwell, and let
	// the disarm act only on an approval. The decision itself is `Phase5DisarmAcceptance::evaluate`,
	// which is executed on the host rather than only read; what is here is the uORB plumbing.
	px4::Phase5DisarmAcceptance::Verdict phase5_update_acceptance(const hrt_abstime now);

	// Answer the ground-release request on the topic, so a boundary waiting for it can take the
	// release. A refusal is published rather than left as silence: "Commander said no" and "Commander
	// is not running" are the same empty topic and two different problems for the operator.
	void publish_phase5_handshake_ack(uint64_t transaction_id, uint8_t refusal, bool accepted,
					  const runwaytakeoff::Phase5DisarmHandshake::Identity &identity,
					  uint64_t armed_generation, const hrt_abstime now);

	// Publish Commander's own record of the landing auto-disarm: the hold and the binding it is held
	// under, and -- separately -- whether the disarm was actually performed and on what reason.
	//
	// The two are one topic because they are one decision seen at two moments, and they are separate
	// *fields* because the rollout's `disarm_ready` is a request and this is the act. Nothing here is
	// read back off `phase5_rollout_status`: the identity, the transaction and the generation are the
	// ones Commander admitted, and the disarm fields are latched where the disarm is performed.
	void publish_phase5_disarm_decision(const px4::Phase5DisarmAcceptance::Verdict &verdict,
					    const hrt_abstime now);

	// Record that the Phase 5 approval was acted on, at the call site that acts on it. Latched for the
	// session rather than pulsed, because the disarm ends the session that would otherwise report it.
	void note_phase5_disarm_performed(arm_disarm_reason_t reason, const hrt_abstime now);

	// Whether a provably active Phase 3 alignment may hold the preflight inaction timer open, and the
	// record of it. Kept apart from everything Phase 5: this answers a preflight question, on
	// preflight evidence, and it neither suppresses a landing disarm nor extends anything unboundedly
	// -- the ordinary timer runs down from the last cycle the evidence was valid.
	bool phase3_alignment_active(const hrt_abstime now);

	bool handleModeIntentionAndFailsafe();

	void updateParameters();

	void checkAndInformReadyForTakeoff();

	void handleCommandsFromModeExecutors();

	void modeManagementUpdate();

	static void onFailsafeNotifyUserTrampoline(void *arg);
	void onFailsafeNotifyUser();

	enum class PrearmedMode {
		DISABLED = 0,
		SAFETY_BUTTON = 1,
		ALWAYS = 2
	};

	enum class RcOverrideBits : int32_t {
		AUTO_MODE_BIT = (1 << 0),
		OFFBOARD_MODE_BIT = (1 << 1),
	};

	/* Decouple update interval and hysteresis counters, all depends on intervals */
	static constexpr uint64_t COMMANDER_MONITORING_INTERVAL{10_ms};

	vehicle_status_s        _vehicle_status{};

	Failsafe		_failsafe_instance{this};
	FailsafeBase		&_failsafe{_failsafe_instance};
	FailureDetector		_failure_detector{this};
	HealthAndArmingChecks	_health_and_arming_checks{this, _vehicle_status};
	MulticopterThrowLaunch  _multicopter_throw_launch{this};
	Safety			_safety{};
	WorkerThread 		_worker_thread{};
	ModeManagement  	_mode_management{
#ifndef CONSTRAINED_FLASH
		_health_and_arming_checks.externalChecks()
#endif
	};
	UserModeIntention _user_mode_intention {_vehicle_status, _health_and_arming_checks, &_mode_management};

	const failsafe_flags_s &_failsafe_flags{_health_and_arming_checks.failsafeFlags()};
	HomePosition 		_home_position{_failsafe_flags};
	config_overrides_s   _config_overrides{};


	Hysteresis _auto_disarm_landed{false};
	Hysteresis _auto_disarm_killed{false};

	// Commander's own count of arm cycles. Bumped on every transition into the armed state, so it is
	// strictly increasing within a boot and restarts with the process. It exists because the Phase 5
	// accepted session has to be bound to something the *publisher cannot assert*: the session's own
	// identity is published by the mode manager, so binding to it alone would let a message carrying
	// a fresh session id claim a flight that has since been rearmed. This counter is Commander's, and
	// the arm edge that moves it is Commander's own.
	uint64_t _armed_generation{0};

	// When that arm cycle began, on the hrt clock, or zero before the first one and zero again once
	// the cycle ends. The generation says *which* arm cycle, and this says *when* -- which is what
	// refuses a release request replayed from an earlier cycle whose identity and geometry both still
	// match, the one replay the generation cannot see. Set at the same edge the counter moves, and
	// cleared at the disarm edge the counter deliberately survives.
	//
	// It is maintained as a copy of `_vehicle_status.armed_time` and never as an independent reading of
	// the clock, which is what lets it be *checked* rather than believed: the Phase 5 release boundary
	// holds an installation against this moment, and it can only do that because it reads the very same
	// value for itself off `vehicle_status`. Two calls to the clock would be two numbers for one arm
	// cycle, and the boundary would hold every takeoff waiting for them to agree.
	hrt_abstime _phase5_arm_edge_us{0};

	// The accepted Phase 5 session, and the record of how it is going. `state` here is the whole of
	// what Commander knows about the session; nothing else in this file caches a Phase 5 fact.
	px4::Phase5DisarmAcceptance::Record _phase5_acceptance{};
	// The alarm edge, and the last reason reported, so the operator hears about a state change once
	// rather than every cycle.
	bool _phase5_acceptance_alarm_sent{false};
	uint8_t _phase5_acceptance_last_state{px4::Phase5DisarmAcceptance::STATE_NOT_ACCEPTED};
	uint8_t _phase5_acceptance_last_clear{px4::Phase5DisarmAcceptance::CLEAR_NONE};

	// The last disarm Commander performed on the Phase 5 approval, latched for the session it ends.
	//
	// The latch is the whole reason these are not simply read back off `vehicle_status` at publish
	// time: the approval is consumed in the branch that disarms, and the disarm immediately ends the
	// armed session, so by the next cycle the acceptance state has moved on and `latest_disarming_reason`
	// no longer distinguishes a stop-verified Phase 5 disarm from any other landing disarm. Recording it
	// where it happens is what makes the two tellable apart after the fact. `_phase5_disarm_transition`
	// names the path rather than the reason, because `ARM_DISARM_REASON_LANDING` is also what the stock
	// `COM_DISARM_LAND` path writes and the reason alone cannot separate them.
	bool _phase5_disarm_performed{false};
	hrt_abstime _phase5_disarm_performed_us{0};
	uint8_t _phase5_disarm_reason{0};
	uint8_t _phase5_disarm_transition{phase5_disarm_decision_s::TRANSITION_NONE};
	// Which path the *next* disarm should be attributed to. Set on the last line before the Phase 5
	// approval's own `disarm()` call and consumed by `disarm()` once it has actually changed the
	// arming state, so a request that is refused as "not landed" records nothing. Attributed at the
	// call rather than inferred from the reason afterwards, because `ARM_DISARM_REASON_LANDING` is
	// also what the stock `COM_DISARM_LAND` path passes and the two would be indistinguishable.
	uint8_t _phase5_disarm_pending_transition{phase5_disarm_decision_s::TRANSITION_NATIVE};

	// The landing-geometry verdict as this side last saw it, kept between cycles for the same reason
	// the release gate keeps its own: the topic is published on change rather than continuously, so
	// the cached sample stands until the next publication and the identity of the flight it was
	// derived for has to travel with it. `_phase5_geometry_seen_us` is *this* side's receipt time,
	// not the publisher's stamp, so a publisher that stopped stops looking fresh.
	//
	// `_phase5_geometry_source_us` is the publisher's own stamp, kept *beside* the receipt time rather
	// than instead of it. The two bound different things: the receipt time catches a publisher that
	// stopped, and the source stamp catches a verdict derived before the flight it is being rested on
	// began -- which a subscriber that started reading late, or a cached verdict handed back after a
	// rearm, would otherwise pass on the strength of when this side read it.
	//
	// The protocol version is cached with the fields rather than re-read per decision, and it is what
	// makes every field above readable by name: a verdict is a set of values whose meaning is fixed by
	// the version it was published under, so a version this build does not know has to be refused
	// before any of the rest is used, not after.
	bool _phase5_geometry_valid{false};
	uint16_t _phase5_geometry_protocol_version{0};
	runwaytakeoff::Phase5DisarmHandshake::Identity _phase5_geometry_identity{};
	hrt_abstime _phase5_geometry_seen_us{0};
	hrt_abstime _phase5_geometry_source_us{0};

	// How current a Phase 3 alignment status has to be for it to prove the alignment is running. The
	// status is published every mode-manager cycle, so this is a publisher-stopped bound rather than
	// a rate bound, exactly like the Phase 5 status bound it mirrors.
	static constexpr hrt_abstime kPhase3ActivityMaxAgeUs = 500'000;

	// How long an alignment's accepted request may stand without a newer one being accepted before the
	// proof stops. A live alignment cannot stall this long: it expires its own request after at most
	// `GroundAlignment::kMaxTtlUs` (2 s) and leaves `ACTIVE` when it does, so an `ACTIVE` status whose
	// sequence has not moved for longer than that is a publisher repeating a frame rather than an
	// alignment running. The margin above the alignment's own bound is there so a slow re-request
	// cannot be mistaken for a stall.
	static constexpr hrt_abstime kPhase3ProgressMaxAgeUs = 2'500'000;

	// The Phase 3 preflight-activity proof. `_phase3_alignment_last_active_us` is the last cycle the
	// alignment was provably running; the preflight timer is restarted from it and runs down
	// ordinarily once the proof stops. `_phase3_alignment_session` is the identity the proof is bound
	// to and `_phase3_alignment_generation` is the arm cycle it belongs to, so neither an alignment
	// from a previous arm nor one from a previous boot can keep the current one's timer open --
	// and, in the other direction, so a legitimate alignment on a new arm cycle is not refused by a
	// latch the flight before it left behind. `_phase3_alignment_sequence` is the progress watermark:
	// the alignment's own accepted-request counter, with the last cycle it moved.
	uint64_t _phase3_alignment_last_active_us{0};
	uint64_t _phase3_alignment_boot_nonce{0};
	uint64_t _phase3_alignment_session{0};
	uint64_t _phase3_alignment_generation{0};
	uint64_t _phase3_alignment_sequence{0};
	uint64_t _phase3_alignment_sequence_us{0};
	bool _phase3_alignment_ever_active{false};

	hrt_abstime _datalink_last_heartbeat_open_drone_id_system{0};
	hrt_abstime _datalink_last_heartbeat_gcs{0};
	hrt_abstime _datalink_last_heartbeat_onboard_controller{0};
	hrt_abstime _datalink_last_heartbeat_parachute_system{0};
	hrt_abstime _datalink_last_heartbeat_traffic_avoidance_system{0};

	hrt_abstime _last_print_mode_reject_time{0};	///< To remember when last notification was sent

	hrt_abstime _high_latency_datalink_timestamp{0};
	hrt_abstime _high_latency_datalink_lost{0};
	hrt_abstime _high_latency_datalink_regained{0};

	hrt_abstime _boot_timestamp{0};
	hrt_abstime _last_disarmed_timestamp{0};
	hrt_abstime _overload_start{0};		///< time when CPU overload started

#if !defined(CONFIG_ARCH_LEDS) && defined(BOARD_HAS_CONTROL_STATUS_LEDS)
	hrt_abstime _led_armed_state_toggle {0};
#endif
	hrt_abstime _led_overload_toggle {0};

	hrt_abstime _last_health_and_arming_check{0};

	uint8_t		_battery_warning{battery_status_s::WARNING_NONE};

	bool _failsafe_user_override_request{false}; ///< override request due to stick movements

	bool _open_drone_id_system_lost{true};
	bool _onboard_controller_lost{false};
	bool _parachute_system_lost{true};
	bool _traffic_avoidance_system_lost{true};

	bool _last_overload{false};
	bool _mode_switch_mapped{false};

	bool _is_throttle_above_center{false};
	bool _is_throttle_low{false};

	bool _arm_tune_played{false};
	bool _have_taken_off_since_arming{false};
	bool _status_changed{true};
	bool _mission_in_progress{false};

	vehicle_land_detected_s	_vehicle_land_detected{};

	// commander publications
	actuator_armed_s        _actuator_armed{};
	vehicle_control_mode_s  _vehicle_control_mode{};
	vtol_vehicle_status_s	_vtol_vehicle_status{};

	// Subscriptions
	uORB::Subscription					_action_request_sub{ORB_ID(action_request)};
	uORB::Subscription					_cpuload_sub{ORB_ID(cpuload)};
	uORB::Subscription					_iridiumsbd_status_sub{ORB_ID(iridiumsbd_status)};
	uORB::Subscription					_manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};
	uORB::Subscription					_system_power_sub{ORB_ID(system_power)};
	uORB::Subscription					_vehicle_command_sub{ORB_ID(vehicle_command)};
	uORB::Subscription					_vehicle_command_mode_executor_sub{ORB_ID(vehicle_command_mode_executor)};
	uORB::Subscription					_vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription					_vtol_vehicle_status_sub{ORB_ID(vtol_vehicle_status)};
	// Phase 5 landing-rollout arbitration. Read-only: it says whether a Phase 5 session is asking
	// for the landing auto-disarm to be held until its own stop verification has run out. Commander
	// owns the disarm either way; this only scopes the dwell.
	uORB::Subscription					_phase5_rollout_status_sub{ORB_ID(phase5_rollout_status)};
	// The landing session's own record. Read for the one thing the rollout status cannot say before
	// takeoff -- that the session has closed rather than merely not latched -- so that an accepted
	// session which is abandoned on the ground can release the landing auto-disarm instead of holding
	// it through the takeoff that never happened. Read-only, like the rest: Commander owns the disarm.
	uORB::Subscription					_phase5_session_record_sub{ORB_ID(phase5_session_record)};
	// The Phase 5 ground-release handshake. The request is Commander's only way into an accepted
	// session, and the landing target is read here rather than believed from the request: the side
	// that installs the suppression is the side that checks the geometry, and a message that vouched
	// for its own evidence would be evidence of nothing.
	uORB::Subscription					_phase5_disarm_handshake_request_sub{ORB_ID(phase5_disarm_handshake_request)};
	uORB::Subscription					_phase5_landing_target_sub{ORB_ID(phase5_landing_target)};
	// Phase 3 alignment activity, for the preflight inaction timer only. Deliberately a different
	// topic from anything Phase 5 uses: the preflight policy and the landing policy are separate
	// behaviours, and a fix to one must not be able to reach the other through a shared message.
	uORB::Subscription					_ground_alignment_status_sub{ORB_ID(ground_alignment_status)};

	uORB::SubscriptionInterval				_parameter_update_sub{ORB_ID(parameter_update), 1_s};

	uORB::SubscriptionMultiArray<telemetry_status_s>	_telemetry_status_subs{ORB_ID::telemetry_status};

#if defined(BOARD_HAS_POWER_CONTROL)
	uORB::Subscription					_power_button_state_sub {ORB_ID(power_button_state)};
#endif // BOARD_HAS_POWER_CONTROL

	uORB::SubscriptionData<mission_result_s>		_mission_result_sub{ORB_ID(mission_result)};
	uORB::SubscriptionData<offboard_control_mode_s>		_offboard_control_mode_sub{ORB_ID(offboard_control_mode)};

	// Publications
	uORB::Publication<actuator_armed_s>			_actuator_armed_pub{ORB_ID(actuator_armed)};
	uORB::Publication<actuator_test_s>			_actuator_test_pub{ORB_ID(actuator_test)};
	uORB::Publication<vehicle_command_ack_s>		_vehicle_command_ack_pub{ORB_ID(vehicle_command_ack)};
	uORB::Publication<vehicle_command_s>			_vehicle_command_pub{ORB_ID(vehicle_command)};
	uORB::Publication<vehicle_control_mode_s>		_vehicle_control_mode_pub{ORB_ID(vehicle_control_mode)};
	uORB::Publication<vehicle_status_s>			_vehicle_status_pub{ORB_ID(vehicle_status)};
	uORB::Publication<phase5_disarm_handshake_ack_s>	_phase5_disarm_handshake_ack_pub{ORB_ID(phase5_disarm_handshake_ack)};
	uORB::Publication<phase5_disarm_decision_s>		_phase5_disarm_decision_pub{ORB_ID(phase5_disarm_decision)};

	orb_advert_t _mavlink_log_pub{nullptr};

	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t _preflight_check_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": preflight check")};

	// optional parameters
	param_t _param_mav_type{PARAM_INVALID};
	param_t _param_rc_map_fltmode{PARAM_INVALID};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::COM_DISARM_LAND>)  _param_com_disarm_land,
		(ParamFloat<px4::params::COM_DISARM_PRFLT>) _param_com_disarm_prflt,
		(ParamBool<px4::params::COM_DISARM_MAN>)    _param_com_disarm_man,
		(ParamInt<px4::params::COM_DL_LOSS_T>)      _param_com_dl_loss_t,
		(ParamInt<px4::params::COM_HLDL_LOSS_T>)    _param_com_hldl_loss_t,
		(ParamInt<px4::params::COM_HLDL_REG_T>)     _param_com_hldl_reg_t,
		(ParamBool<px4::params::COM_HOME_EN>)       _param_com_home_en,
		(ParamBool<px4::params::COM_HOME_IN_AIR>)   _param_com_home_in_air,
		(ParamBool<px4::params::COM_FORCE_SAFETY>)  _param_com_force_safety,
		(ParamBool<px4::params::COM_MOT_TEST_EN>)   _param_com_mot_test_en,
		(ParamFloat<px4::params::COM_OBC_LOSS_T>)   _param_com_obc_loss_t,
		(ParamInt<px4::params::COM_PREARM_MODE>)    _param_com_prearm_mode,
		(ParamInt<px4::params::COM_RC_OVERRIDE>)    _param_com_rc_override,
		(ParamFloat<px4::params::COM_SPOOLUP_TIME>) _param_com_spoolup_time,
		(ParamInt<px4::params::COM_FLIGHT_UUID>)    _param_com_flight_uuid,
		(ParamInt<px4::params::COM_TAKEOFF_ACT>)    _param_com_takeoff_act,
		(ParamFloat<px4::params::COM_CPU_MAX>)      _param_com_cpu_max
	)
};
