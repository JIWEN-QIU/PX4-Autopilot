/****************************************************************************
 *
 *   Copyright (c) 2013-2023 PX4 Development Team. All rights reserved.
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

#include "FixedwingAttitudeControl.hpp"

using namespace time_literals;
using namespace matrix;

using math::constrain;
using math::radians;

ModuleBase::Descriptor FixedwingAttitudeControl::desc{task_spawn, custom_command, print_usage};

FixedwingAttitudeControl::FixedwingAttitudeControl(bool vtol) :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers),
	_attitude_sp_pub(vtol ? ORB_ID(fw_virtual_attitude_setpoint) : ORB_ID(vehicle_attitude_setpoint)),
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": cycle"))
{
	/* fetch initial parameter values */
	parameters_update();
	_landing_gear_wheel_pub.advertise();
	_attitude_sp_pub.advertise();

	// The facility is reached for, not registered with, here: the instance is taken and the grant asked
	// for on the first cycle this object actually runs. See `settle_phase5_registration` for why the
	// constructor is the wrong place for either -- in short, because it runs before `init()` can fail,
	// and because a registration written from it would be a second writer inside the ledger on a thread
	// the ledger's confinement does not cover.
	_phase5_registry = &runwaytakeoff::phase5WheelConsumerRegistry();
}

FixedwingAttitudeControl::~FixedwingAttitudeControl()
{
	// Only an object that actually took an instance gives one back. The ordinary exit retires from the
	// cycle that stopped running, inside the confinement the ledger relies on, and leaves nothing here to
	// do; this is the backstop for a deletion that happens on any other thread -- where a retirement
	// would be a ledger write from a second writer, and a registration that was never taken has nothing
	// to retire anyway.
	if (_phase5_registry != nullptr && _phase5_registration_settled && !_phase5_retired) {
		_phase5_registry->retireConsumer(hrt_absolute_time());
		_phase5_retired = true;
	}

	_phase5_registry = nullptr;

	perf_free(_loop_perf);
}

bool
FixedwingAttitudeControl::init()
{
	if (!_att_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		// Nothing is revoked: the registration is taken on the first cycle this object runs, and an
		// object whose callbacks never registered never runs one. A consumer that will never be granted
		// the wheel is not a consumer that has to give it back.
		return false;
	}

	// Nothing is registered here either, and for the reason the failure path above no longer revokes:
	// there is nothing to revoke until this object is running, and this object is running only after
	// this function returns `true` and the work item is scheduled. The lifecycle is the first `Run()`.
	return true;
}

void
FixedwingAttitudeControl::settle_phase5_registration()
{
	// Called once, from the first `Run()`. The guard is what makes that a property of the object rather
	// than of the call site: nothing that runs later can take a second instance, grant a second time,
	// clear a second time, or save a second rebuild proof over the first.
	if (_phase5_registration_settled || _phase5_registry == nullptr) {
		return;
	}

	_phase5_registration_settled = true;

	// **Why this is the first `Run()` and not the constructor.** The instance is taken here because the
	// constructor runs before `init()`, and an object whose callback registration then fails is an object
	// that never runs a cycle -- a grantable consumer that is not running is exactly the state a heading
	// would be reserved into and never acted on, and the ledger would be describing a consumer that does
	// not exist. `init()` is not the place either, for the same reason in the other direction: it returns
	// before the object is running, and it can be reached again by nothing that guarantees the grant
	// lands between the two. The first cycle of `Run()` is the earliest moment the object is known to be
	// running, and it is still strictly before any heading can be reserved *for* it, because the
	// reservation side reads back this module's own publications.
	//
	// It is also on `wq:nav_and_controllers`, which is the queue the manager's cycles run on, so the
	// registration is written by the same thread that writes every other field of the ledger. That is
	// the whole of the synchronisation -- see the registry's note on confinement.
	const uint64_t now = hrt_absolute_time();
	_phase5_registry->beginConsumer(now);

	// The clear is conditional on the facility's own record, not on this object's belief about itself.
	// `residueMarked()` is the ledger saying that a heading was reserved in this process and no closure
	// has been recorded since -- so there is a wheel state that may still be live and this object's
	// Phase 5 state is what has to be reset out of it. With no such record there is nothing to repair,
	// and clearing anyway would be this object reaching into controller state that no Phase 5 ownership
	// ever touched -- which is the one thing the plan's boundary forbids it from doing.
	//
	// The reason is the boundary and not the controller's contents. A `WheelController` the class has
	// not run yet holds no declared starting values -- its three state fields are indeterminate -- so
	// this is not the claim that a fresh controller is already neutral. It is the claim that a fresh
	// controller's state is Phase 3's to allocate and this object has no Phase 5 business writing it.
	if (_phase5_registry->residueMarked()) {
		// Made explicitly, and before the registration is granted, because it is the act a rebuild has
		// to be able to point at: the closure a rebuilt consumer offers in place of an acknowledgement
		// is "the old object stopped, and this one starts from nothing".
		clear_phase5_owned_wheel();
	}

	if (!_phase5_registry->consumerInitialised(now)) {
		// Registered, but the facility will not grant this object the wheel. Reported, not repaired:
		// the reason is on the ledger and reaches the status topic, and the remedy is an operator's.
		// Landing still runs -- only Phase 5 visual steering is refused -- so this is not a reason to
		// fail the module and leave the aircraft without an attitude controller.
		PX4_ERR("Phase 5 wheel-consumer registration not granted; visual wheel steering is unavailable");
	}
}

void
FixedwingAttitudeControl::clear_phase5_owned_wheel()
{
	// The whole of the complete clear, in one place: the cached heading this owner wrote, the three
	// controller fields it wrote through, this object's own claim on the token, and the lease that
	// covers it. Those four are what make the difference between "no heading was handed over" and "no
	// heading is in force" -- the cache alone leaves a last output and a body-rate setpoint that a
	// non-finite angular-rate input returns verbatim, which is a wheel still steering on a heading from
	// an earlier flight, and a surviving lease is a wheel that would be released a second time.
	_steering_wheel_yaw_setpoint = NAN;
	_wheel_ctrl.clear_phase5_owned_state();
	_phase5_had_ownership = false;
	_phase5_owned_token = 0;
	_phase5_lease_deadline_us = 0;
}

void
FixedwingAttitudeControl::release_phase5_wheel()
{
	// This object may only release a wheel it holds, and only under the token it took it under. Both are
	// this object's own record, and both are checked here rather than assumed: this is the path that
	// runs when the manager is late, gone, or being refused, so it is exactly the path where the
	// facility's answer cannot be waited for.
	if (!_phase5_had_ownership) {
		return;
	}

	const uint64_t token = _phase5_owned_token;

	clear_phase5_owned_wheel();

	// The receipt is the facility's to build, and it comes back empty for a token that is not this
	// instance's to close -- closed by another route, or reserved for an object that has gone. An empty
	// receipt is not reported, so an obligation nothing here can close is left to the route that can
	// rather than being closed on this object's word.
	//
	// The result is `COMPLETED` and not `NOT_OWED`: the clear above is the act being reported, and this
	// is the one instance that owned the heading. A release that reported "nothing was owed" after
	// clearing a heading would tell the reservation side its hold had been discharged by a consumer that
	// never held anything.
	const runwaytakeoff::CleanupReceipt receipt =
		_phase5_registry->completeCleanup(token, runwaytakeoff::CLEANUP_COMPLETED);

	if (receipt.owner_token == 0) {
		return;
	}

	_phase5_report_purpose = landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_PHASE5_CLEANUP;
	_phase5_report_result = landing_gear_wheel_s::WHEEL_CONSUMER_RESULT_COMPLETED;
	_phase5_report_token = receipt.owner_token;
	_phase5_report_process_id = receipt.process_id;
	_phase5_report_instance = receipt.consumer_instance;
	_phase5_report_owner = receipt.owner;
}

void
FixedwingAttitudeControl::parameters_update()
{
	_roll_ctrl.set_time_constant(_param_fw_r_tc.get());
	_roll_ctrl.set_max_rate(radians(_param_fw_r_rmax.get()));

	_pitch_ctrl.set_time_constant(_param_fw_p_tc.get());
	_pitch_ctrl.set_max_rate_pos(radians(_param_fw_p_rmax_pos.get()));
	_pitch_ctrl.set_max_rate_neg(radians(_param_fw_p_rmax_neg.get()));

	_yaw_ctrl.set_max_rate(radians(_param_fw_y_rmax.get()));

	_wheel_ctrl.set_k_p(_param_fw_wr_p.get());
	_wheel_ctrl.set_k_i(_param_fw_wr_i.get());
	_wheel_ctrl.set_k_ff(_param_fw_wr_ff.get());
	_wheel_ctrl.set_integrator_max(_param_fw_wr_imax.get());
	_wheel_ctrl.set_max_rate(radians(_param_fw_w_rmax.get()));
	_wheel_ctrl.set_time_constant(0.1f);
}

void
FixedwingAttitudeControl::vehicle_manual_poll(const float yaw_body)
{
	if (_vcontrol_mode.flag_control_manual_enabled && _in_fw_or_transition_wo_tailsitter_transition) {

		// Always copy the new manual setpoint, even if it wasn't updated, to fill the actuators with valid values
		if (_manual_control_setpoint_sub.copy(&_manual_control_setpoint)) {

			if (!_vcontrol_mode.flag_control_climb_rate_enabled && _vcontrol_mode.flag_control_attitude_enabled) {

				// STABILIZED mode generate the attitude setpoint from manual user inputs

				const float roll_body = _manual_control_setpoint.roll * radians(_param_fw_man_r_max.get());

				float pitch_body = -_manual_control_setpoint.pitch * radians(_param_fw_man_p_max.get())
						   + radians(_param_fw_psp_off.get());
				pitch_body = constrain(pitch_body,
						       -radians(_param_fw_man_p_max.get()), radians(_param_fw_man_p_max.get()));

				_att_sp.thrust_body[0] = (_manual_control_setpoint.throttle + 1.f) * .5f;

				const Quatf q(Eulerf(roll_body, pitch_body, yaw_body));
				q.copyTo(_att_sp.q_d);

				_att_sp.timestamp = hrt_absolute_time();

				_attitude_sp_pub.publish(_att_sp);
			}
		}
	}
}

void
FixedwingAttitudeControl::vehicle_attitude_setpoint_poll()
{
	if (_att_sp_sub.update(&_att_sp)) {
		_rates_sp.thrust_body[0] = _att_sp.thrust_body[0];
		_rates_sp.thrust_body[1] = _att_sp.thrust_body[1];
		_rates_sp.thrust_body[2] = _att_sp.thrust_body[2];
	}
}

void
FixedwingAttitudeControl::vehicle_land_detected_poll()
{
	if (_vehicle_land_detected_sub.updated()) {
		vehicle_land_detected_s vehicle_land_detected {};

		if (_vehicle_land_detected_sub.copy(&vehicle_land_detected)) {
			_landed = vehicle_land_detected.landed;
		}
	}
}

float FixedwingAttitudeControl::get_airspeed_constrained()
{
	_airspeed_validated_sub.update();
	const bool airspeed_valid = PX4_ISFINITE(_airspeed_validated_sub.get().calibrated_airspeed_m_s)
				    && (hrt_elapsed_time(&_airspeed_validated_sub.get().timestamp) < 1_s);

	// if no airspeed measurement is available out best guess is to use the trim airspeed
	float airspeed = _param_fw_airspd_trim.get();

	if (_param_fw_use_airspd.get() && airspeed_valid) {
		/* prevent numerical drama by requiring 0.5 m/s minimal speed */
		airspeed = math::max(0.5f, _airspeed_validated_sub.get().calibrated_airspeed_m_s);

	} else {
		// VTOL: if we have no airspeed available and we are in hover mode then assume the lowest airspeed possible
		// this assumption is good as long as the vehicle is not hovering in a headwind which is much larger
		// than the stall airspeed
		if (_vehicle_status.is_vtol && _vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
		    && !_vehicle_status.in_transition_mode) {
			airspeed = _param_fw_airspd_stall.get();
		}
	}

	return math::constrain(airspeed, _param_fw_airspd_stall.get(), _param_fw_airspd_max.get());
}

void FixedwingAttitudeControl::run_phase5_wheel_consumer(const fixed_wing_runway_control_s &runway_control)
{
	// Every field of the report is cleared first. It describes one cycle, and a frame that carried the
	// previous cycle's report would let a single cleanup close an obligation twice -- or, worse, let a
	// frame that names no Phase 5 purpose be read as one that does. The two per-cycle frame flags are
	// cleared here for the same reason: they describe this cycle's pair of frames and nothing else.
	_phase5_report_purpose = landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_LEGACY;
	_phase5_report_result = landing_gear_wheel_s::WHEEL_CONSUMER_RESULT_NONE;
	_phase5_report_token = 0;
	_phase5_report_process_id = 0;
	_phase5_report_instance = 0;
	_phase5_report_owner = 0;
	_phase5_frame_refused = false;

	if (_phase5_registry == nullptr) {
		return;
	}

	// **The lease is checked before anything below can return.** A cycle with no status at all, a
	// status too old to act on, and one that names no Phase 5 purpose are the three cycles this lease
	// exists for: they are exactly the cycles on which the arbitration has stopped covering this
	// wheel, and the heading it left in the controller has to come out on this object's own
	// initiative. Waiting instead for a cleanup frame is waiting for a frame the manager may never
	// publish -- it may be late, it may have stopped, and the frame may be dropped -- and the cached
	// heading is a live wheel either way.
	if (_phase5_had_ownership && _phase5_lease_deadline_us != 0 && hrt_absolute_time() >= _phase5_lease_deadline_us) {
		// The release is reported on the frame this very cycle publishes, after the clear it describes,
		// so the receipt and the act it attests travel on one frame and cannot be read apart.
		release_phase5_wheel();
		return;
	}

	phase5_rollout_status_s status{};

	if (!_phase5_rollout_status_sub.copy(&status)) {
		return;
	}

	if (status.frame_purpose == phase5_rollout_status_s::FRAME_PURPOSE_LEGACY || status.ownership_token == 0) {
		// The Phase 3 baseline, the feature switched off, and every cycle the facility reserved
		// nothing on. Nothing is matched against anything, nothing is cleared, and the frame carries an
		// empty report -- which is what a consumer that claims no Phase 5 purpose has to look like from
		// the outside.
		return;
	}

	// A stale status is not an older version of a fresh one. The token it names may since have been
	// closed, replaced or belonged to a consumer that has gone, and acting on it would clear a wheel on
	// the strength of an arbitration that has already moved on. Refused here rather than left to the
	// ledger: the clear below is a write, and the ledger's checks come after it.
	if (hrt_elapsed_time(&status.timestamp) >= runwaytakeoff::Phase5Rollout::kRunwayControlFreshnessUs) {
		return;
	}

	const uint64_t now = hrt_absolute_time();

	// **The frame identity, and why the stamp is it.** The arbitration names the frame it is talking
	// about by its publication time: the manager writes the wheel frame and publishes this status in one
	// cycle with one `now`, so a status whose stamp is not the stamp on the control frame describes a
	// frame this object is not holding. That is not a hypothetical -- it is the case the purpose and the
	// token were never able to catch on their own, because on its own the status says nothing about
	// which frame reached the controller. A frame from an earlier cycle, a frame another controller put
	// on the topic, or a status left over from an instance that has since gone all read as a purpose and
	// a token here, and none of them is this cycle's arbitration. The purpose and the token are matched
	// against the ledger only once they are paired with the frame they were written for.
	const bool frame_bound = (runway_control.timestamp == status.timestamp);

	const bool line_frame = status.frame_purpose == phase5_rollout_status_s::FRAME_PURPOSE_PHASE5_LINE;
	if (status.frame_purpose == phase5_rollout_status_s::FRAME_PURPOSE_PHASE5_VISION || line_frame) {
		// The reservation side is publishing a heading under this token. Saying so is what moves the
		// reservation from possibly-owned to active: the ledger has, until now, had the arbiter's word
		// that a consumer exists and no evidence that one ever read anything.
		if (frame_bound && (!line_frame || status.owner == phase5_rollout_status_s::OWNER_PX4_LINE)
		    && _phase5_registry->consumeVision(status.ownership_token, now) == runwaytakeoff::REGISTRY_OK) {
			_phase5_owned_token = status.ownership_token;
			_phase5_had_ownership = true;
			// The heading is covered from here until this moment plus the same bound this module already
			// uses to call a status stale: one number for "how long a frame is acted on", so a lease and
			// a freshness check cannot disagree about the same frame.
			_phase5_lease_deadline_us = now + runwaytakeoff::Phase5Rollout::kRunwayControlFreshnessUs;

			// Reported with no result: the manager is told what this object believes it is doing, and
			// the ledger -- not this frame -- decides what is true. `WHEEL_CONSUMER_RESULT_NONE` is what
			// keeps this from being read as a receipt.
			_phase5_report_purpose = line_frame ? landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_PHASE5_LINE :
					 landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_PHASE5_VISION;
			_phase5_report_result = landing_gear_wheel_s::WHEEL_CONSUMER_RESULT_NONE;
			_phase5_report_token = status.ownership_token;
			_phase5_report_process_id = _phase5_registry->processId();
			_phase5_report_instance = _phase5_registry->consumerInstance();
			_phase5_report_owner = static_cast<uint8_t>(line_frame ? runwaytakeoff::Phase5Rollout::OWNER_PX4_LINE :
					 runwaytakeoff::Phase5Rollout::OWNER_VISION);
			return;
		}

		// The arbitration claims this cycle's wheel frame and the ledger will not attribute its heading
		// to this object -- either because the frame is not the one the status describes, or because the
		// facility refused the consumption outright. Both mean the same thing for the wheel: the heading
		// on the frame in hand is not this object's to steer with, and a cached heading from an earlier
		// accepted frame is no longer covered. The wheel is released here rather than left to the lease,
		// which would take the full bound to arrive while the wheel kept steering.
		_phase5_frame_refused = true;
		release_phase5_wheel();
		return;
	}

	if (status.frame_purpose != phase5_rollout_status_s::FRAME_PURPOSE_PHASE5_CLEANUP) {
		return;
	}

	// A cleanup. The heading comes out of the wheel whatever this object thinks it did with it: the
	// clear is the safe direction unconditionally, and a consumer that cleared a wheel it did not need
	// to has cost the flight one neutral cycle and nothing else.
	//
	// It is still the paired frame that is asked about, and not the status alone: a cleanup status that
	// names a frame this object is not holding is a release that reached some other cycle, and clearing
	// on it would take a heading out of a wheel this object never put one into. The lease above is what
	// covers the case where the frame is missed entirely.
	uint8_t result = landing_gear_wheel_s::WHEEL_CONSUMER_RESULT_NOT_OWED;

	if (frame_bound && _phase5_had_ownership && status.ownership_token == _phase5_owned_token) {
		clear_phase5_owned_wheel();
		result = landing_gear_wheel_s::WHEEL_CONSUMER_RESULT_COMPLETED;
	}

	// The receipt is the facility's to build, not this module's: it carries the binding the ledger
	// holds rather than the one this object believes it has, and it comes back empty for an obligation
	// that is not this instance's to close -- a rebuilt consumer, another process, a token that has
	// already been closed. An empty receipt is not reported, so an obligation nothing can close stays
	// open for the route that can.
	const runwaytakeoff::CleanupReceipt receipt = _phase5_registry->completeCleanup(status.ownership_token,
			result == landing_gear_wheel_s::WHEEL_CONSUMER_RESULT_COMPLETED
			? runwaytakeoff::CLEANUP_COMPLETED : runwaytakeoff::CLEANUP_NOT_OWED);

	if (receipt.owner_token == 0) {
		return;
	}

	_phase5_report_purpose = landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_PHASE5_CLEANUP;
	_phase5_report_result = result;
	_phase5_report_token = receipt.owner_token;
	_phase5_report_process_id = receipt.process_id;
	_phase5_report_instance = receipt.consumer_instance;
	_phase5_report_owner = receipt.owner;
}

void FixedwingAttitudeControl::Run()
{
	if (should_exit()) {
		_att_sub.unregisterCallback();

		// The registration is given back from the cycle that stopped running, on the thread that has
		// been writing it all along -- which is the same work queue the manager's cycles run on, and
		// therefore the same single writer the ledger's confinement is stated in terms of. A retirement
		// left to the destructor would be a ledger write from whatever thread ends up deleting this
		// object, which on the module's own exit path is not guaranteed to be this one.
		if (_phase5_registry != nullptr && _phase5_registration_settled && !_phase5_retired) {
			_phase5_registry->retireConsumer(hrt_absolute_time());
			_phase5_retired = true;
		}

		exit_and_cleanup(desc);
		return;
	}

	// The registration lifecycle, as this object's first act on its own work queue: the instance is
	// taken and the grant asked for on the first cycle that runs, and only on that one -- see
	// `settle_phase5_registration` for why neither the constructor nor `init()` is the right place.
	settle_phase5_registration();

	perf_begin(_loop_perf);

	// only run controller if attitude changed
	if (_att_sub.updated() || (hrt_elapsed_time(&_last_run) > 20_ms)) {

		// only update parameters if they changed
		const bool params_updated = _parameter_update_sub.updated();

		// check for parameter updates
		if (params_updated) {
			// clear update
			parameter_update_s pupdate;
			_parameter_update_sub.copy(&pupdate);

			// update parameters from storage
			updateParams();
			parameters_update();
		}

		float dt = 0.f;

		static constexpr float DT_MIN = 0.002f;
		static constexpr float DT_MAX = 0.04f;

		vehicle_attitude_s att{};

		if (_att_sub.copy(&att)) {
			dt = math::constrain((att.timestamp_sample - _last_run) * 1e-6f, DT_MIN, DT_MAX);
			_last_run = att.timestamp_sample;

			// get current rotation matrix and euler angles from control state quaternions
			_R = matrix::Quatf(att.q);
		}

		if (dt < DT_MIN || dt > DT_MAX) {
			const hrt_abstime time_now_us = hrt_absolute_time();
			dt = math::constrain((time_now_us - _last_run) * 1e-6f, DT_MIN, DT_MAX);
			_last_run = time_now_us;
		}

		if (_vehicle_status.is_vtol_tailsitter) {
			/* vehicle is a tailsitter, we need to modify the estimated attitude for fw mode
			 *
			 * Since the VTOL airframe is initialized as a multicopter we need to
			 * modify the estimated attitude for the fixed wing operation.
			 * Since the neutral position of the vehicle in fixed wing mode is -90 degrees rotated around
			 * the pitch axis compared to the neutral position of the vehicle in multicopter mode
			 * we need to swap the roll and the yaw axis (1st and 3rd column) in the rotation matrix.
			 * Additionally, in order to get the correct sign of the pitch, we need to multiply
			 * the new x axis of the rotation matrix with -1
			 *
			 * original:			modified:
			 *
			 * Rxx  Ryx  Rzx		-Rzx  Ryx  Rxx
			 * Rxy	Ryy  Rzy		-Rzy  Ryy  Rxy
			 * Rxz	Ryz  Rzz		-Rzz  Ryz  Rxz
			 * */
			matrix::Dcmf R_adapted = _R;		//modified rotation matrix

			/* move z to x */
			R_adapted(0, 0) = _R(0, 2);
			R_adapted(1, 0) = _R(1, 2);
			R_adapted(2, 0) = _R(2, 2);

			/* move x to z */
			R_adapted(0, 2) = _R(0, 0);
			R_adapted(1, 2) = _R(1, 0);
			R_adapted(2, 2) = _R(2, 0);

			/* change direction of pitch (convert to right handed system) */
			R_adapted(0, 0) = -R_adapted(0, 0);
			R_adapted(1, 0) = -R_adapted(1, 0);
			R_adapted(2, 0) = -R_adapted(2, 0);

			/* fill in new attitude data */
			_R = R_adapted;
		}

		const matrix::Eulerf euler_angles(_R);

		vehicle_manual_poll(euler_angles.psi());

		vehicle_attitude_setpoint_poll();

		// vehicle status update must be before the vehicle_control_mode poll, otherwise rate sp are not published during whole transition
		_vehicle_status_sub.update(&_vehicle_status);
		const bool is_in_transition_except_tailsitter = _vehicle_status.in_transition_mode
				&& !_vehicle_status.is_vtol_tailsitter;
		const bool is_fixed_wing = _vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
		_in_fw_or_transition_wo_tailsitter_transition =  is_fixed_wing || is_in_transition_except_tailsitter;

		_vehicle_control_mode_sub.update(&_vcontrol_mode);

		vehicle_land_detected_poll();

		/* if we are in rotary wing mode, do nothing */
		if (_vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING && !_vehicle_status.is_vtol) {
			perf_end(_loop_perf);
			return;
		}

		if (_vcontrol_mode.flag_control_rates_enabled) {

			/* Reset integrators if the aircraft is on ground
			 * or a multicopter (but not transitioning VTOL or tailsitter)
			 */
			if (_landed
			    || !_in_fw_or_transition_wo_tailsitter_transition) {

				_rates_sp.reset_integral = true;
				_wheel_ctrl.reset_integrator();

			} else {
				_rates_sp.reset_integral = false;
			}

			/* Run attitude controllers */

			if (_vcontrol_mode.flag_control_attitude_enabled && _in_fw_or_transition_wo_tailsitter_transition) {
				const Quatf q_sp(_att_sp.q_d);

				if (q_sp.isAllFinite()) {
					const Eulerf euler_sp(q_sp);
					const float roll_sp = euler_sp.phi();
					const float pitch_sp = euler_sp.theta();

					_roll_ctrl.control_roll(roll_sp, _yaw_ctrl.get_euler_rate_setpoint(), euler_angles.phi(),
								euler_angles.theta());
					_pitch_ctrl.control_pitch(pitch_sp, _yaw_ctrl.get_euler_rate_setpoint(), euler_angles.phi(),
								  euler_angles.theta());
					_yaw_ctrl.control_yaw(roll_sp, _pitch_ctrl.get_euler_rate_setpoint(), euler_angles.phi(),
							      euler_angles.theta(), get_airspeed_constrained());

					/* Update input data for rate controllers */
					Vector3f body_rates_setpoint = Vector3f(_roll_ctrl.get_body_rate_setpoint(), _pitch_ctrl.get_body_rate_setpoint(),
										_yaw_ctrl.get_body_rate_setpoint());

					autotune_attitude_control_status_s pid_autotune;
					matrix::Vector3f bodyrate_autotune_ff;

					if (_autotune_attitude_control_status_sub.copy(&pid_autotune)) {
						if ((pid_autotune.state == autotune_attitude_control_status_s::STATE_ROLL
						     || pid_autotune.state == autotune_attitude_control_status_s::STATE_PITCH
						     || pid_autotune.state == autotune_attitude_control_status_s::STATE_YAW
						     || pid_autotune.state == autotune_attitude_control_status_s::STATE_ROLL_AMPLITUDE_DETECTION
						     || pid_autotune.state == autotune_attitude_control_status_s::STATE_PITCH_AMPLITUDE_DETECTION
						     || pid_autotune.state == autotune_attitude_control_status_s::STATE_YAW_AMPLITUDE_DETECTION
						     || pid_autotune.state == autotune_attitude_control_status_s::STATE_TEST)
						    && ((hrt_absolute_time() - pid_autotune.timestamp) < 1_s)) {

							bodyrate_autotune_ff = matrix::Vector3f(pid_autotune.rate_sp);
							body_rates_setpoint += bodyrate_autotune_ff;
						}
					}

					/* add yaw rate setpoint from sticks in all attitude-controlled modes */
					if (_vcontrol_mode.flag_control_manual_enabled) {
						body_rates_setpoint(2) += math::constrain(_manual_control_setpoint.yaw * radians(_param_man_yr_max.get()),
									  -radians(_param_fw_y_rmax.get()), radians(_param_fw_y_rmax.get()));
					}

					// Tailsitter: transform from FW to hover frame (all interfaces are in hover (body) frame)
					if (_vehicle_status.is_vtol_tailsitter) {
						body_rates_setpoint = Vector3f(body_rates_setpoint(2), body_rates_setpoint(1), -body_rates_setpoint(0));
					}

					/* Publish the rate setpoint for analysis once available */
					_rates_sp.roll = body_rates_setpoint(0);
					_rates_sp.pitch = body_rates_setpoint(1);
					_rates_sp.yaw = body_rates_setpoint(2);

					_rates_sp.timestamp = hrt_absolute_time();

					_rate_sp_pub.publish(_rates_sp);
				}
			}
		}

		// steering wheel control
		fixed_wing_runway_control_s runway_control{};
		_fixed_wing_runway_control_sub.copy(&runway_control);
		const bool runway_control_recent = hrt_elapsed_time(&runway_control.timestamp) < 1_s;
		const bool wheel_controller_enabled = _param_fw_w_en.get() && _vcontrol_mode.flag_control_auto_enabled
						      && runway_control_recent && runway_control.wheel_steering_enabled;

		float groundspeed_scale = 1.f;
		float wheel_u = 0.f;

		// The Phase 5 cycle, and where it sits: after the controller for the cycle has published and
		// before any of the three original branches runs, so a clear it performs is in force for the
		// output computed below rather than a cycle late. It touches nothing the three branches read
		// except state they were about to overwrite anyway, and it is a no-op on every cycle that names
		// no Phase 5 purpose -- which is every cycle of the Phase 3 baseline.
		//
		// The control frame is handed to it rather than copied again inside it: this is the frame the
		// branches below are about to actuate, and the arbitration's identity and purpose have to be
		// bound to *that* frame rather than to whatever the status happens to describe.
		run_phase5_wheel_consumer(runway_control);

		if (runway_control_recent && runway_control.wheel_steering_neutral) {
			// The Phase 3 WAIT/ABORT safety path must not inherit a controller
			// integrator or a cached manual-yaw value from an earlier cycle.
			_wheel_ctrl.reset_integrator();
			_steering_wheel_yaw_setpoint = NAN;

		} else if (wheel_controller_enabled) {
			if (_local_pos_sub.updated()) {
				vehicle_local_position_s vehicle_local_position;

				if (_local_pos_sub.copy(&vehicle_local_position)) {
					_groundspeed = sqrtf(vehicle_local_position.vx * vehicle_local_position.vx + vehicle_local_position.vy *
							     vehicle_local_position.vy);
				}
			}

			// Use stall airspeed to calculate ground speed scaling region. Don't scale below gspd_scaling_trim
			float gspd_scaling_trim = (_param_fw_airspd_stall.get());

			if (_groundspeed > gspd_scaling_trim) {
				groundspeed_scale = gspd_scaling_trim / _groundspeed;

			}

			// GroundAlignment provides an internal PX4 NED heading target. The legacy
			// nudge path remains separate and is never used by Phase 3.
			//
			// The first arm is the one Phase 5 adds to this chain, and the only one: a frame the
			// arbitration claims and the ledger refused. The heading on it is not this object's to
			// steer with -- the ledger would not name this object as its owner -- so the wheel holds the
			// heading it is on rather than take one it has no authority over. The release that took the
			// cached heading and the controller state out has already run; what is left is to keep the
			// nudge field and the reporting exactly as they were. On every other cycle this arm is not
			// reached: `_phase5_frame_refused` is set only by a status that names a Phase 5 purpose with
			// a token, which the facility writes only when it is attached.
			if (_phase5_frame_refused) {
				_steering_wheel_yaw_setpoint = euler_angles.psi();

			} else if (PX4_ISFINITE(runway_control.wheel_steering_heading_rad)) {
				_steering_wheel_yaw_setpoint = runway_control.wheel_steering_heading_rad;

			} else if (!PX4_ISFINITE(_steering_wheel_yaw_setpoint)) {
				_steering_wheel_yaw_setpoint = euler_angles.psi();
			}

			// A prepared Phase5 PX4 heading may run while the wheel is still airborne. There is
			// then no tire feedback to integrate; do not carry that windup into first contact.
			// Phase3 and all visual frames retain their existing integral behavior.
			if (_phase5_report_purpose == landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_PHASE5_LINE && !_landed) {
				_wheel_ctrl.reset_integrator();
			}

			_wheel_ctrl.control_attitude(_steering_wheel_yaw_setpoint, euler_angles.psi());

			vehicle_angular_velocity_s angular_velocity{};
			_vehicle_rates_sub.copy(&angular_velocity);

			const float wheel_controller_output = wheel_controller_enabled ? _wheel_ctrl.control_bodyrate(dt,
							      angular_velocity.xyz[2], _groundspeed,
							      groundspeed_scale) : 0.f;

			wheel_u = wheel_controller_output + runway_control.wheel_steering_nudging_rate;

		} else {
			_wheel_ctrl.reset_integrator();
			_steering_wheel_yaw_setpoint = NAN;
			wheel_u = _manual_control_setpoint.yaw; // direct yaw stick to wheel steering
		}

		_landing_gear_wheel.normalized_wheel_setpoint = PX4_ISFINITE(wheel_u) ? wheel_u : 0.f;
		// The report the reservation side reads back. Written on every frame rather than only on the
		// frames that carry one: a stale report left standing would let one cleanup close an obligation
		// twice, and "nothing to report" is a statement this module has to be able to make.
		_landing_gear_wheel.wheel_consumer_purpose = _phase5_report_purpose;
		_landing_gear_wheel.wheel_consumer_result = _phase5_report_result;
		_landing_gear_wheel.wheel_consumer_owner_token = _phase5_report_token;
		_landing_gear_wheel.wheel_consumer_process_id = _phase5_report_process_id;
		_landing_gear_wheel.wheel_consumer_instance = _phase5_report_instance;
		_landing_gear_wheel.wheel_consumer_owner = _phase5_report_owner;
		_landing_gear_wheel.timestamp = hrt_absolute_time();
		_landing_gear_wheel_pub.publish(_landing_gear_wheel);
	}

	// backup schedule
	ScheduleDelayed(20_ms);

	perf_end(_loop_perf);
}

int FixedwingAttitudeControl::task_spawn(int argc, char *argv[])
{
	bool vtol = false;

	if (argc > 1) {
		if (strcmp(argv[1], "vtol") == 0) {
			vtol = true;
		}
	}

	FixedwingAttitudeControl *instance = new FixedwingAttitudeControl(vtol);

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

int FixedwingAttitudeControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int FixedwingAttitudeControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
fw_att_control is the fixed wing attitude controller.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("fw_att_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_ARG("vtol", "VTOL mode", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int fw_att_control_main(int argc, char *argv[])
{
	return ModuleBase::main(FixedwingAttitudeControl::desc, argc, argv);
}
