/****************************************************************************
 *
 *   Copyright (c) 2013-2022 PX4 Development Team. All rights reserved.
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

#include <drivers/drv_hrt.h>
#include "fw_pitch_controller.h"
#include "fw_roll_controller.h"
#include "fw_wheel_controller.h"
// The Phase 5 wheel-ownership registration facility. A header-only, host-executable type that pulls
// in nothing from PX4, so including it here costs this module no dependency it did not already have:
// the facility is what decides whether a reserved heading may be attributed to this object, and the
// alternative -- restating its rules here -- is a second copy of a safety rule.
#include "../fw_mode_manager/runway_takeoff/Phase5Rollout.h"
#include "fw_yaw_controller.h"
#include <lib/mathlib/mathlib.h>
#include <lib/parameters/param.h>
#include <lib/perf/perf_counter.h>
#include <matrix/math.hpp>
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/tasks.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/airspeed_validated.h>
#include <uORB/topics/autotune_attitude_control_status.h>
#include <uORB/topics/fixed_wing_runway_control.h>
#include <uORB/topics/landing_gear_wheel.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/phase5_rollout_status.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vehicle_status.h>

using matrix::Eulerf;
using matrix::Quatf;

using uORB::SubscriptionData;

using namespace time_literals;

class FixedwingAttitudeControl final : public ModuleBase, public ModuleParams,
	public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;

	FixedwingAttitudeControl(bool vtol = false);
	~FixedwingAttitudeControl() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	bool init();

private:
	void Run() override;

	uORB::SubscriptionCallbackWorkItem _att_sub{this, ORB_ID(vehicle_attitude)};		/**< vehicle attitude */

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	uORB::Subscription _att_sp_sub{ORB_ID(vehicle_attitude_setpoint)};			/**< vehicle attitude setpoint */
	uORB::Subscription _autotune_attitude_control_status_sub{ORB_ID(autotune_attitude_control_status)};
	uORB::Subscription _fixed_wing_runway_control_sub{ORB_ID(fixed_wing_runway_control)};
	uORB::Subscription _local_pos_sub{ORB_ID(vehicle_local_position)};			/**< local position subscription */
	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};	/**< notification of manual control updates */
	uORB::Subscription _vehicle_control_mode_sub{ORB_ID(vehicle_control_mode)};			/**< vehicle status subscription */
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};		/**< vehicle land detected subscription */
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};				/**< vehicle status subscription */
	uORB::Subscription _vehicle_rates_sub{ORB_ID(vehicle_angular_velocity)};

	uORB::SubscriptionData<airspeed_validated_s> _airspeed_validated_sub{ORB_ID(airspeed_validated)};

	uORB::Publication<vehicle_attitude_setpoint_s>	_attitude_sp_pub;
	uORB::Publication<vehicle_rates_setpoint_s>	_rate_sp_pub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Publication<landing_gear_wheel_s>		_landing_gear_wheel_pub{ORB_ID(landing_gear_wheel)};

	manual_control_setpoint_s		_manual_control_setpoint{};
	vehicle_attitude_setpoint_s		_att_sp{};
	vehicle_control_mode_s			_vcontrol_mode{};
	vehicle_rates_setpoint_s		_rates_sp{};
	vehicle_status_s			_vehicle_status{};
	landing_gear_wheel_s			_landing_gear_wheel{};

	matrix::Dcmf _R{matrix::eye<float, 3>()};

	perf_counter_t _loop_perf;

	hrt_abstime _last_run{0};

	bool _landed{true};
	float _groundspeed{0.f};
	bool _in_fw_or_transition_wo_tailsitter_transition{false}; // only run the FW attitude controller in these states
	float _steering_wheel_yaw_setpoint{NAN};

	// --- the Phase 5 wheel-ownership consumer -----------------------------------------------------
	//
	// This module is the only publisher of `landing_gear_wheel`, so it is the "consumer" the Phase 5
	// registration facility means: the object a reserved heading is attributed to, and the object that
	// reports back what it did with one. The facility is a process-global reached directly, and the
	// whole of this object's registration lifecycle is the first cycle of `Run()` and the cycle that
	// stops it: the instance is taken and the grant asked for on the first cycle the object actually
	// runs, and retired on the exit path of the cycle that last did. Not in the constructor -- see
	// `settle_phase5_registration` for the two things that makes wrong.
	//
	// The permission to steer is never decided here. Whether a reserved heading may be attributed to
	// this object, whether this object is the one an obligation was reserved for, and whether a cleanup
	// closes it are all the facility's answers, and every call below is a request for one of them.

	// The obligation this object last took the wheel under, and whether it has written a reserved
	// heading into `_wheel_ctrl` since. Its own record of what it did, kept so a cleanup naming this
	// token can be answered without asking the ledger to remember on this object's behalf -- and kept
	// only as a *claim*: the facility decides against its own binding, never against these two.
	uint64_t _phase5_owned_token{0};
	bool _phase5_had_ownership{false};

	// **When the heading this object is holding stops being covered.** Set on every cycle a reserved
	// heading is actually accepted from a frame paired with the arbitration that wrote it, to that
	// moment plus the consumer's own freshness bound; cleared with the heading itself. It is this
	// object's own lease rather than a fact about the manager: the manager is free to be late, to be
	// stopped, or to have its cleanup frame dropped, and the heading still has to come out of the wheel
	// on this object's initiative rather than wait for a frame that may never be published.
	hrt_abstime _phase5_lease_deadline_us{0};

	// Whether the arbitration claimed *this* cycle's wheel frame and the ledger would not attribute its
	// heading to this object -- because the frame is not the one the status describes, or because the
	// facility refused the consumption outright. A property of one cycle, cleared at the top of it, and
	// the one thing the wheel block below has to treat as a refusal: the heading on the frame in hand is
	// not this object's to steer with, so the wheel holds instead. False on every cycle that names no
	// Phase 5 purpose, which is every cycle of the Phase 3 baseline.
	bool _phase5_frame_refused{false};

	// Whether the retirement has already been given back from the cycle that stopped running, so that
	// the destructor does not make a second, unconfined write into the ledger on whatever thread deletes
	// the object.
	bool _phase5_retired{false};

	// What the next `landing_gear_wheel` publication carries back. Filled in by the Phase 5 cycle
	// below and read by the manager from the frame it already subscribes to for the heartbeat, so a
	// report always describes the same read as the heartbeat it travels with. Zero in every field on
	// every cycle this module does not take a Phase 5 wheel, which is what a frame that claims no
	// Phase 5 purpose has to look like.
	uint8_t _phase5_report_purpose{0};
	uint8_t _phase5_report_result{0};
	uint64_t _phase5_report_token{0};
	uint64_t _phase5_report_process_id{0};
	uint32_t _phase5_report_instance{0};
	uint8_t _phase5_report_owner{0};

	// The reservation side's own account of the cycle. Read, never written: this module has no say in
	// what the arbitration decided, only in what it does with it.
	uORB::Subscription _phase5_rollout_status_sub{ORB_ID(phase5_rollout_status)};

	// The facility this object is registered with, or null before the constructor has taken its
	// instance and after the destructor has given it back. Named in full rather than pulled in with a
	// `using namespace`, so that a reader of this module can see exactly where the rules it is obeying
	// are written.
	runwaytakeoff::Phase5WheelConsumerRegistry *_phase5_registry{nullptr};

	// Whether this object has already cleared its Phase 5 residue and asked to be granted the wheel.
	// Once, from whichever of `init()` and the first `Run()` happens first: the two would otherwise
	// clear the same state twice and tell the ledger about a finished initialisation it has already
	// been told about.
	bool _phase5_registration_settled{false};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::FW_AIRSPD_MAX>) _param_fw_airspd_max,
		(ParamFloat<px4::params::FW_AIRSPD_STALL>) _param_fw_airspd_stall,
		(ParamFloat<px4::params::FW_AIRSPD_TRIM>) _param_fw_airspd_trim,
		(ParamBool<px4::params::FW_USE_AIRSPD>) _param_fw_use_airspd,

		(ParamFloat<px4::params::FW_MAN_P_MAX>) _param_fw_man_p_max,
		(ParamFloat<px4::params::FW_MAN_R_MAX>) _param_fw_man_r_max,

		(ParamFloat<px4::params::FW_P_RMAX_NEG>) _param_fw_p_rmax_neg,
		(ParamFloat<px4::params::FW_P_RMAX_POS>) _param_fw_p_rmax_pos,
		(ParamFloat<px4::params::FW_P_TC>) _param_fw_p_tc,
		(ParamFloat<px4::params::FW_PSP_OFF>) _param_fw_psp_off,

		(ParamFloat<px4::params::FW_R_RMAX>) _param_fw_r_rmax,
		(ParamFloat<px4::params::FW_R_TC>) _param_fw_r_tc,

		(ParamBool<px4::params::FW_W_EN>) _param_fw_w_en,
		(ParamFloat<px4::params::FW_W_RMAX>) _param_fw_w_rmax,
		(ParamFloat<px4::params::FW_WR_FF>) _param_fw_wr_ff,
		(ParamFloat<px4::params::FW_WR_I>) _param_fw_wr_i,
		(ParamFloat<px4::params::FW_WR_IMAX>) _param_fw_wr_imax,
		(ParamFloat<px4::params::FW_WR_P>) _param_fw_wr_p,

		(ParamFloat<px4::params::FW_Y_RMAX>) _param_fw_y_rmax,
		(ParamFloat<px4::params::FW_MAN_YR_MAX>) _param_man_yr_max

	)

	RollController _roll_ctrl;
	PitchController _pitch_ctrl;
	YawController _yaw_ctrl;
	WheelController _wheel_ctrl;

	void parameters_update();

	// One Phase 5 cycle, run from the wheel block before the final wheel output is computed. The control
	// frame is handed in rather than copied again here, because the frame this cycle is going to actuate
	// is the frame the arbitration's status has to be paired against: the cycle reads the reservation
	// side's account of this cycle, asks the facility what it may do with the frame it is actually
	// holding, does it, and leaves the report the publication at the end of the block carries. A no-op
	// on every cycle that names no Phase 5 purpose, which is every cycle of the Phase 3 baseline.
	void run_phase5_wheel_consumer(const fixed_wing_runway_control_s &runway_control);

	// Take the reserved heading out of the wheel and close the obligation under the token this object
	// actually held. The one route by which this object releases the wheel on its own initiative, used
	// on the two cycles the plan requires it: a lease that ran out with no frame covering it, and a
	// frame the arbitration claims while the ledger refuses this object the heading on it.
	void release_phase5_wheel();

	// The whole of the complete Phase 5 clear, named once so that the wheel controller's own clear has
	// exactly one caller in the tree and every site that releases the wheel releases all of it.
	void clear_phase5_owned_wheel();

	// Clear this object's Phase 5 residue and ask the facility to grant it the wheel. Called from the
	// first `Run()` and only ever acts once -- see the definition for why the constructor is not the
	// place for it.
	void settle_phase5_registration();

	void vehicle_manual_poll(const float yaw_body);
	void vehicle_attitude_setpoint_poll();
	void vehicle_land_detected_poll();
	float get_airspeed_constrained();
};
