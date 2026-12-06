/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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
 * @file Phase5ReleaseOrderingTest.cpp
 *
 * The ground release, with both of its modules running and scheduled against each other.
 *
 * **What this test is for.** `FixedWingModeManager::control_auto_takeoff()` refuses to call
 * `_runway_takeoff.init()` until Commander has installed a release for this flight, and
 * `Commander::handlePhase5Handshake()` is what installs it. Every other Phase 5 test in this tree
 * drives one side of that boundary with the other side played by the harness -- the binding harness in
 * `test/phase5_navigator_landing_binding_harness.cpp` publishes the acknowledgement itself, and the
 * Commander functional test in `src/modules/commander/Phase5CommanderDisarmTest.cpp` records in its own
 * header that "the mode manager is not running". Both are honest about it, and neither can answer the
 * question this file exists for: what the *pair* does when their cycles interleave.
 *
 * So this file runs both. `commander_main()` is started through its production entry point and runs on
 * its own task; `fw_mode_manager_main()` is started the same way and runs on `wq:nav_and_controllers`.
 * Nothing writes a module's memory, nothing publishes Commander's answer, and no field of either module
 * is reached into: the acknowledgement under test is the one Commander really publishes, in answer to
 * the request the boundary really sends, over the real topics.
 *
 * **Why the cycles are still the test's to place.** `FixedWingModeManager` is a `WorkItem` whose
 * `Run()` is queued by a `vehicle_local_position` publication
 * (`uORB::SubscriptionCallbackWorkItem _local_pos_sub`), and its controller only runs on the branch
 * that finds a new sample. Publishing that topic is therefore the trigger, and waiting for the pair of
 * frames the cycle publishes -- `fixed_wing_longitudinal_setpoint` and `fixed_wing_runway_control`, both
 * stamped with the same `now` -- is the completion. That is what makes the third scenario stagable at
 * all: "Commander has answered and the boundary has not yet initialized" is a boundary *between* two
 * cycles, and a fixture that could not stop there could not stage it.
 *
 * **What the hold and the roll are, as observed from outside.** The gate's hold is not a turn of
 * phrase: it publishes the takeoff controller's own `THROTTLE_RAMP` frame with the wheel disabled, the
 * wheel neutral, zero throttle and zero pitch. The roll starting is the same state with the wheel handed
 * over: enabled, not neutral. `getThrottle()` at the instant of `init()` returns the idle value, so the
 * throttle is *not* the discriminator and the wheel handover is; `wheel_steering_heading_rad` is NAN on
 * both paths for this configuration, so it distinguishes nothing. The pair is read only when both frames
 * carry the same stamp, so an observation can never be assembled from two different cycles.
 *
 * **What a green run here does not claim.** The rollout, the landing geometry derivation and the
 * landing auto-disarm are not this file's subject; they are covered by the binding harness, the rollout
 * snapshot suite and the Commander functional suite. Neither module is exercised in any other
 * configuration: this is the takeoff boundary, on the ground, with Phase 3 alignment disabled.
 */

#include <gtest/gtest.h>

#include <drivers/drv_hrt.h>
#include <px4_platform_common/init.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <px4_platform_common/workqueue.h>

// `hrt_work_queue_init()` is posix's own, declared beside the hrt work queue rather than in the
// platform-common work queue header that carries `work_queues_init()`. Both threads are needed, so
// both headers are.
#include <hrt_work.h>

#include <parameters/param.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/fixed_wing_longitudinal_setpoint.h>
#include <uORB/topics/fixed_wing_runway_control.h>
#include <uORB/topics/ground_alignment_status.h>
#include <uORB/topics/mission.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/phase5_disarm_handshake_ack.h>
#include <uORB/topics/phase5_disarm_handshake_request.h>
#include <uORB/topics/phase5_landing_target.h>
#include <uORB/topics/phase5_session_record.h>
#include <uORB/topics/position_setpoint.h>
#include <uORB/topics/position_setpoint_triplet.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

#include <atomic>
#include <cmath>
#include <cstring>
#include <functional>
#include <thread>

#include "runway_takeoff/Phase5DisarmHandshake.h"
#include "runway_takeoff/RunwayTakeoff.h"

namespace
{

using runwaytakeoff::Phase5DisarmHandshake;
using runwaytakeoff::RunwayTakeoffState;

// The production entry points, exactly as the shell command table names them.
extern "C" __EXPORT int commander_main(int argc, char *argv[]);
extern "C" __EXPORT int fw_mode_manager_main(int argc, char *argv[]);

// The forced-arm magic, from the MAVLink specification: `param2` of `MAV_CMD_COMPONENT_ARM_DISARM`
// set to this asks for the checks to be skipped. The same constant the production command handler
// compares, and the reason this fixture can arm a vehicle whose mode is AUTO_TAKEOFF without a home
// position, a mission or an estimator.
constexpr float kForceArmMagic = 21196.f;

// The boot identity this fixture publishes for the power-on, and the mission identifier the upload
// carries. Both are what a landing verdict has to name to be a verdict about this flight, and both are
// read by Commander and by the mode manager from topics rather than from each other.
constexpr uint64_t kBootNonce = 0x5eed1234ull;
constexpr uint32_t kMissionId = 7;

// A ground position, fixed for the process. The origin is what the manager's local projection is
// referenced to; nothing here flies, so the numbers only have to be self-consistent.
constexpr double kOriginLat  = 47.4000000;
constexpr double kOriginLon  = 8.6000000;
constexpr float  kHomeAltAmsl = 488.f;

// Long enough for the Commander task and the work queue to take several cycles on a loaded test
// machine, short enough that a branch which is never going to run fails a scenario instead of hanging
// the suite.
constexpr uint64_t kWaitUs = 10'000'000ull;

// One boundary cycle's own bound. A cycle is one queued `Run()` plus the publication of its two frames,
// so this is generously long; its purpose is to turn a wedged module into a named failure.
constexpr uint64_t kCycleUs = 2'000'000ull;

// How often a wait republishes the vehicle's estimate. Commander's arming checks consider an estimate
// older than one second invalid, so this has to be several times inside that bound to keep the state a
// scenario is waiting for reachable at all.
constexpr uint64_t kRefreshPeriodUs = 20'000ull;

// How often a wait inside a cycle republishes the vehicle's inputs. Half the topic's own interval, so
// that a sample dropped by the boundary's rate limit is followed by one it cannot drop -- see
// `readCycle`.
constexpr uint64_t kWaitRefreshUs = 10'000ull;

// How long a scenario waits for one of Commander's own decisions between two boundary cycles. Commander
// runs on its own task at its monitoring interval, so a decision that is going to come at all comes in
// tens of milliseconds; the bound is set to be many times that and still well inside the one-second
// estimate freshness bound, because the wait deliberately republishes nothing -- a refresh would be the
// boundary's trigger, and driving the boundary is exactly what this wait must not do.
constexpr uint64_t kAcceptWaitUs = 500'000ull;

// How many boundary cycles a scenario will run before it concludes the roll is never going to open.
// The handshake needs more than one -- Commander answers an admissible request `REFUSAL_DEFERRED` on
// the cycle it first sees it, and accepts on the next -- so the bound is a bound on a settling
// sequence, not on a single step.
constexpr int kMaxCycles = 40;

/**
 * The PX4 runtime, brought up out of the same parts a real PX4 process brings it up from.
 *
 * `gtest_functional_main` initialises uORB and parameters but starts no threads, and this fixture needs
 * two modules scheduled on two different facilities. Each part is needed for a different reason:
 *
 *  - `hrt_init()`                      the hrt callout queue and its lock, which is what an hrt
 *                                      deadline is entered into;
 *  - `work_queues_init()`              the `hpwork`/`lpwork` threads. On posix there is no timer
 *                                      interrupt, so `hrt_call_every` -- and therefore
 *                                      `ScheduledWorkItem::ScheduleDelayed` -- is serviced by a
 *                                      simulated ISR posted to the high-priority work queue;
 *  - `hrt_work_queue_init()`           the dedicated `wkr_hrt` thread that runs those callouts;
 *  - `px4::WorkQueueManagerStart()`    the real work queue manager, the `wq:nav_and_controllers`
 *                                      thread the mode manager's `Run()` executes on, and the threads
 *                                      the Commander task is spawned onto.
 *
 * Called once per process, before either module is started. A false return means the runtime did not
 * come up, and a scenario that proceeded without it would be testing modules that can never be
 * scheduled -- so every scenario asserts it.
 */
bool bring_up_runtime()
{
	static const bool up = [] {
		hrt_init();
		work_queues_init();
		hrt_work_queue_init();
		return px4::WorkQueueManagerStart() == PX4_OK;
	}();

	return up;
}

/**
 * A module's command line, driven through its production entry point and nothing else.
 *
 * The argv array is null-terminated because it has to be: `px4_task_spawn_cmd()` walks it until it
 * meets a null, so an array that ends at the last argument has it reading past the end. That is a fact
 * about the production call, not a style choice.
 */
int module_command(int (*entry)(int, char **), const char *name, const char *command)
{
	char arg0[32];
	strncpy(arg0, name, sizeof(arg0) - 1);
	arg0[sizeof(arg0) - 1] = '\0';
	char arg1[32];
	strncpy(arg1, command, sizeof(arg1) - 1);
	arg1[sizeof(arg1) - 1] = '\0';
	char *argv[] = {arg0, arg1, nullptr};

	return entry(2, argv);
}

int start_commander() { return module_command(commander_main, "commander", "start"); }
int start_mode_manager() { return module_command(fw_mode_manager_main, "fw_mode_manager", "start"); }

bool wait_until(const std::function<bool()> &condition, uint64_t timeout_us = kWaitUs)
{
	const hrt_abstime deadline = hrt_absolute_time() + timeout_us;

	while (hrt_absolute_time() < deadline) {
		if (condition()) {
			return true;
		}

		px4_usleep(1000);
	}

	return condition();
}

/**
 * Wait for something, keeping the vehicle's estimate live while waiting.
 *
 * Commander's arming checks treat a stale estimate as an invalid one on a hard one-second bound, and a
 * running vehicle does not stop estimating while a mode is being entered. A wait that published nothing
 * would therefore not be a wait: the estimate would expire, Commander would conclude the vehicle cannot
 * run the mode it is being asked for, and the failsafe state machine -- which has no action left that a
 * vehicle without an estimate can run -- would terminate the flight. So every wait long enough for the
 * bound to matter refreshes the estimate, and the state a scenario then asserts on is one a vehicle with
 * a working estimator reaches.
 */
bool wait_while_flying(const std::function<bool()> &condition, const std::function<void()> &refresh,
		       uint64_t timeout_us)
{
	const hrt_abstime deadline = hrt_absolute_time() + timeout_us;

	while (hrt_absolute_time() < deadline) {
		refresh();

		if (condition()) {
			return true;
		}

		px4_usleep(kRefreshPeriodUs);
	}

	return condition();
}

/**
 * Set an integer parameter and tell the running modules about it, the way the parameter system does.
 *
 * The write is read back and asserted rather than assumed, and the type is asserted before it: an
 * `INT32` parameter written through a `float` is four bytes of the wrong interpretation, and a scenario
 * that believed it had enabled the gate and had not would be a scenario about the shipped defaults
 * wearing the name of one about the gate. The notification is sent through a publisher that outlives
 * the call, because the notification *is* the advertisement -- a publication that lives only for the
 * length of this function is unadvertised when it returns, and a subscriber that finds the topic gone
 * does not report an update it might have missed.
 */
void set_param_int(const char *name, int32_t value)
{
	static uORB::Publication<parameter_update_s> updates{ORB_ID(parameter_update)};

	param_t handle = param_find(name);
	ASSERT_NE(handle, PARAM_INVALID) << name << " is not a parameter in this build";
	ASSERT_EQ(param_type(handle), PARAM_TYPE_INT32) << name << " is not an integer parameter";
	ASSERT_EQ(param_set(handle, &value), PX4_OK) << name << " refused the write";

	int32_t written = 0;
	ASSERT_EQ(param_get(handle, &written), PX4_OK) << name << " could not be read back";
	ASSERT_EQ(written, value) << name << " did not keep the value it was given";

	parameter_update_s message{};
	message.timestamp = hrt_absolute_time();
	updates.publish(message);
}

void set_param_float(const char *name, float value)
{
	static uORB::Publication<parameter_update_s> updates{ORB_ID(parameter_update)};

	param_t handle = param_find(name);
	ASSERT_NE(handle, PARAM_INVALID) << name << " is not a parameter in this build";
	ASSERT_EQ(param_type(handle), PARAM_TYPE_FLOAT) << name << " is not a float parameter";
	ASSERT_EQ(param_set(handle, &value), PX4_OK) << name << " refused the write";

	float written = NAN;
	ASSERT_EQ(param_get(handle, &written), PX4_OK) << name << " could not be read back";
	ASSERT_FLOAT_EQ(written, value) << name << " did not keep the value it was given";

	parameter_update_s message{};
	message.timestamp = hrt_absolute_time();
	updates.publish(message);
}

/**
 * One Phase 5 flight, named the way the topics name it.
 *
 * Nothing here is decided by the fixture: the boot nonce is the one this process publishes on
 * `ground_alignment_status`, and the armed session id is the one the mode manager minted for itself and
 * published on `phase5_session_record`. A scenario reads both back off those topics and builds its
 * verdict from them, so the identity under test is the modules' own rather than a harness's opinion.
 */
struct Flight {
	uint64_t boot_nonce{0};
	uint64_t armed_session_id{0};

	bool named() const { return boot_nonce != 0 && armed_session_id != 0; }

	bool names(const uint64_t other_boot, const uint64_t other_session) const
	{
		return other_boot == boot_nonce && other_session == armed_session_id;
	}
};

/**
 * One boundary cycle's output, as the module published it.
 *
 * Both frames are stamped `now` by the same `Run()`, so requiring the stamps to be equal is what makes
 * an observation one cycle's rather than an assembly of two. The defaults are the absent reading: a
 * cycle that published nothing must not be read as confirming whatever the topic still held.
 */
struct Cycle {
	bool observed{false};
	hrt_abstime stamp{0};
	fixed_wing_longitudinal_setpoint_s longitudinal{};
	fixed_wing_runway_control_s runway{};

	/** The hold: the takeoff controller's ramp frame, with nothing commanding motion and no wheel. */
	bool held() const
	{
		return observed
		       && runway.runway_takeoff_state == RunwayTakeoffState::THROTTLE_RAMP
		       && !runway.wheel_steering_enabled && runway.wheel_steering_neutral
		       && std::fabs(longitudinal.throttle_direct) <= 0.f
		       && std::fabs(longitudinal.pitch_direct) <= 0.f;
	}

	/**
	 * The roll starting: the same ramp frame with the wheel handed to the takeoff controller, which is
	 * the state `_runway_takeoff.init()` is the only way into.
	 */
	bool rolling() const
	{
		return observed
		       && runway.runway_takeoff_state == RunwayTakeoffState::THROTTLE_RAMP
		       && runway.wheel_steering_enabled && !runway.wheel_steering_neutral;
	}

	std::string detail() const
	{
		char buffer[192];
		std::snprintf(buffer, sizeof(buffer),
			      "observed=%d stamp=%llu state=%u enabled=%d neutral=%d throttle=%.4f pitch=%.4f",
			      (int)observed, (unsigned long long)stamp, (unsigned)runway.runway_takeoff_state,
			      (int)runway.wheel_steering_enabled, (int)runway.wheel_steering_neutral,
			      (double)longitudinal.throttle_direct, (double)longitudinal.pitch_direct);
		return std::string(buffer);
	}
};

/**
 * One test process's view of the vehicle: the topics the two modules read, and the ones they answer on.
 *
 * The publications are what a real vehicle supplies. `vehicle_command` and `vehicle_land_detected` are
 * the inputs Commander owns; `ground_alignment_status`, `phase5_landing_target`, `mission` and
 * `position_setpoint_triplet` are what GroundAlignment and the navigator publish in flight, and this
 * fixture publishes them because neither module is running here. The subscriptions are the two modules'
 * own outputs -- the boundary's ask and the frame pair, and Commander's answer and the mode manager's
 * own session record -- which is the evidence every assertion below is built from.
 *
 * Note what is *not* here. `vehicle_status` and `vehicle_control_mode` are read by the mode manager and
 * are written by Commander alone: the fixture never publishes them, so the airframe state the boundary
 * dispatches on is Commander's own, produced by Commander's own arming and mode logic.
 */
struct Vehicle {
	// Inputs.
	uORB::Publication<vehicle_command_s> command{ORB_ID(vehicle_command)};
	uORB::Publication<vehicle_land_detected_s> land{ORB_ID(vehicle_land_detected)};
	uORB::Publication<ground_alignment_status_s> alignment{ORB_ID(ground_alignment_status)};
	uORB::Publication<phase5_landing_target_s> landing_target{ORB_ID(phase5_landing_target)};
	uORB::Publication<position_setpoint_triplet_s> triplet{ORB_ID(position_setpoint_triplet)};
	uORB::Publication<mission_s> mission{ORB_ID(mission)};
	uORB::Publication<vehicle_local_position_s> local{ORB_ID(vehicle_local_position)};
	uORB::Publication<vehicle_global_position_s> global{ORB_ID(vehicle_global_position)};
	uORB::Publication<vehicle_attitude_s> attitude{ORB_ID(vehicle_attitude)};
	uORB::Publication<vehicle_angular_velocity_s> angular_velocity{ORB_ID(vehicle_angular_velocity)};

	// Outputs.
	uORB::Subscription armed{ORB_ID(actuator_armed)};
	uORB::Subscription status{ORB_ID(vehicle_status)};
	uORB::Subscription land_readback{ORB_ID(vehicle_land_detected)};
	uORB::Subscription ack{ORB_ID(phase5_disarm_handshake_ack)};
	uORB::Subscription request{ORB_ID(phase5_disarm_handshake_request)};
	uORB::Subscription record{ORB_ID(phase5_session_record)};
	uORB::Subscription runway_control{ORB_ID(fixed_wing_runway_control)};
	uORB::Subscription longitudinal{ORB_ID(fixed_wing_longitudinal_setpoint)};
	// -------------------------------------------------------------- what the vehicle is told

	/** The landed estimate, as the land detector publishes it. Commander republishes it. */
	void reportLanded(bool landed)
	{
		vehicle_land_detected_s message{};
		message.timestamp = hrt_absolute_time();
		message.landed = landed;
		message.maybe_landed = landed;
		message.ground_contact = landed;
		land.publish(message);
	}

	void arm()
	{
		vehicle_command_s message{};
		message.timestamp = hrt_absolute_time();
		message.command = vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM;
		message.param1 = vehicle_command_s::ARMING_ACTION_ARM;
		message.param2 = kForceArmMagic;
		// Internal, because that is the form the production handler accepts with the checks skipped:
		// `arm(reason, cmd.from_external || !forced)` is `arm(reason, false)` only when the command did
		// not come off the wire.
		message.from_external = false;
		message.target_system = 1;
		message.target_component = 1;
		message.source_system = 1;
		message.source_component = 1;
		command.publish(message);
	}

	void disarm()
	{
		vehicle_command_s message{};
		message.timestamp = hrt_absolute_time();
		message.command = vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM;
		message.param1 = vehicle_command_s::ARMING_ACTION_DISARM;
		message.param2 = kForceArmMagic;
		message.from_external = false;
		message.target_system = 1;
		message.target_component = 1;
		command.publish(message);
	}

	/**
	 * Ask Commander for the takeoff mode, through the command an operator's ground station sends.
	 *
	 * The mode is selected *while disarmed* and the vehicle is armed afterwards, which is how the
	 * production path is reached without the running-checks gate: `UserModeIntention::change()` always
	 * allows a change while disarmed, and is shown `NAVIGATION_STATE_AUTO_TAKEOFF` on the way in.
	 */
	void selectTakeoffMode()
	{
		vehicle_command_s message{};
		message.timestamp = hrt_absolute_time();
		message.command = vehicle_command_s::VEHICLE_CMD_NAV_TAKEOFF;
		message.from_external = false;
		message.target_system = 1;
		message.target_component = 1;
		command.publish(message);
	}

	/** The boot identity, on the topic the mode manager reads it from. No alignment claim is made. */
	void publishBootIdentity()
	{
		ground_alignment_status_s message{};
		message.timestamp = hrt_absolute_time();
		message.protocol_version = ground_alignment_status_s::PROTOCOL_VERSION;
		message.px4_boot_nonce = kBootNonce;
		alignment.publish(message);
	}

	/** The uploaded mission, published for its identity alone: the gate compares `mission_id`. */
	void publishMission()
	{
		mission_s message{};
		message.timestamp = hrt_absolute_time();
		message.count = 5;
		message.current_seq = 2;
		message.land_index = 3;
		message.mission_id = kMissionId;
		mission.publish(message);
	}

	/**
	 * A landing verdict, about the flight the caller names.
	 *
	 * This is the navigator's effective landing plan, and it is the topic Commander reads the geometry
	 * off when it judges a release request. It is refreshed every cycle because its freshness is one of
	 * the conditions on the admission -- a verdict published once and left standing is a refusal by
	 * staleness rather than a verdict, however valid its contents.
	 */
	void publishVerdict(const Flight &flight)
	{
		phase5_landing_target_s message{};
		message.timestamp = hrt_absolute_time();
		message.protocol_version = phase5_landing_target_s::PROTOCOL_VERSION;
		message.enabled = true;
		message.pattern_present = true;
		message.valid = true;
		message.locked = true;
		message.reason = phase5_landing_target_s::REASON_NONE;
		message.armed_session_id = flight.armed_session_id;
		message.px4_boot_nonce = flight.boot_nonce;
		message.mission_id = kMissionId;
		landing_target.publish(message);
	}

	/** The takeoff setpoint the navigator would have set current, on the triplet the manager reads. */
	void publishTakeoffSetpoint()
	{
		position_setpoint_triplet_s message{};
		message.timestamp = hrt_absolute_time();
		message.current.timestamp = message.timestamp;
		message.current.valid = true;
		message.current.type = position_setpoint_s::SETPOINT_TYPE_TAKEOFF;
		message.current.lat = kOriginLat;
		message.current.lon = kOriginLon;
		message.current.alt = kHomeAltAmsl + 50.f;
		message.current.loiter_radius = 80.f;
		message.previous.lat = static_cast<double>(NAN);
		message.previous.lon = static_cast<double>(NAN);
		message.previous.alt = NAN;
		message.next.lat = static_cast<double>(NAN);
		message.next.lon = static_cast<double>(NAN);
		message.next.alt = NAN;
		triplet.publish(message);
	}

	/**
	 * The same triplet with a setpoint that is not a takeoff: a plain navigation waypoint.
	 *
	 * The mode manager's dispatch reads the setpoint *type*, and a TAKEOFF setpoint is the whole of
	 * what puts a cycle in the takeoff controller. Publishing this one therefore takes the next cycle
	 * out of it, which is the one production way to get `reset_takeoff_state()` called on a vehicle
	 * that is still armed and still in the takeoff mode -- and with the roll closed, the release gate
	 * is reachable again. Nothing else about the vehicle moves: the nav state, the arming, the mission
	 * and the arm cycle are untouched, and the waypoint is only far enough away to be a plausible one.
	 */
	void publishCruiseSetpoint()
	{
		position_setpoint_triplet_s message{};
		message.timestamp = hrt_absolute_time();
		message.current.timestamp = message.timestamp;
		message.current.valid = true;
		message.current.type = position_setpoint_s::SETPOINT_TYPE_POSITION;
		message.current.lat = kOriginLat + 0.02;
		message.current.lon = kOriginLon;
		message.current.alt = kHomeAltAmsl + 50.f;
		message.current.loiter_radius = 80.f;
		message.current.cruising_speed = NAN;
		message.current.cruising_throttle = NAN;
		message.previous.lat = static_cast<double>(NAN);
		message.previous.lon = static_cast<double>(NAN);
		message.previous.alt = NAN;
		message.next.lat = static_cast<double>(NAN);
		message.next.lon = static_cast<double>(NAN);
		message.next.alt = NAN;
		triplet.publish(message);
	}

	/**
	 * The position, which is the boundary's own trigger.
	 *
	 * Published last in a cycle and alone here, because the mode manager's `Run()` is queued by this
	 * topic and its controller only runs on the branch that finds a new sample: publishing it is what
	 * makes exactly one cycle happen, with everything else already on the topics.
	 */
	void publishPosition(hrt_abstime stamp)
	{
		vehicle_local_position_s local_message{};
		local_message.timestamp = stamp;
		local_message.xy_valid = true;
		local_message.z_valid = true;
		local_message.v_xy_valid = true;
		local_message.v_z_valid = true;
		local_message.xy_global = true;
		local_message.z_global = true;
		local_message.x = 0.f;
		local_message.y = 0.f;
		local_message.z = -kHomeAltAmsl;
		local_message.ref_lat = kOriginLat;
		local_message.ref_lon = kOriginLon;
		local_message.ref_alt = kHomeAltAmsl;
		local_message.ref_timestamp = stamp;
		local.publish(local_message);

		vehicle_global_position_s global_message{};
		global_message.timestamp = stamp;
		global_message.lat = kOriginLat;
		global_message.lon = kOriginLon;
		global_message.alt = kHomeAltAmsl;
		global_message.terrain_alt = 0.f;
		global_message.lat_lon_valid = true;
		global_message.alt_valid = true;
		global.publish(global_message);
	}

	/**
	 * The estimate, held live: the same position, plus the attitude and rates a vehicle on a runway has.
	 *
	 * A vehicle that is armed and being asked for the takeoff mode is a vehicle whose estimator is
	 * running, and PX4 says so on these three topics. Commander's arming checks read them to decide
	 * whether the mode can run at all -- `local_altitude_invalid`, `attitude_invalid` and
	 * `angular_velocity_invalid` are recorded on hard one-second bounds -- and the failsafe state machine
	 * consults that decision before it consults anything else. With no estimate the mode cannot run, and
	 * the action it falls back to is the one no mode is required for. So a scenario that waited with a
	 * silent estimator would not be waiting for the release; it would be watching a vehicle that PX4 has
	 * already decided cannot take off.
	 *
	 * The values are a level aircraft at rest: unit quaternion, zero rates, the position
	 * `publishPosition()` publishes. The stamp is this call's, because the bound is on staleness and a
	 * refresh that re-sent the old stamp would not refresh anything.
	 */
	void keepTheEstimateFresh()
	{
		keepTheAttitudeAndRatesFresh();
		publishPosition(hrt_absolute_time());
	}

	/**
	 * The estimate without the boundary's trigger: the attitude and the rates, and no position sample.
	 *
	 * Split out for the one caller that has to keep the vehicle flyable without handing the mode manager
	 * a cycle. PX4 reads a mode's requirements off these two topics, and a mode whose requirements stop
	 * being met is failed over by the failsafe state machine -- which, for a fixed wing whose fallbacks
	 * cannot run either, walks the chain to termination. The position topic is not needed for that and is
	 * deliberately not published here: it is the topic the mode manager queues its cycle on.
	 */
	void keepTheAttitudeAndRatesFresh()
	{
		const hrt_abstime now = hrt_absolute_time();

		vehicle_attitude_s attitude_message{};
		attitude_message.timestamp = now;
		attitude_message.timestamp_sample = now;
		attitude_message.q[0] = 1.f;
		attitude_message.q[1] = 0.f;
		attitude_message.q[2] = 0.f;
		attitude_message.q[3] = 0.f;
		attitude.publish(attitude_message);

		vehicle_angular_velocity_s rates_message{};
		rates_message.timestamp = now;
		rates_message.timestamp_sample = now;
		rates_message.xyz[0] = 0.f;
		rates_message.xyz[1] = 0.f;
		rates_message.xyz[2] = 0.f;
		angular_velocity.publish(rates_message);
	}

	// -------------------------------------------------------------- what the modules answer

	bool isArmed()
	{
		actuator_armed_s message{};

		if (!armed.copy(&message)) {
			return false;
		}

		return message.armed;
	}

	uint8_t navState()
	{
		vehicle_status_s message{};

		if (!status.copy(&message)) {
			return vehicle_status_s::NAVIGATION_STATE_MAX;
		}

		return message.nav_state;
	}

	/**
	 * The mode the vehicle has taken the command to mean, before any replacement is applied to it.
	 *
	 * `nav_state` is what the boundary dispatches on and is what the scenarios assert at the end; this is
	 * what a scenario has to wait on while the vehicle is still disarmed. A mode command is accepted into
	 * the user intention at once, but Commander only publishes it as `nav_state` on its own cycle -- and
	 * a request made in the gap is a request for a mode the vehicle does not report yet.
	 */
	uint8_t navStateIntention()
	{
		vehicle_status_s message{};

		if (!status.copy(&message)) {
			return vehicle_status_s::NAVIGATION_STATE_MAX;
		}

		return message.nav_state_user_intention;
	}

	/**
	 * The arm cycle the vehicle is in now, as Commander publishes it, or zero while disarmed.
	 *
	 * This is the independent lifecycle fact the scenarios below rest on: Commander stamps it on the
	 * arm it performed and clears it on the disarm, on `vehicle_status`, which it publishes on its own
	 * schedule whether or not anything is asking it a question. It is deliberately not read off the
	 * handshake's answer -- an answer that carried its own account of which arm cycle it belonged to
	 * would be the boundary checking a message against itself, which is the fault being tested for.
	 */
	uint64_t armedSinceUs()
	{
		vehicle_status_s message{};

		if (!status.copy(&message)) {
			return 0;
		}

		return message.armed_time;
	}

	bool readRequest(phase5_disarm_handshake_request_s &out) { return request.copy(&out); }

	bool readAck(phase5_disarm_handshake_ack_s &out) { return ack.copy(&out); }

	bool readRecord(phase5_session_record_s &out) { return record.copy(&out); }

	/** The flight the mode manager is in, as its own record names it. Empty before the first cycle. */
	Flight readFlight()
	{
		Flight flight{};
		phase5_session_record_s message{};

		if (readRecord(message)) {
			flight.boot_nonce = message.px4_boot_nonce;
			flight.armed_session_id = message.armed_session_id;
		}

		return flight;
	}

	/**
	 * One boundary cycle's frame pair, or the absent reading if the module published none in time.
	 *
	 * `refresh` is called on every turn of the wait, and it is not a convenience. The boundary's trigger
	 * is rate limited on the topic itself: `_local_pos_sub.set_interval_ms(20)` makes the boundary's own
	 * `update()` refuse any sample that arrives less than 20 ms after the one it last consumed, and the
	 * same interval gates `call()`, which is the only thing that schedules `Run()` at all. A trigger
	 * published inside that window is therefore not *late* -- it is never seen, and nothing revisits it.
	 * A vehicle on a runway does not stop reporting its position while a mode decision settles, so the
	 * wait keeps publishing: the next sample past the interval is the one the boundary runs on, and the
	 * cycle under test is the first frame pair the module publishes for a trigger stamped no earlier
	 * than `not_before`.
	 */
	Cycle readCycle(hrt_abstime not_before, uint64_t timeout_us, const std::function<void()> &refresh)
	{
		Cycle cycle{};
		const hrt_abstime deadline = hrt_absolute_time() + timeout_us;

		while (hrt_absolute_time() < deadline) {
			refresh();

			fixed_wing_longitudinal_setpoint_s lon{};
			fixed_wing_runway_control_s rwy{};

			if (longitudinal.copy(&lon) && runway_control.copy(&rwy)
			    && lon.timestamp == rwy.timestamp && lon.timestamp >= not_before) {
				cycle.observed = true;
				cycle.stamp = lon.timestamp;
				cycle.longitudinal = lon;
				cycle.runway = rwy;
				return cycle;
			}

			px4_usleep(kWaitRefreshUs);
		}

		return cycle;
	}
};

} // namespace

/**
 * The two modules, running together, with the takeoff boundary between them.
 *
 * One scenario per process: Commander's armed-generation counter, its admission state and the
 * parameter store are process-global, and every scenario deliberately arms, asks and (in one case)
 * changes the flight while the pair is mid-handshake. A scenario that shared a process with another
 * would be measuring the previous one's leftovers. The wrapper in `test/phase5_release_ordering_test.py`
 * runs each with `--gtest_filter` in its own process for that reason, and compares the list in both
 * directions so a renamed or added scenario fails there rather than silently changing what the file
 * claims to cover.
 */
class ReleaseOrderingFixture : public ::testing::Test
{
protected:
	Vehicle vehicle;

	void SetUp() override
	{
		ASSERT_TRUE(bring_up_runtime()) << "the PX4 runtime did not come up";

		// Before either module starts. The mode manager latches `_phase3_ground_alignment_configured`
		// from `G3_ALIGN_EN` and never lowers it, and with alignment disabled the takeoff controller
		// runs past the pre-handoff alignment block and reaches the Phase 5 gate in the same cycle --
		// with it enabled the same cycle would return in the alignment hold before the gate was
		// consulted, and every scenario below would be about a door that was never reached.
		set_param_int("G3_ALIGN_EN", 0);
		set_param_int("P5G_EN", 1);
		// The takeoff controller, which is where the gate sits, is only reached with runway takeoff on.
		set_param_int("RWTO_TKOFF", 1);
		// Neither auto-disarm is this file's subject, and both would end the flight while a scenario is
		// watching the takeoff: the landing dwell fires on a landed report, and the preflight window on
		// an armed vehicle sitting on the ground, which is precisely the state every scenario is in.
		set_param_float("COM_DISARM_LAND", 60.f);
		set_param_float("COM_DISARM_PRFLT", 0.f);

		// There is no RC transmitter and no ground station in this process, and both are things PX4
		// failsafes on. `COM_RC_IN_MODE = 4` is `DisableManualControl`: there is no stick input to lose,
		// so losing it is not a reason to intervene. `NAV_DLL_ACT = 0` disables the GCS-loss action,
		// which this process needs because Commander latches `gcs_connection_lost` at start-up and only
		// a ground-station heartbeat can clear it. Neither is a relaxation of the release ordering --
		// the handshake, the gate and every assertion below are about a flight PX4 is willing to fly.
		set_param_int("COM_RC_IN_MODE", 4);
		set_param_int("NAV_DLL_ACT", 0);

		// The boot identity and the upload before the mode manager's first cycle, because both are part
		// of what it publishes for itself on that cycle. The estimate goes with them: Commander's first
		// decision about a mode is whether it can run, and a decision taken against a missing estimate
		// is a decision against the flight, not about the release.
		vehicle.publishBootIdentity();
		vehicle.publishMission();
		vehicle.keepTheEstimateFresh();

		ASSERT_EQ(start_commander(), PX4_OK) << "the commander module did not start";
		ASSERT_EQ(start_mode_manager(), PX4_OK) << "the mode manager module did not start";
	}

	/**
	 * Stops a module the way a running vehicle does: with its trigger still arriving.
	 *
	 * `request_stop()` raises a flag, and the only thing that reads it is the module's own cycle -- so a
	 * module stopped between two of its cycles never reads it at all. PX4's stop path then waits five
	 * seconds for a cycle that would have to come from a topic nobody is publishing and deletes the
	 * module under itself. One sample is not enough either, and for the same reason the cycle under test
	 * needs a wait that publishes: `_local_pos_sub` is rate limited on the topic at 20 ms, so a sample
	 * that lands inside that window is not a late trigger, it is an unseen one. The publisher therefore
	 * keeps going for as long as the stop takes, which is what the aircraft would be doing.
	 */
	void stop_while_flying(int (*entry)(int, char **), const char *name)
	{
		std::atomic_bool stopping{true};

		std::thread publisher([this, &stopping] {
			while (stopping.load(std::memory_order_relaxed)) {
				vehicle.keepTheEstimateFresh();
				px4_usleep(kWaitRefreshUs);
			}
		});

		module_command(entry, name, "stop");

		stopping.store(false, std::memory_order_relaxed);
		publisher.join();
	}

	void TearDown() override
	{
		stop_while_flying(fw_mode_manager_main, "fw_mode_manager");
		stop_while_flying(commander_main, "commander");
	}

	// ------------------------------------------------------------------ the parts of a flight

	/**
	 * The armed session the boundary published for itself, once it has published one.
	 *
	 * The mode manager mints its session on its own position-driven cycle, from the arming it reads on
	 * `vehicle_control_mode`; the arm itself is answered by Commander on Commander's cycle. A scenario that
	 * reads the record immediately after the arm can therefore read one from before the flight started.
	 * Waiting is not a convenience here: every assertion below is about *this* flight's identity, and an
	 * unnamed record is not an identity that any of them could be about.
	 */
	Flight namedFlight()
	{
		Flight flight;
		EXPECT_TRUE(wait_while_flying([this, &flight] { flight = vehicle.readFlight(); return flight.named(); },
					      [this] { vehicle.keepTheEstimateFresh(); }, kWaitUs))
				<< "the mode manager published no armed session for this flight, so there is no identity "
				<< "for the handshake to be about";
		return flight;
	}

	/**
	 * Airborne, armed, and in the takeoff mode -- reached the way a vehicle reaches it.
	 *
	 * `reportLanded(false)` is not a detail: it is what makes the boundary's hold a *pre-takeoff* hold,
	 * and it is the whole of the difference between the two gate conditions this file exists to
	 * separate. The mode is selected while disarmed and the arm follows, which is the production path
	 * that does not need a home position or a passing preflight check.
	 */
	void takeOffPosition()
	{
		// The estimate is refreshed here as well as inside the waits, because the arm is answered on
		// Commander's own task and the mode decision it triggers comes with it: a request made against
		// an estimate that has expired in the meantime is a request for a mode PX4 has just stopped
		// believing the vehicle can run.
		vehicle.keepTheEstimateFresh();
		vehicle.reportLanded(false);

		// Asked repeatedly until the vehicle reports it, not once. Commander reads a single command per
		// cycle, from a queue that only starts filling once its subscription exists; this fixture's two
		// commands are published from the same process microseconds apart, so a lone publish can precede
		// that subscription and never be delivered at all. That is what a ground station repeating an
		// unacknowledged mode command is for, and the loop ends the moment the vehicle shows the mode.
		ASSERT_TRUE(wait_while_flying(
				    [this] { return vehicle.navStateIntention() == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF; },
				    [this] { vehicle.keepTheEstimateFresh(); vehicle.selectTakeoffMode(); }, kWaitUs))
				<< "the vehicle never accepted the takeoff mode command, so no cycle below can reach the "
				<< "controller the gate is in";

		ASSERT_TRUE(wait_while_flying([this] { return vehicle.isArmed(); },
					      [this] { vehicle.keepTheEstimateFresh(); vehicle.arm(); }, kWaitUs))
				<< "the forced arm never reached actuator_armed";
		ASSERT_TRUE(wait_while_flying([this] { return vehicle.navState() == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF; },
					      [this] { vehicle.keepTheEstimateFresh(); }, kWaitUs))
				<< "Commander never reported the takeoff mode; the boundary dispatches on that nav state, so "
				<< "without it no cycle reaches the controller the gate is in";
	}

	/**
	 * One boundary cycle: everything the modules read, then the trigger, then the frame pair they
	 * published in answer.
	 *
	 * `flight` is the landing verdict's subject, and `nullptr` means no verdict is published for this
	 * cycle at all. Everything else is refreshed every cycle because the modules' freshness bounds are
	 * sub-second: a topic left standing between two cycles is a rollout that went quiet, which is a
	 * different scenario from the one being staged.
	 */
	Cycle cycle(const Flight &flight, bool publish_verdict = true)
	{
		vehicle.publishBootIdentity();
		vehicle.publishMission();
		vehicle.reportLanded(false);
		vehicle.publishTakeoffSetpoint();

		if (publish_verdict) {
			vehicle.publishVerdict(flight);
		}

		const hrt_abstime stamp = hrt_absolute_time();
		// The estimate goes with the trigger, not just the position. Scenarios below run tens of cycles,
		// and PX4 stops letting the takeoff mode run once the attitude or the rates have aged out -- the
		// vehicle is then terminated, and a boundary holding a terminated vehicle is a different
		// situation from the one each scenario stages.
		vehicle.keepTheEstimateFresh();

		// While the cycle is waited out, the vehicle keeps flying: the same inputs, republished at the
		// rate a live one publishes them. See `readCycle` for why the wait has to.
		return vehicle.readCycle(stamp, kCycleUs, [this, &flight, publish_verdict] {
			vehicle.reportLanded(false);
			vehicle.publishTakeoffSetpoint();

			if (publish_verdict) {
				vehicle.publishVerdict(flight);
			}

			vehicle.keepTheEstimateFresh();
		});
	}

	/**
	 * The boundary's own cycles across a change of state, with nothing asserted about their answers.
	 *
	 * A lifecycle change is only a change to a module that observed it: the boundary mints its armed
	 * session on the arm *edge* it sees, so a disarm and re-arm staged entirely between two of its
	 * cycles is, to the module, no change at all -- and a scenario that then claimed a new flight would
	 * be asserting about a boundary that was never told one had happened. These cycles are what a
	 * running vehicle gives it while the disarm, the mode change and the re-arm happen. Nothing is read
	 * from them: a cycle the vehicle spent disarmed is not the cycle under test, and the cycle under
	 * test is the one the fault would be in.
	 *
	 * Each turn publishes for longer than the topic's own interval, so that at least one boundary cycle
	 * is driven per turn whatever the phase the previous one ended on.
	 */
	void keepTheBoundaryRunning(int turns, const Flight &flight, bool publish_verdict = true)
	{
		for (int turn = 0; turn < turns; ++turn) {
			for (int sample = 0; sample < 4; ++sample) {
				vehicle.reportLanded(false);
				vehicle.publishTakeoffSetpoint();

				if (publish_verdict) {
					vehicle.publishVerdict(flight);
				}

				vehicle.keepTheEstimateFresh();
				px4_usleep(kWaitRefreshUs);
			}
		}
	}

	/**
	 * Let the request the boundary already has on the topic age past the handshake's trust window.
	 *
	 * The cycle a scenario observes after this is the cycle the boundary first sees a valid verdict on,
	 * and every scenario asserts that cycle is a *hold*. Commander decides on its own task at its own
	 * interval, so a request that is still current can be admitted in the microseconds between the
	 * fixture publishing the verdict and the boundary running on the trigger -- and the cycle under test
	 * would then be a roll for a reason that is not a fault. Aging the request out removes that
	 * interleaving instead of racing it:
	 *
	 *  - `admitRequest` refuses a request older than `kRequestMaxAgeUs`, the bound that exists so that a
	 *    request queued behind a disarm cannot be admitted after it. Whatever Commander's task happens
	 *    to be doing, the copy standing on the topic when the verdict appears is refused;
	 *  - the boundary publishes its own request *inside* the cycle it is about to run, after the read it
	 *    makes its release decision on, so this cycle's ask cannot be the thing that releases it either;
	 *  - and there is nothing else for Commander to have installed on: the verdict is published for the
	 *    first time inside that cycle, so no acceptance about this flight can already exist.
	 *
	 * Nothing is published while waiting that could give the mode manager a cycle, deliberately: its
	 * cycle is queued by the position topic, so a position sample here would make it publish a fresh
	 * request and the age this wait is building would never arrive. What is published is everything the
	 * vehicle needs to still be a vehicle: with nothing refreshed at all for a second, PX4 fails the
	 * takeoff mode over -- the requirements are read off the attitude and the rates -- and the fallback
	 * chain for a fixed wing with no usable fallback ends in termination, which leaves no cycle to
	 * observe at all. See `keepTheAttitudeAndRatesFresh()`.
	 */
	void letTheStandingRequestAgeOut()
	{
		const hrt_abstime deadline = hrt_absolute_time() + Phase5DisarmHandshake::kRequestMaxAgeUs + 250'000ull;

		while (hrt_absolute_time() < deadline) {
			vehicle.keepTheAttitudeAndRatesFresh();
			px4_usleep(kWaitRefreshUs);
		}
	}

	/** The request the boundary has on the topic, or the absent reading. */
	bool readRequest(phase5_disarm_handshake_request_s &out) { return vehicle.readRequest(out); }

	/** Commander's answer, or the absent reading. */
	bool readAck(phase5_disarm_handshake_ack_s &out) { return vehicle.readAck(out); }

	bool ackAccepts(const phase5_disarm_handshake_ack_s &ack, const phase5_disarm_handshake_request_s &request)
	{
		return ack.accepted
		       && ack.refusal == phase5_disarm_handshake_ack_s::REFUSAL_NONE
		       && ack.protocol_version == phase5_disarm_handshake_ack_s::PROTOCOL_VERSION
		       && ack.transaction_id == request.transaction_id
		       && ack.transaction_id != 0
		       && ack.armed_generation != 0
		       && ack.px4_boot_nonce == request.px4_boot_nonce
		       && ack.armed_session_id == request.armed_session_id;
	}

	std::string ackDetail(const phase5_disarm_handshake_ack_s &ack)
	{
		char buffer[256];
		std::snprintf(buffer, sizeof(buffer),
			      "accepted=%d refusal=%u transaction=%llu boot=0x%llx session=%llu generation=%llu",
			      (int)ack.accepted, (unsigned)ack.refusal, (unsigned long long)ack.transaction_id,
			      (unsigned long long)ack.px4_boot_nonce, (unsigned long long)ack.armed_session_id,
			      (unsigned long long)ack.armed_generation);
		return std::string(buffer);
	}
};

/**
 * A geometry Commander can accept, and nothing else, does not start the roll.
 *
 * This is the finding's core. The boundary's release gate is the last thing between an aligned vehicle
 * and the takeoff roll, and the vehicle here is in exactly the state the gate used to skip itself in:
 * airborne as far as the land detector is concerned, with `_landed` false. Everything else is
 * permissive -- the takeoff mode is selected, the controller is enabled, the geometry is valid and
 * names this flight, and Commander is armed, in the takeoff mode and has been shown the same geometry.
 *
 * One cycle. The boundary must hold: the takeoff controller's ramp frame, zero throttle, zero pitch,
 * wheel disabled and neutral. It must also *ask* -- the request on the topic naming the boot identity
 * and the armed session id the boundary published for itself -- so the hold is a boundary waiting for
 * an answer rather than a boundary that never got as far as asking.
 *
 * **Why the single cycle is the assertion.** A gate conditioned on the land detector's opinion is not
 * a weaker gate, it is an absent one: on this cycle there is no geometry check either (that gate is
 * conditioned on `_landed` too, deliberately, because ground alignment is what produces the handoff the
 * geometry is derived from and the alignment is allowed to roll), so `_runway_takeoff.init()` is
 * reached with nothing in front of it. One cycle is all it takes to open the roll, and the boundary
 * does not get a second chance to be careful.
 *
 * **Why that cycle is deterministic.** The hold is not a race with Commander's task. The cycle below
 * publishes the first verdict this flight has ever been shown, and the request standing when it does is
 * past the handshake's trust window, so the one thing that could have answered this cycle -- an
 * acceptance committed before it ran -- cannot exist, whatever order the two tasks run in. See
 * `letTheStandingRequestAgeOut()` for the argument.
 */
TEST_F(ReleaseOrderingFixture, a_matching_geometry_alone_never_starts_the_roll)
{
	takeOffPosition();

	const Flight flight = namedFlight();

	// The boundary has asked, and by the time the verdict appears below that ask is too old to admit.
	letTheStandingRequestAgeOut();

	const Cycle asked = cycle(flight);
	ASSERT_TRUE(asked.observed) << "the boundary published no frame pair in one cycle: " << asked.detail();

	EXPECT_TRUE(asked.held()) << "the boundary started the takeoff roll on the strength of a valid geometry, "
				  << "with no release from Commander: " << asked.detail();

	phase5_disarm_handshake_request_s request{};
	ASSERT_TRUE(readRequest(request)) << "the boundary never asked Commander, so a hold here would be a hold "
					  << "for the wrong reason";
	EXPECT_EQ(request.protocol_version, phase5_disarm_handshake_request_s::PROTOCOL_VERSION);
	EXPECT_EQ(request.px4_boot_nonce, kBootNonce) << "the request did not name this boot";
	EXPECT_EQ(request.armed_session_id, flight.armed_session_id)
			<< "the request did not name the armed session the boundary published for itself";
	EXPECT_NE(request.transaction_id, 0ull) << "the boundary asked under no transaction";

	// Not an equality, and deliberately so: a cycle publishes its request *before* its frames, so a
	// boundary cycle that runs between the fixture reading the frame pair and reading the request leaves
	// a request newer than the frames it is compared with. What this has to exclude is the other
	// direction -- a request older than the cycle under test, which would make the assertion above a
	// statement about a request this cycle never made.
	EXPECT_GE(request.timestamp, asked.stamp) << "the request on the topic predates the cycle under test";
}

/**
 * The confirmation the real Commander gives is what starts the roll, and it is not the asking.
 *
 * The same setup as above, taken through the boundary Commander really answers. Three things are
 * asserted together and none of them is enough alone:
 *
 *  - the first cycle -- the one the boundary asks on -- is a *hold*. The geometry is valid and names
 *    this flight, the takeoff mode is selected and Commander is armed in it, and the boundary has
 *    still not rolled, because nothing has answered it yet. That is the same teeth the scenario above
 *    has, exercised on the cycle the request is minted on.
 *  - Commander's answer, when it comes, is Commander's own: it carries an arm generation, which is a
 *    count only Commander keeps, and it names the transaction the boundary asked under, this boot and
 *    this armed session. That is the positive control -- the rig can release, so the holds around it
 *    are decisions rather than a boundary that can only ever refuse.
 *  - the roll opens on a cycle *later* than the acceptance. This is the ordering claim, and how the
 *    acceptance is obtained is what makes it an observation rather than a coincidence.
 *
 * **Why the acceptance is waited for between two cycles.** Commander decides on its own task, at its
 * own monitoring interval; the only thing this fixture places is when the boundary gets a cycle. So
 * Commander can commit the release in the gap between the fixture publishing its trigger and the
 * boundary running on it -- a gap of microseconds that no read taken before the trigger can close.
 * A fixture that read the answer only after each cycle would therefore be unable to tell "the boundary
 * read the acceptance and then rolled" from "the boundary rolled, and by the time the test looked there
 * was an acceptance on the topic", and would fail on the second interleaving for a reason that is not
 * a fault. Waiting for the acceptance *without driving the boundary* removes the ambiguity at the
 * source: from the moment the test has seen the acceptance, no commit is left to happen, so a roll on
 * any later cycle can only be one the boundary was entitled to. The wait is bounded well inside the
 * estimate's own freshness bound, so the vehicle is still the flying one the rest of the scenario
 * asserts about.
 *
 * The hold on the first cycle needs no such argument, because nothing can have been committed for it:
 * the ask Commander answers is minted *inside* that cycle, and the request standing when it starts is
 * past the handshake's trust window (`letTheStandingRequestAgeOut()`). What the scenario observes is
 * therefore an order the contract imposes rather than one the scheduler happened to produce.
 */
TEST_F(ReleaseOrderingFixture, the_confirmation_the_real_commander_gives_is_what_starts_the_roll)
{
	takeOffPosition();

	const Flight flight = namedFlight();

	// The ask that is still standing is older than the handshake admits, so nothing Commander can have
	// decided before this cycle is a release for it.
	letTheStandingRequestAgeOut();

	// Cycle one: the boundary asks. Nothing has answered yet, so this cycle has to be a hold.
	const Cycle asked = cycle(flight);
	ASSERT_TRUE(asked.observed) << "the boundary published no frame pair: " << asked.detail();
	ASSERT_TRUE(asked.held()) << "the boundary opened the takeoff roll on the cycle it asked on, before "
				  << "Commander could have answered it: " << asked.detail();

	phase5_disarm_handshake_request_s request{};
	ASSERT_TRUE(readRequest(request)) << "the boundary never asked Commander, so the hold above would be a hold "
					  << "for the wrong reason";
	EXPECT_EQ(request.protocol_version, phase5_disarm_handshake_request_s::PROTOCOL_VERSION);
	EXPECT_EQ(request.px4_boot_nonce, kBootNonce) << "the request did not name this boot";
	EXPECT_EQ(request.armed_session_id, flight.armed_session_id)
			<< "the request did not name the armed session the boundary published for itself";
	EXPECT_NE(request.transaction_id, 0ull) << "the boundary asked under no transaction";
	// `>=` for the reason given in the scenario above.
	EXPECT_GE(request.timestamp, asked.stamp) << "the request on the topic predates the cycle under test";

	// Commander's acceptance, waited for with the boundary left alone. See the scenario comment: this is
	// what makes the roll below attributable to an acceptance that already existed.
	phase5_disarm_handshake_ack_s accepted{};

	ASSERT_TRUE(wait_until([this, &request, &accepted] {
		phase5_disarm_handshake_ack_s candidate{};
		return readAck(candidate) && ackAccepts(candidate, request) && (accepted = candidate, true);
	}, kAcceptWaitUs)) << "Commander never accepted the boundary's request for this flight; request "
			   << "transaction=" << (unsigned long long)request.transaction_id
			   << " boot=0x" << std::hex << (unsigned long long)request.px4_boot_nonce
			   << std::dec << " session=" << (unsigned long long)request.armed_session_id;

	// The acceptance is about this flight, and it is Commander's own: the arm generation it carries is
	// a count only Commander keeps.
	EXPECT_EQ(accepted.transaction_id, request.transaction_id);
	EXPECT_EQ(accepted.armed_session_id, flight.armed_session_id);
	EXPECT_EQ(accepted.px4_boot_nonce, kBootNonce);
	EXPECT_NE(accepted.armed_generation, 0ull) << "the acceptance carries no arm generation, so it is not "
						   << "Commander's answer";

	Cycle rolling{};

	for (int i = 0; i < kMaxCycles && !rolling.rolling(); ++i) {
		const Cycle observed = cycle(flight);
		ASSERT_TRUE(observed.observed) << "the boundary published no frame pair on cycle " << i << ": "
					      << observed.detail();

		if (observed.rolling()) {
			rolling = observed;

		} else {
			EXPECT_TRUE(observed.held()) << "cycle " << i << " was neither a hold nor a roll: " << observed.detail();
		}
	}

	ASSERT_TRUE(rolling.rolling()) << "the roll never opened inside " << kMaxCycles
				       << " cycles of Commander's acceptance: " << rolling.detail();
	EXPECT_GT(rolling.stamp, accepted.timestamp)
			<< "the roll opened on a cycle stamped no later than the acceptance it needed";
}

/**
 * A refused installation never starts the roll, and the refusal is Commander's own answer.
 *
 * The geometry the boundary shows Commander names a *different* armed session -- the flight before --
 * while the boundary asks for its own. The verdict is valid, locked and complete; the only thing wrong
 * with it is which flight it is about, and the refusal is the point of the scenario rather than the
 * hold: a refusal on a topic Commander published is what separates "Commander said no" from "Commander
 * is not running", and an operator holding a takeoff has to be able to tell those apart.
 *
 * The reason Commander gives is the one its own binding produces, and it is worth stating exactly.
 * Before a session is installed, the flight Commander judges a request against is the one the geometry
 * names -- deliberately not the flight the request claims, because a binding taken from the claim is a
 * value compared with itself. So a request that names this flight while the geometry names another is
 * refused as one that does not match the flight being judged: `REFUSAL_NOT_ARMED`, whose token says
 * "does not match the current armed flight". What the scenario asserts is that the answer is
 * Commander's, is about this request, is not the deferral that a request Commander has merely not
 * committed yet receives, and is stable across every cycle the boundary holds for.
 */
TEST_F(ReleaseOrderingFixture, a_refused_installation_never_starts_the_roll)
{
	takeOffPosition();

	const Flight real = namedFlight();

	// The flight before: same boot, an armed session that is not this one. The verdict is valid, locked
	// and complete; the only thing wrong with it is which flight it is about.
	Flight foreign = real;
	foreign.armed_session_id = real.armed_session_id + 1;

	phase5_disarm_handshake_request_s request{};
	phase5_disarm_handshake_ack_s refused{};
	bool saw_refusal = false;

	for (int i = 0; i < kMaxCycles && !saw_refusal; ++i) {
		const Cycle observed = cycle(foreign);
		ASSERT_TRUE(observed.observed) << "the boundary published no frame pair on cycle " << i << ": "
					      << observed.detail();
		ASSERT_FALSE(observed.rolling()) << "the boundary started the takeoff roll on a geometry that names "
						 << "another flight: " << observed.detail();
		ASSERT_TRUE(observed.held()) << "cycle " << i << " was neither a hold nor a roll: " << observed.detail();

		phase5_disarm_handshake_ack_s candidate{};

		// Waited for rather than taken from the first cycle. `REFUSAL_DEFERRED` is not a refusal -- it is
		// Commander reporting that its own record had not moved yet -- and the boundary asks under one
		// transaction for as long as it waits, so an answer that is a refusal of this request is
		// distinguishable from one that is merely early.
		if (readRequest(request) && readAck(candidate) && candidate.timestamp != 0
		    && candidate.transaction_id == request.transaction_id
		    && candidate.refusal == phase5_disarm_handshake_ack_s::REFUSAL_NOT_ARMED) {
			refused = candidate;
			saw_refusal = true;
		}
	}

	ASSERT_TRUE(saw_refusal) << "Commander never refused the boundary's request for the flight its geometry "
				 << "did not name, so the hold cannot be attributed to an answer";
	EXPECT_EQ(refused.refusal, phase5_disarm_handshake_ack_s::REFUSAL_NOT_ARMED)
			<< "Commander refused for a reason other than the flight its own binding judges against: "
			<< ackDetail(refused);
	EXPECT_NE(refused.refusal, phase5_disarm_handshake_ack_s::REFUSAL_DEFERRED)
			<< "the only answer read was a deferral, which is not a refusal of this request";
	// And it refused *this flight's* request rather than answering about another: the refusal echoes the
	// identity it was asked with, so a refusal of somebody else's request cannot be read as this one's.
	EXPECT_EQ(refused.px4_boot_nonce, real.boot_nonce);
	EXPECT_EQ(refused.armed_session_id, real.armed_session_id);
}

/**
 * A confirmation that outlives the flight that asked for it never starts the roll.
 *
 * The gap between Commander answering and the boundary initializing is a real interval -- it is one
 * full cycle wide by construction, because the boundary reads the answer on the cycle after the one it
 * asked on -- and the flight can end inside it. Here it does: the vehicle is disarmed and re-armed
 * while an accepted answer for the previous armed session is still on the topic, and the boundary's
 * next cycle is the one that would otherwise use it.
 *
 * Three things are asserted, and they are the three the finding asks for:
 *
 *  - the boundary does not take it: the cycle after the change holds, and the armed session the
 *    boundary publishes for itself is no longer the one the answer names. The transaction it asks under
 *    has moved too, so the answer is not merely ignored but unreadable as an answer to the new request;
 *  - the hold is not staleness wearing the name of identity binding: the acceptance the boundary
 *    refused is compared against `kAcceptMaxAgeUs` *at* the cycle it refused it on -- the same bound
 *    the boundary applies -- so the answer was installable and the identity was the only thing that
 *    had changed;
 *  - and the boundary is not simply wedged: shown a geometry for the new flight, it accepts a *new*
 *    answer, and the roll opens -- under an answer that names the new flight and echoes the new
 *    transaction rather than the one the ended flight asked under.
 */
TEST_F(ReleaseOrderingFixture, a_confirmation_that_outlives_its_flight_never_starts_the_roll)
{
	takeOffPosition();

	const Flight first = namedFlight();

	// The standing ask is past the trust window here as well, so this cycle cannot be a roll on anything
	// Commander decided before it ran -- which is what makes the confirmation below one the boundary
	// asked for rather than one it raced with.
	letTheStandingRequestAgeOut();

	// One cycle: the boundary asks. Nothing has answered yet, so it is a hold.
	const Cycle asked = cycle(first);
	ASSERT_TRUE(asked.observed) << "the boundary published no frame pair: " << asked.detail();
	ASSERT_TRUE(asked.held()) << "the boundary opened the takeoff roll on the cycle it asked on, before "
				  << "Commander could have answered it: " << asked.detail();

	phase5_disarm_handshake_request_s first_request{};
	ASSERT_TRUE(readRequest(first_request)) << "the boundary never asked Commander, so the hold above would be "
						<< "a hold for the wrong reason";
	EXPECT_EQ(first_request.px4_boot_nonce, first.boot_nonce);
	EXPECT_EQ(first_request.armed_session_id, first.armed_session_id)
			<< "the boundary did not ask about the armed session it published for itself";

	// Commander's acceptance, waited for with the boundary left alone -- the mechanism is the one the
	// scenario above sets out. Here it is also what stages this scenario: the confirmation has to exist
	// *and* be unconsumed for the change below to land between the confirmation and the initialization,
	// and a boundary cycle driven while waiting is a cycle that can consume it. The loop this replaces
	// drove exactly that cycle, and a run in which Commander's commit landed first is a run the scenario
	// could no longer stage.
	phase5_disarm_handshake_ack_s stale{};

	ASSERT_TRUE(wait_until([this, &first_request, &stale] {
		phase5_disarm_handshake_ack_s candidate{};
		return readAck(candidate) && ackAccepts(candidate, first_request) && (stale = candidate, true);
	}, kAcceptWaitUs)) << "Commander never accepted a request for the first flight, so there is no "
			   << "confirmation for the change to outlive";
	EXPECT_EQ(stale.armed_session_id, first.armed_session_id)
			<< "the confirmation waited for is not about the flight that is about to end";

	// ---------------------------------------------------------------- the lifecycle change

	// Disarm, let the boundary see it, then re-select the takeoff mode and re-arm. The mode is selected
	// while disarmed because that is the production path a change into AUTO_TAKEOFF takes without a
	// passing preflight check; the takeoff mode is re-selected at all because a disarm resets
	// Commander's intended mode, so without it the boundary's next cycle would not reach the takeoff
	// controller. The cycles in between are the boundary's own: the armed session is minted on the arm
	// edge the module observes, so a change it never saw is not a change it can be asked about.
	vehicle.disarm();
	ASSERT_TRUE(wait_until([this] { return !vehicle.isArmed(); })) << "the commanded disarm never took";
	keepTheBoundaryRunning(1, first);
	vehicle.selectTakeoffMode();
	vehicle.arm();
	ASSERT_TRUE(wait_until([this] { return vehicle.isArmed(); })) << "the re-arm never took";
	ASSERT_TRUE(wait_until([this] { return vehicle.navState() == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF; }))
			<< "Commander never re-reported the takeoff mode after the new arm cycle (nav_state="
			<< (int)vehicle.navState() << ")";

	// The boundary's first cycle after the change, and the one the fault would be in. It mints the new
	// armed session on this cycle, and it reads the answer Commander committed for the flight before on
	// the same cycle. The verdict it is shown still names the flight that has ended -- the fixture has
	// nothing newer to publish yet, because the session id for the new flight is the boundary's own and
	// does not exist until this cycle mints it.
	const Cycle after_change = cycle(first);
	ASSERT_TRUE(after_change.observed) << "the boundary published no frame pair after the change: "
					   << after_change.detail();
	EXPECT_TRUE(after_change.held())
			<< "the boundary started the takeoff roll on a confirmation for a flight that has ended: "
			<< after_change.detail();

	phase5_disarm_handshake_request_s second_request{};

	const Flight second = vehicle.readFlight();
	ASSERT_TRUE(vehicle.readFlight().named()) << "the boundary published no armed session after the re-arm";
	EXPECT_NE(second.armed_session_id, first.armed_session_id)
			<< "the re-arm did not produce a new armed session, so this scenario is not about a flight change";

	// The point of this check: the boundary's hold above cannot be explained by the answer having gone
	// stale, because it had not. It is the acceptance the boundary refused, taken at the cycle it
	// refused it on, and the bound it is compared against is the same one the boundary applies.
	ASSERT_LT(after_change.stamp - stale.timestamp, Phase5DisarmHandshake::kAcceptMaxAgeUs)
			<< "the answer aged out before the boundary's next cycle, so this run does not isolate the "
			<< "identity binding from the freshness bound";
	EXPECT_EQ(stale.armed_session_id, first.armed_session_id)
			<< "the acceptance that was refused is not about the flight that has ended";

	ASSERT_TRUE(readRequest(second_request)) << "the boundary stopped asking after the change";
	EXPECT_EQ(second_request.armed_session_id, second.armed_session_id)
			<< "the boundary is still asking about the flight that has ended";
	EXPECT_NE(second_request.transaction_id, stale.transaction_id)
			<< "the boundary is asking under the transaction the stale answer belongs to, so the stale "
			<< "answer would be readable as an answer to the new request";

	// ---------------------------------------------------------------- and it is not wedged

	// A geometry for the new flight, so that a fresh request is one Commander can accept. What changes
	// is that a live answer arrives for the transaction the boundary is asking under now.
	bool rolled = false;
	phase5_disarm_handshake_ack_s fresh{};

	for (int i = 0; i < kMaxCycles && !rolled; ++i) {
		const Cycle observed = cycle(second);
		ASSERT_TRUE(observed.observed) << "the boundary published no frame pair on cycle " << i << ": "
					      << observed.detail();
		rolled = observed.rolling();

		if (!rolled) {
			EXPECT_TRUE(observed.held()) << "cycle " << i << " was neither a hold nor a roll: " << observed.detail();
		}

		if (readRequest(second_request) && readAck(fresh) && ackAccepts(fresh, second_request)) {
			EXPECT_NE(fresh.transaction_id, stale.transaction_id)
					<< "the answer that opened the roll is the one for the flight that ended";
		}
	}

	ASSERT_TRUE(rolled) << "the roll never opened for the new flight inside " << kMaxCycles
			    << " cycles, so the holds above cannot be told apart from a boundary that can only refuse";
	EXPECT_EQ(fresh.armed_session_id, second.armed_session_id)
			<< "the answer that opened the roll does not name the new flight";
}

/**
 * The release cannot outlive the arm cycle it was granted in, even when nothing about the *flight*
 * changed.
 *
 * The scenario before this one ends the flight an answer was for, and the identity the boundary
 * names moves with it -- so the answer is refused for naming a session that no longer exists. That is
 * one half of the binding and it is not the one this scenario is about, because the arm cycle and the
 * armed session are not the same fact. A disarm inside one armed life (a commanded disarm, a
 * kill-switch disarm the operator recovered from) ends the arm cycle the acceptance was granted in
 * while leaving every *name* on the topic exactly as it was: the mode manager mints its armed session
 * on the arm *edge* it observes, so a disarm mints nothing and clears nothing, and Commander's own
 * acceptance for the earlier cycle is gone the moment it disarms.
 *
 * So the vehicle here is disarmed, in the takeoff mode, in the geometry the answer was committed for,
 * with the acceptance still on the topic inside its trust window. Everything a handshake can check
 * about *what* the answer names still holds: the boot, the session id, the transaction and the
 * geometry are all this vehicle's. The only thing that has moved is the lifecycle fact the
 * acceptance is *about* -- and it is the one fact the answer cannot be asked about, because it is a
 * statement about the flight the answer was granted in rather than a claim inside the answer.
 *
 * The boundary must hold, and it must hold for that reason: the comparison below shows the
 * installation was still inside the trust window the boundary itself applies, so the hold cannot be
 * the window running out, and the identity check shows the flight the boundary names did not change,
 * so it cannot be the session binding either.
 *
 * The tail is the positive control, and it is what separates "the boundary refused an answer from a
 * cycle that has ended" from "the boundary refuses everything": Commander is armed again, and the
 * roll opens on an answer for the cycle the vehicle is in now.
 */
TEST_F(ReleaseOrderingFixture, a_confirmation_that_outlives_its_arm_cycle_never_starts_the_roll)
{
	takeOffPosition();

	const Flight first = namedFlight();

	// The release, installed the way the boundary really installs one: it asks, Commander answers,
	// and the roll opens. Nothing about this part is staged -- it is the ordinary successful
	// handshake, driven only until it has happened.
	hrt_abstime installed_stamp = 0;

	for (int i = 0; i < kMaxCycles && installed_stamp == 0; ++i) {
		const Cycle observed = cycle(first);
		ASSERT_TRUE(observed.observed) << "the boundary published no frame pair on cycle " << i << ": "
					      << observed.detail();

		if (observed.rolling()) {
			installed_stamp = observed.stamp;
		}
	}

	ASSERT_NE(installed_stamp, 0) << "the release was never installed inside " << kMaxCycles
				     << " cycles, so there is no installation for the disarm to outlive";
	ASSERT_EQ(vehicle.readFlight().armed_session_id, first.armed_session_id)
			<< "the flight the release was installed for is not the flight the boundary names";

	// ---------------------------------------------------------------- the lifecycle change

	// Disarm, and stay down -- the second half of the point. A re-arm would move the identity, and
	// this scenario is about the arm cycle rather than about the session id; the scenario after it is
	// the one where the boundary misses both edges.
	//
	// Every wait below publishes the attitude and the rates and no position, so the vehicle stays
	// flyable without being given a boundary cycle: the cycle below is the first since the change,
	// which is the cycle the fault would be in. See `keepTheAttitudeAndRatesFresh()`.
	const auto keep_it_flying_without_triggering_it = [this] { vehicle.keepTheAttitudeAndRatesFresh(); };

	vehicle.disarm();
	ASSERT_TRUE(wait_while_flying([this] { return !vehicle.isArmed(); },
				      keep_it_flying_without_triggering_it, kWaitUs))
			<< "the commanded disarm never took";

	// The takeoff mode is re-selected while disarmed because a disarm resets Commander's intended
	// mode, and the boundary dispatches on the nav state: without it the cycle below would never
	// reach the controller the gate is in, and the hold would be the absence of a mode rather than
	// the gate's answer.
	ASSERT_TRUE(wait_while_flying([this] {
		vehicle.selectTakeoffMode();
		return vehicle.navState() == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF;
	}, keep_it_flying_without_triggering_it, kWaitUs))
			<< "Commander never reported the takeoff mode while disarmed, so the boundary cannot "
			<< "reach the controller the gate is in and this scenario would prove nothing";

	// The boundary's first cycle since the disarm: disarmed, in the takeoff mode, in the geometry,
	// with the acceptance the earlier arm cycle was granted for still on the topic.
	const Cycle after_change = cycle(first);
	ASSERT_TRUE(after_change.observed) << "the boundary published no frame pair after the change: "
					   << after_change.detail();

	EXPECT_TRUE(after_change.held())
			<< "the boundary started the takeoff roll on a release the flight that asked for it had "
			<< "already ended -- the vehicle is disarmed: " << after_change.detail();

	// The premises of that hold, asserted rather than assumed. The installation was still inside the
	// trust window when the boundary reached the gate, and the flight the boundary names had not
	// moved: so the refusal is neither the window nor the session binding, and the arm cycle is the
	// only thing left that could be it.
	ASSERT_LT(after_change.stamp - installed_stamp, Phase5DisarmHandshake::kAcceptMaxAgeUs)
			<< "the installation lapsed before the boundary's next cycle, so this run does not "
			<< "isolate the arm cycle from the freshness bound";
	EXPECT_EQ(vehicle.readFlight().armed_session_id, first.armed_session_id)
			<< "the boundary's own name for the flight moved with the disarm, so this run does not "
			<< "isolate the arm cycle from the session binding";
	ASSERT_FALSE(vehicle.isArmed()) << "the vehicle is not disarmed, so this run does not stage a "
					<< "release that outlived the cycle it was granted in";

	// ---------------------------------------------------------------- and it is not wedged

	// Armed again, from where the scenario left it: still in the takeoff mode. The roll has to open
	// on an answer for the cycle this vehicle is in now, and that answer names the new arm cycle
	// because Commander answers from its own lifecycle.
	ASSERT_TRUE(wait_while_flying([this] { vehicle.arm(); return vehicle.isArmed(); },
				      [this] { vehicle.keepTheEstimateFresh(); }, kWaitUs))
			<< "the re-arm never took, so the boundary could not be shown an answer for a live flight";

	ASSERT_TRUE(wait_while_flying(
			    [this] { return vehicle.navState() == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF; },
			    [this] { vehicle.keepTheEstimateFresh(); }, kWaitUs))
			<< "Commander never re-reported the takeoff mode after the new arm cycle (nav_state="
			<< (int)vehicle.navState() << ")";

	// The new armed session, waited for rather than assumed: the identity moves on the arm edge the
	// module *observes*, so it takes a cycle of the module's own to appear.
	Flight second{};
	ASSERT_TRUE(wait_while_flying([this, &second, &first] {
		second = vehicle.readFlight();
		return second.named() && second.armed_session_id != first.armed_session_id;
	}, [this] { vehicle.keepTheEstimateFresh(); }, kWaitUs))
			<< "the boundary never minted a new armed session for the re-armed flight, so this run "
			<< "does not stage a change of arm cycle";

	bool rolled = false;

	for (int i = 0; i < kMaxCycles && !rolled; ++i) {
		const Cycle observed = cycle(second);
		ASSERT_TRUE(observed.observed) << "the boundary published no frame pair on cycle " << i << ": "
					      << observed.detail();
		rolled = observed.rolling();

		if (!rolled) {
			EXPECT_TRUE(observed.held()) << "cycle " << i << " was neither a hold nor a roll: " << observed.detail();
		}
	}

	ASSERT_TRUE(rolled) << "the roll never opened once the vehicle was armed again inside " << kMaxCycles
			    << " cycles, so the hold above cannot be told apart from a boundary that can only hold";
	EXPECT_EQ(vehicle.readFlight().armed_session_id, second.armed_session_id)
			<< "the roll did not open for the flight this vehicle is in now";
}

/**
 * The same ended release, and a boundary that was never told the vehicle changed at all.
 *
 * This is the missed-edge case, and it is the one an arm-*generation* comparison cannot see even when
 * it looks like it does: the mode manager mints its armed session on the arm edge it *observes*, from
 * the arming it reads on its own position-driven cycle. A disarm and a re-arm that happen entirely
 * between two of those cycles are, to the module, no change at all -- the same boot, the same session
 * id, the same record -- while Commander has been through two arm cycles and cleared its own
 * acceptance for the first of them on the way. A comparison against a generation the boundary cached
 * from its own answer therefore agrees with itself and refuses nothing.
 *
 * The disarm, the mode selection and the re-arm are the same production commands as in the scenario
 * above, and this process gives the module no position sample while they are in flight -- so the
 * boundary's next cycle is the first it gets since they began, which is what a mode manager whose
 * position trigger pauses, or whose cycle is descheduled across the change, really sees. The attitude
 * and the rates stay fresh throughout, because PX4 fails a mode over when they age out and a vehicle
 * that has been terminated is not a vehicle that missed an edge.
 *
 * One thing is staged, and it is the staging rather than the subject. The release gate is only
 * reachable with the takeoff roll closed (`_runway_takeoff.isInitialized()` false), and an
 * installation and a roll are minted in the same cycle -- the gate's own `init()` follows it -- so a
 * scenario that only installed one would go on to measure a roll that was already open, whatever the
 * release predicate answered. The roll is therefore closed first, and by the narrowest production
 * sequence there is: the navigator's current setpoint stops being a takeoff setpoint, `Run()`'s
 * dispatch reads the type and sees a cycle that is not a takeoff cycle, and the controller's own
 * `reset_takeoff_state()` runs. The vehicle stays armed, in the takeoff mode, in the same arm cycle,
 * so nothing about the flight changes and nothing but the roll is reset -- and the scenario asserts
 * the boundary's own name for the flight did not move across it.
 *
 * The boundary must hold on its first cycle back, and the assertions after the hold are what make it a
 * statement about the arm cycle rather than about anything else: the installation is still inside its
 * trust window, the vehicle really is armed again, and the flight the boundary names is *unchanged*.
 * The one fact that has moved is the stamp of the arm cycle Commander is in now, which the vehicle
 * publishes on `vehicle_status` independently of any answer -- so it is asserted to have moved before
 * the hold is asserted, and the hold is asserted to exist anyway.
 *
 * That the hold is the gate's answer, and not a roll that never closed, is what the two revisions say
 * together rather than what any single run says. The frame a continuing roll publishes has the wheel
 * enabled and a throttle off the ramp, and no release predicate can change that; this cycle's frame is
 * asserted to have neither. So a run of this scenario that holds is a run in which the gate was
 * reached, and a run that rolls is a run in which the gate answered -- on identical staging.
 *
 * Then the tail shows the boundary is not wedged: it re-asks, Commander answers for the arm cycle the
 * vehicle is in now, and the roll opens. The name it opens under is the one the boundary never
 * changed, which is the whole reason the answer's own account of the flight cannot catch this: the
 * binding that does is Commander's current lifecycle, read from `vehicle_status` rather than from the
 * message.
 */
TEST_F(ReleaseOrderingFixture, a_confirmation_from_a_cycle_the_boundary_never_saw_never_starts_the_roll)
{
	takeOffPosition();

	const Flight first = namedFlight();

	// The release, installed exactly as in the scenario above: the ordinary successful handshake.
	hrt_abstime installed_stamp = 0;

	for (int i = 0; i < kMaxCycles && installed_stamp == 0; ++i) {
		const Cycle observed = cycle(first);
		ASSERT_TRUE(observed.observed) << "the boundary published no frame pair on cycle " << i << ": "
					      << observed.detail();

		if (observed.rolling()) {
			installed_stamp = observed.stamp;
		}
	}

	ASSERT_NE(installed_stamp, 0) << "the release was never installed inside " << kMaxCycles
				     << " cycles, so there is no installation for the change to outlive";

	// The arm cycle the installation was granted in, as the vehicle publishes it. This is the fact
	// the scenario is about, so it is read from the topic Commander owns rather than from the answer.
	const uint64_t installed_arm_edge = vehicle.armedSinceUs();

	ASSERT_NE(installed_arm_edge, 0) << "Commander published no arm timestamp for the flight the "
					<< "release was installed in, so this run cannot tell one arm cycle from "
					<< "the next";

	// ------------------------------------------------------------------ closing the roll

	// The gate below sits behind `!_runway_takeoff.isInitialized()`, and this fixture's install is the
	// production one -- the gate's `init()` runs in the same cycle it installs -- so the roll has to be
	// closed before the gate can be asked anything again. The navigator's setpoint stops being a takeoff
	// setpoint for as long as it takes `Run()` to dispatch on that: the controller's own
	// `reset_takeoff_state()` is the reset, and the vehicle keeps its nav state, its arming and its arm
	// cycle throughout. See `publishCruiseSetpoint()`.
	//
	// Several turns, because the boundary's position trigger is rate limited on the topic itself and a
	// sample inside that window is not a late cycle but an unseen one -- the same reason every wait in
	// this file republishes. What is asserted after it is what the staging needs: that this was not a
	// change of flight.
	for (int turn = 0; turn < 8; ++turn) {
		vehicle.publishCruiseSetpoint();
		vehicle.keepTheEstimateFresh();
		px4_usleep(kWaitRefreshUs);
	}

	ASSERT_EQ(vehicle.readFlight().armed_session_id, first.armed_session_id)
			<< "the boundary minted a new session while the roll was being closed, so the change "
			<< "staged below would not be one the module never saw";

	// ---------------------------------------------------------------- the change the module misses

	// Every wait below keeps the attitude and the rates fresh and publishes no position, so the mode
	// manager's position-driven cycle never runs: the arm edge and the disarm edge in between are
	// both edges it does not see. See `keepTheAttitudeAndRatesFresh()`.
	const auto keep_it_flying_without_triggering_it = [this] { vehicle.keepTheAttitudeAndRatesFresh(); };

	vehicle.disarm();
	ASSERT_TRUE(wait_while_flying([this] { return !vehicle.isArmed(); },
				      keep_it_flying_without_triggering_it, kWaitUs))
			<< "the commanded disarm never took";

	ASSERT_TRUE(wait_while_flying([this] {
		vehicle.selectTakeoffMode();
		return vehicle.navStateIntention() == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF;
	}, keep_it_flying_without_triggering_it, kWaitUs))
			<< "Commander never took the takeoff mode command";

	ASSERT_TRUE(wait_while_flying([this] { vehicle.arm(); return vehicle.isArmed(); },
				      keep_it_flying_without_triggering_it, kWaitUs))
			<< "the re-arm never took";

	ASSERT_TRUE(wait_while_flying(
			    [this] { return vehicle.navState() == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF; },
			    keep_it_flying_without_triggering_it, kWaitUs))
			<< "Commander never reported the takeoff mode after the missed change";

	// The new arm cycle, waited for on the topic rather than inferred from the commands above: the
	// stamp is Commander's own and is published on `vehicle_status`, so waiting for it is what makes
	// the missed edge a staged fact rather than a hope about timing.
	ASSERT_TRUE(wait_while_flying([this, &installed_arm_edge] {
		const uint64_t edge = vehicle.armedSinceUs();
		return edge != 0 && edge != installed_arm_edge;
	}, keep_it_flying_without_triggering_it, kWaitUs))
			<< "Commander never published a new arm timestamp, so the vehicle did not pass through "
			<< "an arm cycle the boundary missed";

	// The boundary's first cycle since before the change. To the module nothing has happened: the same
	// boot, the same armed session, the same record -- it minted nothing and cleared nothing, because
	// it saw neither edge.
	const Cycle after_change = cycle(first);
	ASSERT_TRUE(after_change.observed) << "the boundary published no frame pair after the change: "
					   << after_change.detail();

	EXPECT_TRUE(after_change.held())
			<< "the boundary started the takeoff roll on a release granted in an arm cycle the "
			<< "vehicle has since been disarmed and re-armed out of, without the boundary ever seeing "
			<< "either edge: " << after_change.detail();

	// The premises, asserted rather than assumed: the installation was still inside its trust window,
	// the vehicle is armed again, and the boundary's own name for the flight never moved -- so the
	// hold is neither the freshness bound nor the session binding, and the arm cycle is what is left.
	ASSERT_LT(after_change.stamp - installed_stamp, Phase5DisarmHandshake::kAcceptMaxAgeUs)
			<< "the installation lapsed before the boundary's next cycle, so this run does not "
			<< "isolate the arm cycle from the freshness bound";
	ASSERT_TRUE(vehicle.isArmed()) << "the vehicle is not armed, so this run does not stage a release "
				       << "that outlived the arm cycle it was granted in";
	EXPECT_EQ(vehicle.readFlight().armed_session_id, first.armed_session_id)
			<< "the boundary's own name for the flight moved, so this run does not stage a change "
			<< "the module never saw";

	// ---------------------------------------------------------------- and it is not wedged

	// The boundary re-asks -- under a fresh transaction, because the release it held lapsed and a
	// lapsed answer is not the answer to a new request -- and Commander answers for the arm cycle the
	// vehicle is in *now*, which is the only lifecycle fact either side can name. The roll opening here
	// is the control: the hold above is a refusal of one specific answer rather than an inability to
	// ever take a release.
	bool rolled = false;

	for (int i = 0; i < kMaxCycles && !rolled; ++i) {
		const Cycle observed = cycle(first);
		ASSERT_TRUE(observed.observed) << "the boundary published no frame pair on cycle " << i << ": "
					      << observed.detail();
		rolled = observed.rolling();

		if (!rolled) {
			EXPECT_TRUE(observed.held()) << "cycle " << i << " was neither a hold nor a roll: " << observed.detail();
		}
	}

	ASSERT_TRUE(rolled) << "the roll never opened inside " << kMaxCycles << " cycles, so the hold above "
			    << "cannot be told apart from a boundary that can only hold";
	// And the name is still the one the boundary never changed, on purpose: this flight's disarm and
	// re-arm were both invisible to it, so the identity the roll opens under is the one it minted
	// before either happened. That is the residual the arm-cycle binding exists to cover -- the name
	// cannot be the check, because on this path it never moves.
	EXPECT_EQ(vehicle.readFlight().armed_session_id, first.armed_session_id)
			<< "the boundary minted a session across the missed change, so this run did not stage an "
			<< "edge the module never saw";
}

