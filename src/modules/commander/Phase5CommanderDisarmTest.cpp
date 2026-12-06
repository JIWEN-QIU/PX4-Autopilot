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
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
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
 * @file Phase5CommanderDisarmTest.cpp
 *
 * The landing auto-disarm branch, executed inside the real Commander.
 *
 * **What this test is for.** `test/phase5_commander_disarm_test.py` executes the Commander-side
 * *policy* -- `Phase5DisarmAcceptance`, the admission, the clears -- and the production `Hysteresis`
 * that drives the preflight window. What it cannot execute is the branch that consumes the policy:
 * the order of the tests in `Commander::handleAutoDisarm()`, which of the two parameters owns which
 * phase, and the fact that the approval is re-checked against a still-armed, still-landed vehicle in
 * the same cycle it is acted on. Those are statements about the module, and the module is what this
 * file runs.
 *
 * **How it runs it.** The real PX4 runtime is brought up (`hrt`, the work queues, the queue manager),
 * the real entry point `commander_main()` starts the real `Commander` on its own task, and every input
 * the branch reads is published on the topic the vehicle publishes it on: `vehicle_land_detected` for
 * the landed state, `vehicle_command` for the arm, `phase5_disarm_handshake_request` and
 * `phase5_rollout_status` for the Phase 5 session. Nothing is stubbed and no field is written
 * directly, so the sequence a scenario drives is a sequence a vehicle can produce.
 *
 * **Arming.** A forced arm is issued as an *internal* command (`param2 = 21196`), which is the one
 * form `Commander::arm()` accepts with `run_preflight_checks == false`. That is deliberate and is not
 * a shortcut around the subject of the test: what is under test is the auto-disarm branch, and a
 * scenario that had to satisfy the health-and-arming checks first would be a test of the checks. The
 * arm still goes through the production command handler, the production transition and the production
 * `actuator_armed` publication.
 *
 * **One process per scenario.** The Commander task and its parameters are process-global, and every
 * scenario needs them in a known state, so each is launched with `--gtest_filter` in its own process
 * by `test/phase5_commander_disarm_integration_test.py`. The wrapper lists the scenarios and compares
 * the list against what the binary actually declares, so a scenario that was written and never run
 * cannot look like one that passed.
 *
 * **What it covers.** Twenty-two scenarios, one process each: the stock landing dwell with no session
 * at all; a vehicle that arms already landed and never takes off; the preflight inaction window on its
 * own, with a Phase 3 alignment holding it open, with an alignment frame that is only being
 * republished, and with a new alignment on a new arm cycle; a deferring rollout holding the landing
 * dwell until it approves the stop; a rollout that goes silent, which must not hand the dwell back; a
 * rollout that reports its own stop as unmeasurable; a rollout whose approval names another release or
 * rests on a sample that is no longer current; a status naming another flight, which holds the session
 * however long it stands, and the same status naming this flight, which ends it and restarts the
 * landing dwell rather than releasing an expired one; the release answered with both auto-disarms
 * disabled; and the kill switch and a commanded disarm, which must both reach the vehicle through an
 * active hold; and, on one flight, which of two ground-release transactions the landing auto-disarm is
 * actually bound to, driven through the order the requests arrive in rather than the order their
 * attempts were made. The parameters each scenario relies on are written, read back and asserted, because a scenario
 * that believed it had moved a threshold and had not would be a scenario about the shipped defaults
 * under another name.
 *
 * **What this file does not claim.** It does not fly the vehicle: the takeoff latch is driven the way
 * the land detector drives it (a `landed == false` report while armed), not by a navigator flying a
 * takeoff. It does not exercise the mode manager or the ground-release boundary -- that is
 * `test/phase5_navigator_landing_binding_test.py`, which runs the real `FixedWingModeManager`. It
 * additionally reaches the real `_mission_in_progress` gate in four scenarios: normal uORB mission,
 * navigation and control inputs establish health before a public mode request, and Commander-published
 * AUTO_MISSION is asserted. Stop-before-finish, finish-before-stop, stale approval and stock dwell are
 * tested without writing private state. It does not physically fly Navigator or prove the complete
 * Manager-to-Commander runtime chain. Green here is a statement about the Commander branch only.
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
// platform-common header that carries `work_queues_init()`. Both threads are needed, so both headers
// are.
#include <hrt_work.h>

#include <parameters/param.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/action_request.h>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/ground_alignment_status.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/phase5_disarm_handshake_ack.h>
#include <uORB/topics/phase5_disarm_handshake_request.h>
#include <uORB/topics/phase5_landing_target.h>
#include <uORB/topics/phase5_rollout_status.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/mission_result.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/telemetry_status.h>
#include <uORB/topics/failsafe_flags.h>
#include <uORB/topics/vehicle_status.h>

#include <cstring>
#include <functional>

// The protocol itself, for the one thing this file cannot restate: how a transaction is derived from
// an identity and an attempt. A scenario that invented its own formula would be publishing requests
// the production boundary never sends, and the refusal it then observed would be about the test.
#include "../fw_mode_manager/runway_takeoff/Phase5DisarmHandshake.h"

// The policy, for the same reason and one more: the confirmation window is a bound this file has to
// measure against, and a scenario that restated the number would be asserting about its own copy of
// it. The policy is not executed here -- the module executes it -- but its timings are the module's
// timings, and reading them from the header is what keeps the two from drifting.
#include "Phase5DisarmAcceptance.h"

namespace
{

// The production entry point, exactly as the shell command table names it.
extern "C" __EXPORT int commander_main(int argc, char *argv[]);

// The forced-arm magic, from the MAVLink specification: `param2` of `MAV_CMD_COMPONENT_ARM_DISARM`
// set to this asks for the checks to be skipped. The same constant the command handler compares.
constexpr float kForceArmMagic = 21196.f;

// Long enough for the Commander task to take several of its cycles on a loaded test machine -- its
// loop period is a fraction of a second -- and short enough that a branch which is never going to run
// fails the scenario instead of hanging the suite.
constexpr uint64_t kWaitUs = 5'000'000ull;

// The dwell the scenarios arm the stock landing auto-disarm with. Short, because a scenario that
// waited out the shipped two seconds would spend most of its time proving that time passes; the
// question is which branch runs, not how long it is.
constexpr float kShortLandingDwellSeconds = 0.4f;

// The preflight window the Phase 3 scenario arms. Short for the same reason, and long enough that
// the reach of the ordinary window is unambiguous against the cycle time of the Commander task.
constexpr float kShortPreflightDwellSeconds = 1.0f;

// The other flight the session-identity scenario names. The same boot nonce, because the armed session
// id is a per-process counter that restarts at one, so a different boot naming the same number is the
// ordinary case rather than a mismatch -- and a session id of its own, which is the whole of what
// distinguishes one flight of this vehicle from the next. The pair the policy harness's mismatch
// checks use, so the two suites are naming one situation rather than two similar ones.
constexpr uint64_t kOtherFlightSessionId = 42;

// How much earlier than the earliest sound disarm a measured disarm may be and still count. It is an
// allowance for reading the arm flag on a poll, not a tolerance on the property: a dwell inherited
// from before the clear would put the disarm a full dwell plus the confirmation window early, which is
// many times this, and the assertion says which of the two happened.
constexpr uint64_t kDisarmTimingSlackUs = 100'000;

/**
 * One Phase 5 flight, named the way the topics name it.
 *
 * Nothing here is derived from anything Commander keeps: the boot nonce and the armed session id are
 * the publisher's own, and Commander's only job is to notice that the same pair names the geometry,
 * the request and every later status. The transaction is the identity of the *attempt*, which is why
 * it is derived here rather than counted -- two attempts at one flight are two transactions, and a
 * rebuilt vehicle asking again is not a repeat.
 */
struct Session {
	uint64_t boot_nonce{0x5A5A1234ABCD0001ull};
	uint64_t session_id{41};

	// Which attempt at this release the request below is, as the boundary counts it. Zero is the first
	// attempt and a legitimate value, not "unset". It travels beside the transaction because the id
	// alone carries no order -- it is a one-way function of the flight and the attempt -- so a
	// receiver already holding an installation cannot tell a later attempt from an earlier one by
	// looking at the id, and the topic the request arrives on is latest-value. Without the counter the
	// binding would move to whichever request happened to arrive last.
	uint32_t attempt{0};

	runwaytakeoff::Phase5DisarmHandshake::Identity identity() const
	{
		return runwaytakeoff::Phase5DisarmHandshake::Identity{boot_nonce, session_id};
	}

	/**
	 * Another flight of the same vehicle boot.
	 *
	 * The identity is not a field a scenario may simply overwrite: the transaction is derived from it
	 * at construction, so a `Session` whose nonce or id is assigned afterwards carries a transaction
	 * derived from the identity it used to have -- a message that is malformed in a way no scenario
	 * meant to write. Constructing the flight from its identity is what keeps the two agreeing, and it
	 * is a named step rather than three lines in a scenario because the invariant belongs to this
	 * struct.
	 */
	static Session anotherFlight(const uint64_t boot_nonce, const uint64_t session_id)
	{
		Session session;
		session.boot_nonce = boot_nonce;
		session.session_id = session_id;
		session.transaction = session.transactionFor(session.attempt);
		return session;
	}

	// The transaction the *protocol* requires for an attempt: the boundary derives it this way, so a
	// request whose id is anything else is refused rather than installed. Derived rather than counted
	// because two attempts at one flight are two transactions, and a rebuilt vehicle asking again is
	// not a repeat.
	uint64_t transactionFor(uint32_t which) const
	{
		return runwaytakeoff::Phase5DisarmHandshake::transactionFor(identity(), which);
	}

	uint64_t transaction{transactionFor(attempt)};

	bool names(const uint64_t other_boot, const uint64_t other_session) const
	{
		return other_boot == boot_nonce && other_session == session_id;
	}
};

/**
 * The PX4 runtime, brought up out of the same parts a real PX4 process brings it up from.
 *
 * `gtest_functional_main` initialises uORB and parameters but starts no threads, and the Commander
 * task needs more than that to run at all. Each part is needed for a different reason:
 *
 *  - `hrt_init()`                      the hrt callout queue and its lock, which is what an hrt
 *                                      deadline is entered into;
 *  - `work_queues_init()`              the `hpwork`/`lpwork` threads. On posix there is no timer
 *                                      interrupt, so `hrt_call_every` is serviced by a simulated ISR
 *                                      posted to the high-priority work queue;
 *  - `hrt_work_queue_init()`           the dedicated `wkr_hrt` thread that runs those callouts;
 *  - `px4::WorkQueueManagerStart()`    the real work queue manager and its threads.
 *
 * Called once per process, before the module is started. A false return means the runtime did not come
 * up, and a scenario that proceeded without it would be testing a module that can never be scheduled
 * -- so every scenario asserts it.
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
 * The module's command line, driven through the production entry point and nothing else.
 *
 * The argv array is null-terminated because it has to be: `px4_task_spawn_cmd()` walks it until it
 * meets a null, so an array that ends at the last argument has it reading past the end. That is a
 * fact about the production call, not a style choice -- the terminator is part of the interface a
 * module's entry point is given.
 */
int module_command(const char *command)
{
	char arg0[] = "commander";
	char arg1[32];
	strncpy(arg1, command, sizeof(arg1) - 1);
	arg1[sizeof(arg1) - 1] = '\0';
	char *argv[] = {arg0, arg1, nullptr};

	return commander_main(2, argv);
}

int start_module() { return module_command("start"); }
int stop_module() { return module_command("stop"); }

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

// How often a scenario re-publishes a topic it needs kept fresh. Well inside every bound the module
// applies to one -- the rollout status is the tightest at half a second -- and slow enough that the
// Commander task gets several of its own cycles between publications.
constexpr uint64_t kRefreshPeriodUs = 20'000;

/**
 * Wait for a condition while a publisher keeps a topic current.
 *
 * This is not a convenience. A Phase 5 rollout status is only read as an accountable statement while
 * it is fresh, so a scenario that published it once and then sat in a bare wait would be testing the
 * vehicle that went quiet, not the one it meant to describe -- and it would be testing it by
 * accident. The refresh is therefore part of the wait and not something a scenario can forget.
 *
 * Returns whether the condition held, at the deadline as well as before it, so a caller can assert on
 * the negative -- "this never became true" -- without the deadline itself being the answer.
 */
bool wait_while_refreshing(const std::function<bool()> &condition, const std::function<void()> &refresh,
			   uint64_t timeout_us)
{
	const hrt_abstime deadline = hrt_absolute_time() + timeout_us;

	while (hrt_absolute_time() < deadline) {
		if (refresh) {
			refresh();
		}

		if (condition()) {
			return true;
		}

		px4_usleep(kRefreshPeriodUs);
	}

	return condition();
}

/**
 * Set a parameter and tell the running module about it, the way the parameter system does.
 *
 * The write is read back and asserted rather than assumed. A scenario that believed it had moved a
 * parameter and had not would be a scenario about the shipped defaults wearing the name of one about
 * a threshold -- and it would pass, because the shipped defaults disarm too, just on a different
 * clock. The readback is what makes the parameter the subject of the scenario instead of the
 * scenario's own assumption.
 *
 * The notification is sent through a publisher that outlives the call, because the notification *is*
 * the advertisement. A publication that lives only for the length of this function is unadvertised
 * when it returns, and a subscriber that finds the topic gone does not report an update it might have
 * missed -- so the module would go on reading the values it read at startup while the store held the
 * new ones, and every scenario would quietly be about the shipped defaults. One publisher for the
 * process, then, exactly as the parameter system has.
 */
void set_param(const char *name, float value)
{
	static uORB::Publication<parameter_update_s> updates{ORB_ID(parameter_update)};

	param_t handle = param_find(name);
	ASSERT_NE(handle, PARAM_INVALID) << name << " is not a parameter in this build";
	ASSERT_EQ(param_set(handle, &value), PX4_OK) << name << " refused the write";

	float written = NAN;
	ASSERT_EQ(param_get(handle, &written), PX4_OK) << name << " could not be read back";
	ASSERT_FLOAT_EQ(written, value) << name << " did not keep the value it was given";

	parameter_update_s message{};
	message.timestamp = hrt_absolute_time();
	updates.publish(message);
}

/**
 * What the rollout measured about the stop its approval rests on.
 *
 * The defaults are the message a rollout that has genuinely measured a stop sends: the aircraft on
 * the ground, a valid sample taken this instant, at rest. A scenario that wants the approval refused
 * therefore has to name the one field that is wrong, which is what makes each such scenario a
 * statement about that field rather than about the arrangement around it. Declared beside `Aircraft`
 * rather than inside it because a default argument for a nested type is not complete until the
 * enclosing class is.
 */
struct StopSample {
	bool landed{true};
	bool speed_valid{true};
	float ground_speed_m_s{0.f};
	// How old the sample's own stamp is at publication. Zero is a sample taken this cycle; anything at
	// or beyond the bound Commander re-validates against is a claim about a moment the vehicle has
	// left, which is the one way a perfectly fresh status can rest on a sample that is not.
	uint64_t age_us{0};
};

/**
 * The aircraft, as far as Commander can tell.
 *
 * Every publication here is an input a real vehicle supplies and every subscription is something
 * Commander says back. The point of the struct is that no test writes a Commander field: the landed
 * estimate is published on the land detector's topic, the arm is requested on the command topic, and
 * the answer is read off `actuator_armed`.
 */
struct Aircraft {
	uORB::Publication<vehicle_command_s> command{ORB_ID(vehicle_command)};
	uORB::Publication<vehicle_land_detected_s> land{ORB_ID(vehicle_land_detected)};
	uORB::Publication<action_request_s> action{ORB_ID(action_request)};
	uORB::Publication<ground_alignment_status_s> alignment{ORB_ID(ground_alignment_status)};
	uORB::Publication<phase5_landing_target_s> landing_target{ORB_ID(phase5_landing_target)};
	uORB::Publication<phase5_disarm_handshake_request_s> release_request{ORB_ID(phase5_disarm_handshake_request)};
	uORB::Publication<phase5_rollout_status_s> rollout{ORB_ID(phase5_rollout_status)};
	uORB::Publication<mission_result_s> mission_mission_result{ORB_ID(mission_result)};
	uORB::Publication<vehicle_local_position_s> mission_vehicle_local_position{ORB_ID(vehicle_local_position)};
	uORB::Publication<vehicle_global_position_s> mission_vehicle_global_position{ORB_ID(vehicle_global_position)};
	uORB::Publication<vehicle_attitude_s> mission_vehicle_attitude{ORB_ID(vehicle_attitude)};
	uORB::Publication<vehicle_angular_velocity_s> mission_vehicle_angular_velocity{ORB_ID(vehicle_angular_velocity)};
	uORB::Publication<manual_control_setpoint_s> mission_manual_control_setpoint{ORB_ID(manual_control_setpoint)};
	uORB::Publication<telemetry_status_s> mission_telemetry_status{ORB_ID(telemetry_status)};
	uORB::Subscription mission_health{ORB_ID(failsafe_flags)};
	uORB::Subscription armed{ORB_ID(actuator_armed)};
	uORB::Subscription status{ORB_ID(vehicle_status)};
	uORB::Subscription release_ack{ORB_ID(phase5_disarm_handshake_ack)};
	uORB::Subscription land_readback{ORB_ID(vehicle_land_detected)};

	/**
	 * The release this flight's rollout is talking about, as Commander's own answer named it.
	 *
	 * The mode manager does not invent either half: the transaction is the one it asked under and the
	 * generation is Commander's arm-cycle count, which it can only learn from the acceptance. Both are
	 * stamped on every later status, because `disarm_ready` on its own is a bool that every attempt on
	 * this boot also wrote -- so an approval has to say *which* release it is approving. `admitSession`
	 * fills these in off the answer; a scenario about an approval from another attempt, another arm
	 * cycle or no release at all overwrites them for its own length.
	 */
	uint64_t release_transaction{0};
	uint64_t release_generation{0};

	/**
	 * The alignment frame's own count of accepted requests, carried across the publications a scenario
	 * makes so a refresh loop advances it the way a live alignment does. See `reportAlignmentActive`.
	 */
	uint64_t alignment_sequence{0};

	void reportLanded(bool landed)
	{
		vehicle_land_detected_s message{};
		message.timestamp = hrt_absolute_time();
		message.landed = landed;
		land.publish(message);
	}

	/**
	 * The validated landing geometry, on the topic Commander re-reads it from.
	 *
	 * The identity is on it because Commander checks it: a valid verdict from the flight before is
	 * still a valid verdict, and the only thing that says it is about *this* flight is that it names
	 * it. A request cannot supply this -- it is read from the same topic the boundary validated the
	 * release against -- so a scenario that wants a session has to publish both.
	 */
	void announceGeometry(const Session &session)
	{
		phase5_landing_target_s message{};
		message.timestamp = hrt_absolute_time();
		message.protocol_version = phase5_landing_target_s::PROTOCOL_VERSION;
		message.valid = true;
		message.enabled = true;
		message.px4_boot_nonce = session.boot_nonce;
		message.armed_session_id = session.session_id;
		landing_target.publish(message);
	}

	/**
	 * The ground release asking Commander to install the suppression for this flight.
	 *
	 * `attempt` is the requester's own count of which attempt the transaction derives, and it is
	 * stamped because the protocol requires the pair to agree: the id is a one-way function of the
	 * flight and the attempt, so Commander cannot recover the attempt from it and cannot order two ids
	 * against each other. A scenario that publishes an id without its attempt is refused -- correctly,
	 * and the scenarios that want an *incoherent* request say so by passing a mismatched pair.
	 */
	void askForRelease(const Session &session, uint64_t transaction, uint32_t attempt = 0)
	{
		phase5_disarm_handshake_request_s message{};
		message.timestamp = hrt_absolute_time();
		message.protocol_version = phase5_disarm_handshake_request_s::PROTOCOL_VERSION;
		message.transaction_id = transaction;
		message.attempt = attempt;
		message.px4_boot_nonce = session.boot_nonce;
		message.armed_session_id = session.session_id;
		release_request.publish(message);
	}

	/**
	 * Commander's answer, or the absence of one.
	 *
	 * Read rather than inferred: the answer carries the transaction it belongs to and the arm
	 * generation Commander bound it to, so this is the one place a scenario can see that the session
	 * it is about to rely on was actually installed, and for which attempt.
	 */
	bool releaseAccepted(const Session &session, uint64_t transaction)
	{
		phase5_disarm_handshake_ack_s message{};

		if (!release_ack.copy(&message)) {
			return false;
		}

		const bool accepted = message.accepted
				      && message.refusal == phase5_disarm_handshake_ack_s::REFUSAL_NONE
				      && message.protocol_version == phase5_disarm_handshake_ack_s::PROTOCOL_VERSION
				      && message.transaction_id == transaction
				      && message.armed_generation != 0
				      && session.names(message.px4_boot_nonce, message.armed_session_id);

		if (accepted) {
			// The release is installed, and this is what was installed: the boundary asks under a
			// transaction and Commander answers with its own arm cycle beside it. Every later status
			// carries the pair, because that is the only thing on the topic that tells one
			// `disarm_ready` from another.
			release_transaction = message.transaction_id;
			release_generation = message.armed_generation;
		}

		return accepted;
	}

	/**
	 * What Commander answered about one particular transaction, read whether or not it was an
	 * acceptance.
	 *
	 * `releaseAccepted` answers a yes/no about the installation, which is what most scenarios need.
	 * This answers *which answer* came back, and it exists for the refusal the protocol gained in the
	 * rework: a request whose transaction is not the one its own attempt derives, or is not later than
	 * the one already installed, is answered `REFUSAL_TRANSACTION_ORDER` -- and a scenario that could
	 * only tell "accepted" from "not accepted" could not distinguish that from a deferral, a refusal
	 * to answer at all, or a Commander that never read the request.
	 */
	bool answerFor(uint64_t transaction, uint8_t &refusal_out, bool &accepted_out)
	{
		phase5_disarm_handshake_ack_s message{};

		if (!release_ack.copy(&message) || message.transaction_id != transaction) {
			return false;
		}

		refusal_out = message.refusal;
		accepted_out = message.accepted;
		return true;
	}

		/**
	 * The release installed for one particular attempt, and the transaction that names it.
	 *
	 * `admitSession` always uses attempt zero, which is the boundary's first ask and the ordinary
	 * case. The ordering scenarios below need two releases on one flight, so they need to choose the
	 * attempt -- and they need the transaction back, because the id is derived and not chosen.
	 */
	uint64_t admitAttempt(const Session &session, uint32_t attempt)
	{
		const uint64_t transaction = session.transactionFor(attempt);

		EXPECT_TRUE(wait_until([this, &session, transaction, attempt] {
			announceGeometry(session);
			askForRelease(session, transaction, attempt);
			return releaseAccepted(session, transaction);
		})) << "the release for attempt " << attempt << " was never installed";

		return transaction;
	}

	/** What the rollout says about itself this cycle, on the topic Commander reads it from. */
	void reportRollout(const Session &session, bool session_active, bool defer_disarm, bool disarm_ready,
			   bool stop_evidence_alarm = false, const StopSample &stop = StopSample{})
	{
		phase5_rollout_status_s message{};
		message.timestamp = hrt_absolute_time();
		message.protocol_version = phase5_rollout_status_s::PROTOCOL_VERSION;
		message.enabled = true;
		message.session_active = session_active;
		message.defer_disarm = defer_disarm;
		message.disarm_ready = disarm_ready;
		message.stop_evidence_alarm = stop_evidence_alarm;
		message.px4_boot_nonce = session.boot_nonce;
		message.armed_session_id = session.session_id;
		// The stop the approval rests on, reported as the publisher measured it rather than as a
		// summary of it. Commander re-validates all four of these against its own copy of the bounds
		// before it acts, so a status that skips them is a status whose approval is refused.
		message.landed = stop.landed;
		message.speed_valid = stop.speed_valid;
		message.ground_speed_m_s = stop.ground_speed_m_s;
		message.speed_sample_us = message.timestamp > stop.age_us ? message.timestamp - stop.age_us : 0;
		message.speed_age_us = message.timestamp - message.speed_sample_us;
		// ... and which release this is an approval of.
		message.disarm_transaction_id = release_transaction;
		message.disarm_armed_generation = release_generation;
		rollout.publish(message);
	}

	/**
	 * A rollout status from a flight that is not this one.
	 *
	 * Well formed in every field and about the wrong session: the other flight's identity, the other
	 * flight's release, and -- the part that makes it the interesting case rather than a garbled one --
	 * its own session reported as over. Nothing about it is stale, out of protocol or empty, so there
	 * is nothing to set it aside on except the identity, and an identity is exactly what a message off
	 * a latest-value topic cannot be trusted about: a publisher that restarted, is mid-rebuild or has
	 * simply filled the field in wrongly produces this message while the session held here is live.
	 *
	 * The release it names is the one the protocol derives from *its* identity, so the message is
	 * internally coherent. The armed generation beside it is this boot's, which is the same number for
	 * both flights: the generation counts arm cycles of the process they share. The transaction is what
	 * is per flight, and a message whose identity and whose release disagreed would be a different
	 * fault -- a garbled publisher -- rather than the well formed message from another flight that this
	 * scenario is about.
	 */
	void reportForeignRollout(const Session &session)
	{
		phase5_rollout_status_s message{};
		message.timestamp = hrt_absolute_time();
		message.protocol_version = phase5_rollout_status_s::PROTOCOL_VERSION;
		message.enabled = true;
		message.session_active = false;
		message.defer_disarm = false;
		message.disarm_ready = false;
		message.stop_evidence_alarm = false;
		message.px4_boot_nonce = session.boot_nonce;
		message.armed_session_id = session.session_id;
		message.landed = true;
		message.speed_valid = true;
		message.ground_speed_m_s = 0.f;
		message.speed_sample_us = message.timestamp;
		message.speed_age_us = 0;
		message.disarm_transaction_id = session.transaction;
		message.disarm_armed_generation = release_generation;
		rollout.publish(message);
	}

	/**
	 * A Phase 3 alignment, provably running, as its own status topic reports it.
	 *
	 * Four things make it provable rather than merely present, and every one of them is the
	 * publisher's own evidence rather than Commander's belief: this build's protocol version, the boot
	 * nonce, the sender session the alignment accepted, and `accepted_sequence` -- the alignment's
	 * count of accepted requests, which can only advance when it genuinely takes a new one. A status
	 * with an identity field zero is an alignment that has not accepted anything yet and holds
	 * nothing; a status whose sequence never moves is a frame being republished, which is what
	 * `reportAlignmentStalled` models and what the freshness check alone cannot tell from a vehicle
	 * mid-alignment.
	 *
	 * The sequence advances here on every publication, the way a live alignment's does: Commander
	 * latches it and refuses a frame whose sequence has not moved for longer than the bridge could
	 * plausibly have left it, so a refresh loop that republished one frozen number would be testing
	 * the stalled case by accident.
	 */
	void reportAlignmentActive(uint64_t boot_nonce, uint64_t sender_session)
	{
		++alignment_sequence;
		reportAlignmentFrame(boot_nonce, sender_session, ground_alignment_status_s::STATE_ACTIVE,
				     alignment_sequence);
	}

	/** The same frame republished with its sequence held: a publisher whose alignment is not moving. */
	void reportAlignmentStalled(uint64_t boot_nonce, uint64_t sender_session)
	{
		if (alignment_sequence == 0) {
			alignment_sequence = 1;
		}

		reportAlignmentFrame(boot_nonce, sender_session, ground_alignment_status_s::STATE_ACTIVE,
				     alignment_sequence);
	}

	void reportAlignmentExited(uint64_t boot_nonce, uint64_t sender_session)
	{
		reportAlignmentFrame(boot_nonce, sender_session, ground_alignment_status_s::STATE_ABORTED,
				     alignment_sequence);
	}

	void reportAlignmentFrame(uint64_t boot_nonce, uint64_t sender_session, uint8_t state, uint64_t sequence)
	{
		ground_alignment_status_s message{};
		message.timestamp = hrt_absolute_time();
		message.protocol_version = ground_alignment_status_s::PROTOCOL_VERSION;
		message.px4_boot_nonce = boot_nonce;
		message.accepted_sender_session_id = sender_session;
		message.accepted_sequence = sequence;
		message.acknowledgment = ground_alignment_status_s::ACK_ACCEPTED;
		message.state = state;
		alignment.publish(message);
	}


	// Vehicle inputs, not Commander state overrides. The real health/mode gates stay active.
	void reportMissionInputs(bool finished)
	{
		const uint64_t now = hrt_absolute_time();
		mission_result_s mission{};
		mission.timestamp = now; mission.mission_id = 71; mission.valid = true;
		mission.finished = finished; mission.seq_total = 3;
		mission_mission_result.publish(mission);
		vehicle_local_position_s local{};
		local.timestamp = now; local.timestamp_sample = now; local.ref_timestamp = 1;
		local.ref_lat = 47.397742; local.ref_lon = 8.545594; local.ref_alt = 488.f;
		local.xy_valid = local.z_valid = local.v_xy_valid = local.v_z_valid = true;
		local.xy_global = local.z_global = true; local.eph = local.epv = local.evh = local.evv = 0.1f;
		mission_vehicle_local_position.publish(local);
		vehicle_global_position_s global{};
		global.timestamp = now; global.timestamp_sample = now;
		global.lat = local.ref_lat; global.lon = local.ref_lon; global.alt = local.ref_alt;
		global.lat_lon_valid = global.alt_valid = true; global.eph = global.epv = 0.1f;
		mission_vehicle_global_position.publish(global);
		vehicle_attitude_s attitude{};
		attitude.timestamp = now; attitude.timestamp_sample = now; attitude.q[0] = 1.f;
		mission_vehicle_attitude.publish(attitude);
		vehicle_angular_velocity_s angular{};
		angular.timestamp = now; angular.timestamp_sample = now;
		mission_vehicle_angular_velocity.publish(angular);
		manual_control_setpoint_s manual{};
		manual.timestamp = now; manual.timestamp_sample = now; manual.valid = true;
		manual.data_source = manual_control_setpoint_s::SOURCE_RC; manual.throttle = -1.f;
		mission_manual_control_setpoint.publish(manual);
		telemetry_status_s telemetry{};
		telemetry.timestamp = now; telemetry.heartbeat_type_gcs = true;
		mission_telemetry_status.publish(telemetry);
	}

	void requestMissionMode()
	{
		vehicle_command_s mode{};
		mode.timestamp = hrt_absolute_time(); mode.command = vehicle_command_s::VEHICLE_CMD_SET_NAV_STATE;
		mode.param1 = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
		mode.target_system = mode.target_component = mode.source_system = mode.source_component = 1;
		command.publish(mode);
	}

	bool observedMissionHealth()
	{
		failsafe_flags_s flags{};
		if (!mission_health.copy(&flags) || flags.timestamp == 0) { return false; }
		return !flags.global_position_invalid && !flags.local_position_invalid
		       && !flags.local_velocity_invalid && !flags.local_altitude_invalid
		       && !flags.attitude_invalid && !flags.angular_velocity_invalid
		       && !flags.home_position_invalid && !flags.auto_mission_missing
		       && !flags.manual_control_signal_lost && !flags.gcs_connection_lost;
	}

	void printMissionHealth()
	{
		failsafe_flags_s f{}; mission_health.copy(&f);
		printf("MISSION_HEALTH global=%d local=%d velocity=%d alt=%d attitude=%d angular=%d home=%d mission=%d rc=%d gcs=%d\n",
		       f.global_position_invalid, f.local_position_invalid, f.local_velocity_invalid,
		       f.local_altitude_invalid, f.attitude_invalid, f.angular_velocity_invalid,
		       f.home_position_invalid, f.auto_mission_missing, f.manual_control_signal_lost, f.gcs_connection_lost);
	}

	uint8_t observedNavState()
	{
		vehicle_status_s observed{};
		return status.copy(&observed) ? observed.nav_state : vehicle_status_s::NAVIGATION_STATE_MAX;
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

	/** A commanded disarm, on the same internal path an operator's ground station reaches. */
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
	 * The kill switch.
	 *
	 * Published as an action request rather than as `actuator_armed`, because `kill` is Commander's
	 * own field: a scenario that published the flag directly would be writing the module's memory and
	 * proving nothing about the path that engages it. This is the path.
	 */
	void engageKillSwitch()
	{
		action_request_s message{};
		message.timestamp = hrt_absolute_time();
		message.action = action_request_s::ACTION_KILL;
		message.source = action_request_s::SOURCE_RC_SWITCH;
		action.publish(message);
	}

	bool isArmed()
	{
		actuator_armed_s message{};

		if (!armed.copy(&message)) {
			return false;
		}

		return message.armed;
	}

	bool isLanded()
	{
		vehicle_land_detected_s message{};

		if (!land_readback.copy(&message)) {
			return false;
		}

		return message.landed;
	}

	/**
	 * Commander's own record of the takeoff edge, read back off the status it publishes.
	 *
	 * The scenarios need to know the latch is set before they can be about the post-takeoff branch at
	 * all, and a sleep is not that knowledge: it is a guess about how many cycles the module has had.
	 * The status carries the edge's timestamp, so this is the module saying so.
	 */
	uint64_t takeoffTime()
	{
		vehicle_status_s message{};

		if (!status.copy(&message)) {
			return 0;
		}

		return message.takeoff_time;
	}

	uint8_t disarmingReason()
	{
		vehicle_status_s message{};

		if (!status.copy(&message)) {
			return 0;
		}

		return message.latest_disarming_reason;
	}

	/**
	 * The disarm reason, waited for on its own topic rather than sampled once after the arm flag moved.
	 *
	 * `isArmed()` reads `actuator_armed` and `disarmingReason()` reads `vehicle_status`, and Commander
	 * publishes the two one after the other inside the disarming cycle -- `actuator_armed` first, the
	 * status second, deliberately, since the status is the summary. A scenario that waited for the arm
	 * flag and then read the reason once could therefore read the reason from *before* the disarm: a
	 * genuine race between two topics, invisible on an idle machine and reachable under load, where it
	 * shows up as a run-to-run difference in a suite that is supposed to be deterministic. The reason
	 * is a statement this side has to wait for on its own topic, exactly as the arm flag is, and
	 * waiting for the exact reason is also the stronger claim -- "it disarmed, for this reason" rather
	 * than "it disarmed, and the last reason on the topic happened to be this one".
	 */
	bool waitForDisarmReason(uint8_t reason, uint64_t timeout_us = kWaitUs)
	{
		return wait_until([this, reason] { return disarmingReason() == reason; }, timeout_us);
	}
};

/**
 * The state every scenario starts from, reached the way a vehicle reaches it.
 *
 * The module is started, the landing dwell is set short with the preflight window off, the vehicle is
 * told it is on the ground and is armed. `have_taken_off` is what the *next* scenario step decides,
 * because the two phases of the auto-disarm are separated by exactly that latch.
 */
class CommanderFixture : public ::testing::Test
{
protected:
	// One aircraft per scenario. Its topic handles are created when the fixture is constructed, which
	// is after `gtest_functional_main` has brought uORB up and before any scenario publishes on them.
	Aircraft aircraft;

	void SetUp() override
	{
		ASSERT_TRUE(bring_up_runtime()) << "the PX4 runtime did not come up";
		ASSERT_EQ(start_module(), PX4_OK) << "the commander module did not start";

		// The preflight window off and the landing dwell short: a scenario that wants either of the
		// other two phases sets it itself, so a scenario which forgets cannot be running one by
		// accident.
		set_param("COM_DISARM_PRFLT", 0.f);
		set_param("COM_DISARM_LAND", kShortLandingDwellSeconds);
		set_param("COM_SPOOLUP_TIME", 0.f);
	}

	void TearDown() override
	{
		stop_module();
	}

	// ------------------------------------------------------------------ the parts of a flight


	void armInObservedMission()
	{
		aircraft.reportLanded(true);
		// Home is established on the ground BEFORE mission mode; Commander correctly disables
		// automatic home changes while a mission is in progress. Observe the normal health verdict.
		const bool healthy = wait_while_refreshing([this] { return aircraft.observedMissionHealth(); },
		[this] { aircraft.reportMissionInputs(false); }, kWaitUs);
		aircraft.printMissionHealth();
		ASSERT_TRUE(healthy) << "real Commander mission navigation health never became valid";
		ASSERT_TRUE(wait_while_refreshing([this] {
			return aircraft.observedNavState() == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
		}, [this] { aircraft.reportMissionInputs(false); aircraft.requestMissionMode(); }, kWaitUs))
			<< "real Commander never entered AUTO_MISSION, observed=" << int(aircraft.observedNavState());
		aircraft.arm();
		ASSERT_TRUE(wait_while_refreshing([this] { return aircraft.isArmed(); },
		[this] { aircraft.reportMissionInputs(false); }, kWaitUs));
		ASSERT_EQ(aircraft.observedNavState(), vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION);
	}

	void armOnTheGround()
	{
		aircraft.reportLanded(true);
		aircraft.arm();
		ASSERT_TRUE(wait_until([this] { return aircraft.isArmed(); }))
				<< "the forced arm never reached actuator_armed";
	}

	/**
	 * The ground release: the geometry validated, the boundary asking, Commander answering.
	 *
	 * Both topics are republished until the answer arrives rather than sent once, because the two
	 * arrive on independent topics and Commander is entitled to read the request on a cycle before it
	 * has read the geometry -- a first request refused for want of geometry is not a refusal of the
	 * installation, and a scenario that treated it as one would be asserting about topic scheduling
	 * rather than about the handshake.
	 */
	void admitSession(const Session &session)
	{
		const uint64_t transaction = session.transaction;

		ASSERT_TRUE(wait_until([this, &session, transaction] {
			aircraft.announceGeometry(session);
			aircraft.askForRelease(session, transaction, session.attempt);
			return aircraft.releaseAccepted(session, transaction);
		})) << "the ground release was never accepted: Commander published no acceptance for this "
		     << "transaction, so no session exists for the rest of the scenario to be about";
	}

	void takeOff()
	{
		aircraft.reportLanded(false);
		ASSERT_TRUE(wait_until([this] { return aircraft.takeoffTime() != 0; }))
				<< "the airborne report never reached the takeoff latch";
	}

	void land()
	{
		aircraft.reportLanded(true);
		ASSERT_TRUE(wait_until([this] { return aircraft.isLanded(); }))
				<< "the landing report never reached the land detector topic";
	}

	// How long a scenario waits to be sure a branch that should not run has not run: several times
	// the dwell it is armed with, so the wait is longer than anything the branch could need.
	uint64_t severalDwells() const
	{
		return static_cast<uint64_t>((kShortLandingDwellSeconds * 3.f + 0.6f) * 1e6f);
	}
};

TEST_F(CommanderFixture, the_stock_landing_dwell_disarms_with_no_phase5_session)
{
	aircraft.reportLanded(true);
	aircraft.arm();
	ASSERT_TRUE(wait_until([this] { return aircraft.isArmed(); }))
			<< "the forced arm never reached actuator_armed";

	// Airborne, then down again: that is what sets the takeoff latch, and with no Phase 5 session
	// anywhere it is the whole of the condition for the stock landing dwell.
	aircraft.reportLanded(false);
	px4_usleep(300'000);
	aircraft.reportLanded(true);

	const bool disarmed = wait_until([this] { return !aircraft.isArmed(); },
					 static_cast<uint64_t>((kShortLandingDwellSeconds + 2.f) * 1e6f));
	EXPECT_TRUE(disarmed) << "the stock landing auto-disarm never fired";
	// Read off the published status rather than from the reason enum: the reason is what an operator
	// reading the log sees, and `Commander.cpp` static-asserts that the two are the same number.
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_LANDING))
			<< "the disarm did not record the landing reason";
}

/**
 * Landed, armed, and never airborne: the landing dwell is not what ends this flight.
 *
 * The landing auto-disarm is scoped to a flight that has left the ground -- `_have_taken_off_since_
 * arming` is the whole of the difference between the two windows -- so a vehicle that reports itself
 * landed from the moment it arms goes on sitting there. The window that applies to it is the
 * preflight inaction one, which this fixture has off, and the point of the scenario is that the two
 * are not the same policy: if they were, `COM_DISARM_LAND` would disarm a vehicle before takeoff.
 */
TEST_F(CommanderFixture, a_flight_that_never_takes_off_is_not_ended_by_the_landing_dwell)
{
	armOnTheGround();

	const bool disarmed = wait_until([this] { return !aircraft.isArmed(); }, severalDwells());
	EXPECT_FALSE(disarmed) << "the landing dwell disarmed a vehicle that had not taken off, and with "
			       << "the preflight window off at that";
	EXPECT_TRUE(aircraft.isArmed());
}

/**
 * The preflight inaction window on its own, with nothing claiming an alignment is running.
 *
 * The baseline the alignment scenario is a deviation from, and the reason it is asserted separately:
 * a window that never fires would make "the proof held it open" true for the wrong reason. Landed,
 * armed, never airborne, and nothing on the alignment topic -- the ordinary policy, and the disarm
 * carries the preflight reason because that is the window that ended the flight.
 */
TEST_F(CommanderFixture, the_preflight_window_ends_a_flight_that_sits_armed_on_the_ground)
{
	set_param("COM_DISARM_PRFLT", kShortPreflightDwellSeconds);
	set_param("COM_SPOOLUP_TIME", 0.f);

	armOnTheGround();

	const bool disarmed = wait_until([this] { return !aircraft.isArmed(); },
					 static_cast<uint64_t>((kShortPreflightDwellSeconds + 3.f) * 1e6f));
	EXPECT_TRUE(disarmed) << "the preflight inaction window never fired on a flight that never left "
			      << "the ground";
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_PREFLIGHT_INACTION))
			<< "the disarm was not recorded as the preflight window's";
}

/**
 * The preflight inaction window, and the one bounded correction the flight evidence supports.
 *
 * With `COM_DISARM_PRFLT` at one second and no spoolup, the stock window would fire about a second
 * after the arm -- which is shorter than any real alignment, and would preempt it. An alignment that
 * is *provably* running holds the window open, and the proof is deliberately narrow: a current
 * status, in ACTIVE, naming this boot and the sender session it accepted. When the proof stops, the
 * ordinary window runs down from the last cycle it was valid and the disarm carries the ordinary
 * reason. Both halves are asserted here, because the first alone would be a suppression that never
 * ends and the parameter's own meaning would be gone.
 */
TEST_F(CommanderFixture, a_proven_alignment_holds_the_preflight_window_and_lets_it_run_down)
{
	set_param("COM_DISARM_PRFLT", kShortPreflightDwellSeconds);
	set_param("COM_SPOOLUP_TIME", 0.f);

	armOnTheGround();

	// A boot nonce and a sender session of the alignment's own, which is what makes the proof
	// binding: it names one alignment, and the timer cannot be held by a status left over from
	// another.
	constexpr uint64_t kAlignmentBoot = 0x0123456789ABCDEFull;
	constexpr uint64_t kAlignmentSession = 3;

	aircraft.reportAlignmentActive(kAlignmentBoot, kAlignmentSession);

	// Several times the window, with the proof kept current throughout. Nothing about this is a
	// Phase 5 suppression: no session exists here, and the parameter is the only bound in play.
	const bool disarmed = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this] { aircraft.reportAlignmentActive(kAlignmentBoot, kAlignmentSession); },
	static_cast<uint64_t>((kShortPreflightDwellSeconds * 3.f + 0.6f) * 1e6f));

	EXPECT_FALSE(disarmed) << "the preflight window ran down while the alignment was provably running";

	// The alignment exits. What it does not do is extend anything: the ordinary window runs down
	// from the last cycle the proof was valid, so the disarm follows within about one bound.
	aircraft.reportAlignmentExited(kAlignmentBoot, kAlignmentSession);

	const bool disarmed_after = wait_until([this] { return !aircraft.isArmed(); },
					       static_cast<uint64_t>((kShortPreflightDwellSeconds + 2.f) * 1e6f));
	EXPECT_TRUE(disarmed_after) << "the preflight window was suppressed rather than restarted: it never "
				    << "ran down after the alignment stopped";
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_PREFLIGHT_INACTION))
			<< "the disarm after the alignment exited was not the preflight window's";
}

/**
 * The decision this whole change exists for: a rollout that has deferred the disarm holds it, and a
 * rollout that has measured the stop releases it.
 *
 * The vehicle is flown through the sequence the branch is written for -- arm and release on the
 * ground, airborne, down again -- with the rollout deferring from touchdown. Three times the dwell
 * passes and nothing disarms, which is the hold. Then the rollout approves, and the disarm happens
 * through the ordinary entry point and records the ordinary landing reason: the approval selects the
 * branch, it is not a second disarm path.
 */
TEST_F(CommanderFixture, a_deferring_rollout_holds_the_dwell_until_it_approves_the_stop)
{
	const Session session;

	armOnTheGround();
	admitSession(session);
	takeOff();
	land();

	aircraft.reportRollout(session, true, true, false);

	const bool disarmed_early = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, true, false); }, severalDwells());

	EXPECT_FALSE(disarmed_early)
			<< "the landing dwell disarmed the vehicle while the Phase 5 rollout was deferring it";
	EXPECT_TRUE(aircraft.isArmed());

	aircraft.reportRollout(session, true, false, true);

	const bool disarmed = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, false, true); }, 2'000'000);

	EXPECT_TRUE(disarmed) << "the rollout approved the stop and the disarm never happened";
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_LANDING))
			<< "the approved stop did not disarm through the ordinary landing path";
}

/**
 * The rollout stops publishing. The landing dwell must not take over.
 *
 * This is the dangerous direction and the reason the hold is on Commander's own session rather than
 * on the topic: a vehicle whose rollout publisher has died has, by construction, nobody left who can
 * measure its stop, and the fallback -- disarm on the landing estimate -- would end the flight of an
 * aircraft that was still rolling. The scenario holds the deferral until the status has been absent
 * for many times its freshness bound and asserts the vehicle is still armed, then confirms the
 * session was still there to hold it by releasing it: the approval that arrives afterwards is
 * accepted, which could not happen if the silence had ended the session.
 */
TEST_F(CommanderFixture, a_rollout_that_goes_silent_does_not_hand_back_to_the_dwell)
{
	const Session session;

	armOnTheGround();
	admitSession(session);
	takeOff();
	land();

	// Accountable and deferring first, so the silence that follows is a silence and not a status
	// that was never there.
	aircraft.reportRollout(session, true, true, false);
	px4_usleep(200'000);

	// Nothing is published from here on. The status ages out of its freshness bound within half a
	// second and the session is held on unaccountable evidence from then on.
	const bool disarmed = wait_until([this] { return !aircraft.isArmed(); }, severalDwells() * 2);
	EXPECT_FALSE(disarmed) << "the landing dwell ran on the landing estimate alone once the rollout "
			       << "stopped publishing";
	EXPECT_TRUE(aircraft.isArmed());

	// And the hold was a session, not a latch: a rollout that comes back and approves is acted on.
	aircraft.reportRollout(session, true, false, true);
	const bool released = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, false, true); }, 2'000'000);
	EXPECT_TRUE(released) << "the session did not survive its rollout going quiet";
}

/**
 * A status that names another flight does not end this one, and the status that does end it does not
 * release the dwell -- it restarts it.
 *
 * This is the module-level form of the rule the policy harness states in the small: a message naming
 * another flight is not a statement about this one, however long it stands and however complete it is.
 * The failure it rules out is not a message, it is the landing auto-disarm: an unaccountable status
 * that ended the session would drop the branch through to the stock landing timer, and the vehicle
 * would be disarmed on its landing estimate while it was still rolling -- the exact disarm Phase 5
 * exists to prevent. Three dwells of the foreign status is what makes this a measurement of the
 * branch rather than of a single cycle; a release that took a dwell to arrive would be caught here,
 * and so would one that arrived at once.
 *
 * The second half is the other direction of the same rule, and the reason the approval path is
 * checked with arithmetic rather than by watching for a disarm. A rollout that does identify this
 * flight and reports its session over does end the session -- after the confirmation window, which is
 * a bound this file reads from the policy rather than restates. What must not follow is an immediate
 * disarm: the hold exists to keep the dwell off, not to pause it, so the dwell has to begin at the
 * clear. The scenario therefore asserts a floor on when the disarm can happen (the confirmation window
 * plus a whole configured dwell after the first exit message) as well as the disarm itself, because a
 * clear that inherited a dwell which had long since run out would satisfy every other assertion here
 * while being the very failure the hold was written to avoid.
 */
TEST_F(CommanderFixture, a_foreign_status_holds_the_session_and_a_verified_exit_restarts_the_dwell)
{
	const Session session;
	const Session foreign = Session::anotherFlight(session.boot_nonce, kOtherFlightSessionId);

	armOnTheGround();
	admitSession(session);
	takeOff();
	land();

	// The hold, past its own bound. Everything after this is a statement about a session that was
	// really holding the disarm, rather than about a vehicle that was never at risk of one.
	aircraft.reportRollout(session, true, true, false);
	const bool disarmed_while_deferring = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, true, false); }, severalDwells());
	ASSERT_FALSE(disarmed_while_deferring)
			<< "no Phase 5 hold was in force, so this scenario proves nothing";
	ASSERT_TRUE(aircraft.isArmed());

	// The foreign status, kept current for twice the bound a disarm would need. The aircraft is landed
	// and has taken off, so if this message ended the session the stock branch would run on the very
	// next cycle and disarm within one dwell -- well inside this window.
	const bool disarmed_on_the_foreign_status = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &foreign] { aircraft.reportForeignRollout(foreign); }, severalDwells() * 2);
	EXPECT_FALSE(disarmed_on_the_foreign_status)
			<< "a status naming another flight ended the session and handed the disarm to the stock "
			<< "landing timer, which is the timer-only disarm Phase 5 exists to prevent";
	EXPECT_TRUE(aircraft.isArmed()) << "the vehicle disarmed on a message about another flight";

	// The same message, naming this flight. The first publication is the earliest the confirmation
	// window can start, so it is what the floor below is measured from -- `exit_since_us` is taken
	// before it, which makes the floor the conservative direction.
	const uint64_t exit_since_us = hrt_absolute_time();
	const uint64_t confirmation_us = px4::Phase5DisarmAcceptance::kSessionEndConfirmUs;
	aircraft.reportRollout(session, false, false, false);

	// The confirmation window and half a dwell past it. Nothing may disarm in here: the exit is not
	// verified until the window has stood, and the dwell begins at the clear rather than before it.
	const bool disarmed_before_the_dwell_ran = wait_while_refreshing([this] { return !aircraft.isArmed(); },
			[this, &session] { aircraft.reportRollout(session, false, false, false); },
			confirmation_us + static_cast<uint64_t>(kShortLandingDwellSeconds * 0.5f * 1e6f));
	EXPECT_FALSE(disarmed_before_the_dwell_ran)
			<< "ending the session released the landing auto-disarm without restarting its dwell";

	const bool disarmed = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, false, false, false); }, severalDwells() * 2);
	const uint64_t disarmed_us = hrt_absolute_time();

	EXPECT_TRUE(disarmed) << "a verified exit from Phase 5 never released the landing auto-disarm";

	const uint64_t earliest_earned_us = exit_since_us + confirmation_us
					    + static_cast<uint64_t>(kShortLandingDwellSeconds * 1e6f);
	EXPECT_GE(disarmed_us, earliest_earned_us - kDisarmTimingSlackUs)
			<< "the disarm arrived before the confirmation window plus a fresh dwell had elapsed, so "
			<< "it inherited a dwell rather than starting one";
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_LANDING))
			<< "the verified exit did not disarm through the ordinary landing path";
}

/**
 * Emergency paths are not the Phase 5 gate's business.
 *
 * The suppression is inside `handleAutoDisarm`'s landing branch and the kill switch is a branch of
 * its own, reached while the vehicle is armed whatever the rollout says. A scenario where a deferring
 * rollout could keep a killed vehicle armed would be a scenario where the safety feature had become
 * the hazard.
 */
TEST_F(CommanderFixture, the_kill_switch_disarms_through_an_active_phase5_hold)
{
	const Session session;

	armOnTheGround();
	admitSession(session);
	takeOff();
	land();

	// Held, and the hold is demonstrated to be real before the kill switch is reached for.
	aircraft.reportRollout(session, true, true, false);
	const bool disarmed_early = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, true, false); }, severalDwells());
	ASSERT_FALSE(disarmed_early) << "no Phase 5 hold was in force, so this scenario proves nothing";

	aircraft.engageKillSwitch();

	// Longer than the others, and the length is the module's rather than a guess: the kill switch's
	// auto-disarm is built with a five second hysteresis of its own, and a scenario that waited less
	// than that would report a working path as a broken one.
	const bool disarmed = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, true, false); }, 8'000'000);

	EXPECT_TRUE(disarmed) << "the kill switch did not disarm through an active Phase 5 hold";
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_KILL_SWITCH))
			<< "the disarm was not recorded as the kill switch's";
}

/**
 * A commanded disarm is likewise not gated on the rollout.
 *
 * The same shape as the kill switch and a different path into the module: an operator's disarm
 * command reaches `handle_command` and disarms directly, without consulting the acceptance at all.
 * Recorded separately rather than folded into the scenario above because the two arrive on different
 * topics and reach different handlers, and a single scenario would not distinguish them.
 */
TEST_F(CommanderFixture, a_commanded_disarm_is_not_gated_on_the_rollout)
{
	const Session session;

	armOnTheGround();
	admitSession(session);
	takeOff();
	land();

	aircraft.reportRollout(session, true, true, false);
	const bool disarmed_early = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, true, false); }, severalDwells());
	ASSERT_FALSE(disarmed_early) << "no Phase 5 hold was in force, so this scenario proves nothing";

	aircraft.disarm();

	const bool disarmed = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, true, false); }, 2'000'000);

	EXPECT_TRUE(disarmed) << "a commanded disarm was blocked by an active Phase 5 hold";
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_COMMAND_INTERNAL))
			<< "the commanded disarm did not record the commanded reason";
}

/**
 * The rollout itself says it cannot measure the stop.
 *
 * A different input, and the same conclusion as silence: `stop_evidence_alarm` is the publisher
 * reporting that the ground-speed sample the dwell is defined on is not valid, so the approval can
 * never be granted and the deferral has no way to end. The hold is asserted, and the alarm state is
 * cleared by a valid sample -- which is what the last step here shows, by approving afterwards.
 */
TEST_F(CommanderFixture, an_unmeasurable_stop_holds_the_dwell_with_no_way_through)
{
	const Session session;

	armOnTheGround();
	admitSession(session);
	takeOff();
	land();

	aircraft.reportRollout(session, true, true, false, true);

	const bool disarmed = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, true, false, true); }, severalDwells());

	EXPECT_FALSE(disarmed) << "the dwell disarmed on a rollout that said its stop could not be measured";
	EXPECT_TRUE(aircraft.isArmed());

	// The estimator recovers, the dwell runs, and the approval arrives. Nothing about the fault
	// latched: the hold ends the way every other hold ends, on an approval.
	aircraft.reportRollout(session, true, false, true);
	const bool released = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, false, true); }, 2'000'000);
	EXPECT_TRUE(released) << "the rollout recovered and the approval was not acted on";
}

/**
 * The approval says *which* release it is approving.
 *
 * `disarm_ready` is a bool on a latest-value topic, and a bool is the same bool on every attempt: the
 * boundary asks again after a lapse, the mode manager rebuilds, and the flight before left its own
 * approval on the topic for the next reader. What tells this flight's approval from those is the
 * release it names -- the transaction the boundary asked under, and Commander's own arm cycle beside
 * it -- so an approval naming a release Commander never installed is not this flight's, and the
 * landing dwell must not act on it. The same rollout, one report later, naming the release it was
 * actually given: disarmed through the ordinary path.
 *
 * On a vehicle without that binding, the first half of this scenario disarms on an approval from a
 * release that was never granted, which is `COM_DISARM_LAND` with an extra step.
 */
TEST_F(CommanderFixture, an_approval_bound_to_another_release_does_not_disarm)
{
	const Session session;

	armOnTheGround();
	admitSession(session);
	takeOff();
	land();

	// The same session and the same flight, another attempt's transaction: the replay the session
	// identity cannot catch, because both attempts name the same flight.
	aircraft.release_transaction = session.transaction + 1;
	aircraft.reportRollout(session, true, false, true);

	const bool disarmed = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, false, true); }, severalDwells());

	EXPECT_FALSE(disarmed) << "the dwell acted on an approval naming a release Commander never installed";
	EXPECT_TRUE(aircraft.isArmed());

	// The rollout names the release it was given. Nothing else about the status changes.
	aircraft.release_transaction = session.transaction;
	const bool released = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, false, true); }, 2'000'000);

	EXPECT_TRUE(released) << "the approval naming the installed release was not acted on";
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_LANDING))
			<< "the approved stop did not disarm through the ordinary landing path";
}

/**
 * A fresh status is not a fresh measurement.
 *
 * The status can be republished every cycle while the ground-speed sample the approval is defined on
 * has stopped moving: an estimator that stopped reporting, or a publisher re-reading its own cached
 * sample. `speed_valid` is the estimator's opinion of the sample and not of its age, so a status can
 * be perfectly current and still rest on a measurement from a vehicle that has left that moment
 * behind. The disarm is the act and the act is this side's, so the sample's own stamp, its validity,
 * the threshold and the landed flag are all re-validated at the moment of the disarm -- and the
 * scenario's second half shows that only the stamp is what the first half refused.
 */
TEST_F(CommanderFixture, an_approval_resting_on_a_stale_sample_does_not_disarm)
{
	const Session session;

	armOnTheGround();
	admitSession(session);
	takeOff();
	land();

	// Published this cycle, carrying a sample from a second ago: twice the bound the rollout itself
	// holds the sample to, and the message is not stale at all.
	StopSample stale{};
	stale.age_us = 1'000'000;
	aircraft.reportRollout(session, true, false, true, false, stale);

	const bool disarmed = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session, &stale] { aircraft.reportRollout(session, true, false, true, false, stale); },
	severalDwells());

	EXPECT_FALSE(disarmed) << "the dwell acted on an approval whose own sample was older than the "
			       << "bound the rollout holds it to";
	EXPECT_TRUE(aircraft.isArmed());

	// The same approval, measured now.
	const bool released = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, false, true); }, 2'000'000);

	EXPECT_TRUE(released) << "a current sample did not release the same approval";
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_LANDING))
			<< "the approved stop did not disarm through the ordinary landing path";
}

/**
 * Both auto-disarms off is a vehicle that still has to be told whether its release was installed.
 *
 * The boundary holds the aircraft on the ground until it is answered, so an answer that depended on
 * `COM_DISARM_LAND` or `COM_DISARM_PRFLT` being non-zero would close the takeoff on a configuration
 * that says nothing about the takeoff at all: the mode manager would wait forever for an answer this
 * side never sent. The handshake is therefore serviced before either parameter is consulted, and this
 * scenario is that ordering executed rather than read. The parameters are turned back on afterwards
 * to show that what they had been off for was a session and not merely an acknowledgement.
 */
TEST_F(CommanderFixture, the_release_is_answered_with_both_auto_disarms_disabled)
{
	set_param("COM_DISARM_LAND", 0.f);
	set_param("COM_DISARM_PRFLT", 0.f);

	const Session session;

	armOnTheGround();

	// Both parameters are zero here, and this call is the whole of the scenario: it asserts that a
	// refusal-free acceptance for this transaction was published, which is a thing only
	// `phase5_update_acceptance()` produces.
	admitSession(session);
	EXPECT_TRUE(aircraft.releaseAccepted(session, session.transaction))
			<< "no acceptance was published with both auto-disarms disabled, so a vehicle configured "
			<< "that way holds its takeoff forever";

	// And it installed a session rather than an acknowledgement: the same flight, with the landing
	// dwell now enabled, is disarmed by an approval exactly as it would have been without the detour.
	takeOff();
	land();
	set_param("COM_DISARM_LAND", kShortLandingDwellSeconds);

	aircraft.reportRollout(session, true, false, true);
	const bool released = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, false, true); }, 2'000'000);

	EXPECT_TRUE(released) << "the session installed while both auto-disarms were off was not a session "
			      << "the later approval could be acted on";
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_LANDING))
			<< "the approved stop did not disarm through the ordinary landing path";
}

/**
 * An alignment frame that is republished is not an alignment that is running.
 *
 * `COM_DISARM_PRFLT` on its own, with a status that is ACTIVE, current, naming this boot and the
 * sender session it accepted -- and the same frame again, every cycle, with the alignment's
 * accepted-request counter never moving. Freshness cannot tell that from a vehicle mid-alignment, and
 * a proof that rested on freshness alone would let a wedged publisher, or one whose bridge has
 * stopped asking, refresh the preflight timer for as long as it kept publishing: the correction would
 * become a disable, which is exactly what the correction exists not to be. The proof therefore also
 * requires progress, and the ordinary window runs down once it stops.
 */
TEST_F(CommanderFixture, a_republished_alignment_frame_does_not_hold_the_preflight_window)
{
	set_param("COM_DISARM_PRFLT", kShortPreflightDwellSeconds);
	set_param("COM_SPOOLUP_TIME", 0.f);

	armOnTheGround();

	constexpr uint64_t kAlignmentBoot = 0x0123456789ABCDEFull;
	constexpr uint64_t kAlignmentSession = 3;

	aircraft.reportAlignmentStalled(kAlignmentBoot, kAlignmentSession);

	// The proof may hold the window for its own bound while the sequence is unmoved, so the wait is
	// several times that bound plus the window. What is asserted is that it ends at all: a frame that
	// could refresh the timer indefinitely would never reach here.
	const bool disarmed = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this] { aircraft.reportAlignmentStalled(kAlignmentBoot, kAlignmentSession); }, 8'000'000);

	EXPECT_TRUE(disarmed) << "a republished frame held the preflight window open for as long as it "
			      << "kept publishing, which is the timer it replaced";
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_PREFLIGHT_INACTION))
			<< "the window that ended this flight was not the preflight one";
}

/**
 * The identity latch is bound to one armed life, and a new arm cycle clears it.
 *
 * A proven alignment latches the boot nonce and sender session Commander accepted it under, so a
 * status left over from the arm before cannot hold this one's timer. What the latch must not become is
 * a refusal of every alignment after the first: a new flight's alignment is a new sender session --
 * that is the ordinary case, not an edge one -- so if the latch survived the rearm the new alignment
 * would be read as "another flight's" and refused, the correction would silently stop correcting, and
 * the preflight window would preempt a legitimate alignment on every flight of the vehicle's life
 * after this one. The last step shows the correction is still the ordinary window restarted rather
 * than a suppression: the proof stops and the disarm follows within about one bound.
 */
TEST_F(CommanderFixture, a_new_alignment_is_proven_again_after_a_new_arm_cycle)
{
	set_param("COM_DISARM_PRFLT", kShortPreflightDwellSeconds);
	set_param("COM_SPOOLUP_TIME", 0.f);

	// The same process, so the same boot nonce; a different alignment run, so a different sender
	// session -- which is the field that has to stop being "the one before".
	constexpr uint64_t kAlignmentBoot = 0x0123456789ABCDEFull;
	constexpr uint64_t kFirstAlignmentSession = 3;
	constexpr uint64_t kSecondAlignmentSession = 4;

	armOnTheGround();

	// The first arm cycle, held for several times the window so the latch is set by a proof that
	// demonstrably held something.
	const bool held_first = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this] { aircraft.reportAlignmentActive(kAlignmentBoot, kFirstAlignmentSession); },
	static_cast<uint64_t>((kShortPreflightDwellSeconds * 3.f + 0.6f) * 1e6f));
	ASSERT_FALSE(held_first) << "the first alignment did not hold the window, so this scenario would "
				 << "prove nothing about the second";

	// A new armed life.
	aircraft.disarm();
	ASSERT_TRUE(wait_until([this] { return !aircraft.isArmed(); })) << "the disarm never reached the vehicle";
	aircraft.reportLanded(true);
	aircraft.arm();
	ASSERT_TRUE(wait_until([this] { return aircraft.isArmed(); })) << "the second arm never reached the vehicle";

	// The new flight's alignment, named by its own sender session. It has to be proven again rather
	// than refused as another flight's by the latch the arm before left behind.
	const bool held_second = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this] { aircraft.reportAlignmentActive(kAlignmentBoot, kSecondAlignmentSession); },
	static_cast<uint64_t>((kShortPreflightDwellSeconds * 3.f + 0.6f) * 1e6f));

	EXPECT_FALSE(held_second) << "the new flight's alignment was refused, so the correction stops "
				  << "correcting from the second flight onwards";

	aircraft.reportAlignmentExited(kAlignmentBoot, kSecondAlignmentSession);

	const bool disarmed_after = wait_until([this] { return !aircraft.isArmed(); },
					       static_cast<uint64_t>((kShortPreflightDwellSeconds + 2.f) * 1e6f));
	EXPECT_TRUE(disarmed_after) << "the preflight window was suppressed rather than restarted: it never "
				    << "ran down after the alignment stopped";
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_PREFLIGHT_INACTION))
			<< "the window that ended this flight was not the preflight one";
}

/**
 * An earlier attempt arriving after a later one does not replace the installed release.
 *
 * This is the R4 finding, executed against the real Commander rather than against a model of it, and
 * asserted on what the vehicle does rather than on what a field says.
 *
 * The transaction id is a one-way function of the flight's identity and the attempt number, so
 * Commander -- already holding an installation -- cannot recover the attempt from the id, and cannot
 * order the id it holds against the id on a new request. It does not need to *look* unordered: both
 * transactions are well formed, current, in protocol and about this flight, so every check that
 * existed before this one passes on both. What separates them is only which attempt each was derived
 * from, and only the requester knows that. So the boundary stamps its own attempt counter beside the
 * id, and the pair has to agree.
 *
 * The topic the request arrives on is latest-value, so the order the two arrive in is a property of
 * the delivery and not of the attempts. Here attempt 99 is installed first and attempt 33 arrives
 * second -- the shape a restarted or rewound requester produces.
 *
 * The consequence is what this scenario measures. Whether the binding stayed on 99 is not visible in
 * the acceptance record from here; what is visible, and what matters, is which approval the landing
 * auto-disarm acts on. An approval naming 33 may only be acted on if the binding moved to 33, which is
 * the exact defect: the release that was superseded would be the one the vehicle lands under. So the
 * first half drives an approval naming 33 and requires the aircraft to stay armed, and the second
 * half drives one naming 99 and requires the disarm.
 */
TEST_F(CommanderFixture, an_earlier_attempt_does_not_replace_the_installed_release)
{
	Session session;

	armOnTheGround();

	// The release the boundary is actually on: a later attempt, installed first.
	const uint64_t installed_transaction = aircraft.admitAttempt(session, 99);

	// And now the earlier one, on the same flight, with the attempt counter that derives it. It is a
	// perfectly well formed request: current, in protocol, about this flight, coherent with its own id.
	const uint64_t earlier_transaction = session.transactionFor(33);
	ASSERT_NE(earlier_transaction, installed_transaction) << "two attempts derived one transaction, so "
							      << "this scenario could not tell them apart";

	uint8_t refusal = 0;
	bool accepted = false;
	const bool answered = wait_until([this, &session, earlier_transaction, &refusal, &accepted] {
		aircraft.askForRelease(session, earlier_transaction, 33);
		return aircraft.answerFor(earlier_transaction, refusal, accepted);
	});
	ASSERT_TRUE(answered) << "Commander published no answer to the earlier attempt, so a boundary "
			      << "holding it could not tell a refusal from a Commander that is not running";

	EXPECT_FALSE(accepted) << "the earlier attempt read as an acceptance";
	EXPECT_EQ(refusal, phase5_disarm_handshake_ack_s::REFUSAL_TRANSACTION_ORDER)
			<< "an out-of-order transaction was refused for some other reason, or not refused";

	takeOff();
	land();

	// An approval that names the superseded attempt. If the earlier request had been read as a repeat
	// and the installed transaction overwritten, this is the release the vehicle would land under. The
	// status is otherwise a complete, valid approval: live session, in protocol, this flight, a
	// measured stop under the threshold -- so the only reason it may not be acted on is that it names a
	// release Commander did not install.
	aircraft.release_transaction = earlier_transaction;
	aircraft.reportRollout(session, true, false, true);
	const bool disarmed_early = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, false, true); }, severalDwells());
	EXPECT_FALSE(disarmed_early) << "the landing auto-disarm acted on the superseded attempt's release";
	EXPECT_TRUE(aircraft.isArmed()) << "the vehicle disarmed for a release Commander never installed";

	// And the attempt that *is* installed. Nothing else about the status changes.
	aircraft.release_transaction = installed_transaction;
	aircraft.reportRollout(session, true, false, true);
	const bool disarmed = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, false, true); }, 2'000'000);
	EXPECT_TRUE(disarmed) << "the approval naming the installed release was not acted on, so the hold "
			      << "has no way through and this scenario proves nothing about the one above";
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_LANDING))
			<< "the approved stop did not disarm through the ordinary landing path";
}

/**
 * A later attempt is adopted, and the release that was installed stops being the one that counts.
 *
 * The other direction of the same rule, and the half that keeps the correction from being a freeze: a
 * boundary that retried after a failure is asking for the same flight's release under a new attempt,
 * and the protocol has to follow it forward. Both the refusal above and this adoption are decided on
 * the requester's own counter -- arrival order would decide neither correctly, since a latest-value
 * topic can hand either one over first.
 *
 * The consequence, again, is measured where the vehicle acts on it: after the retry is adopted, an
 * approval naming the *superseded* first attempt no longer moves anything, and one naming the retry
 * does. A fix that refused every second transaction would leave the flight held for its whole rollout
 * with no way out, and the second half here is what rules that out.
 */
TEST_F(CommanderFixture, a_later_attempt_is_adopted_and_the_earlier_one_stops_being_installed)
{
	Session session;

	armOnTheGround();

	const uint64_t first_transaction = aircraft.admitAttempt(session, 3);
	const uint64_t second_transaction = aircraft.admitAttempt(session, 4);
	ASSERT_NE(first_transaction, second_transaction) << "two attempts derived one transaction, so this "
							<< "scenario could not tell adoption from a repeat";

	takeOff();
	land();

	// The attempt that was superseded. It was installed once, and it is not any more.
	aircraft.release_transaction = first_transaction;
	aircraft.reportRollout(session, true, false, true);
	const bool disarmed_on_the_superseded = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, false, true); }, severalDwells());
	EXPECT_FALSE(disarmed_on_the_superseded)
			<< "the release that was replaced still carried an approval, so the install never moved";

	// The retry the boundary is actually on.
	aircraft.release_transaction = second_transaction;
	aircraft.reportRollout(session, true, false, true);
	const bool disarmed = wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this, &session] { aircraft.reportRollout(session, true, false, true); }, 2'000'000);
	EXPECT_TRUE(disarmed) << "the retry's release was not the installed one, so a boundary that failed "
			      << "and asked again would be held for the rest of the flight";
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_LANDING))
			<< "the approved stop did not disarm through the ordinary landing path";
}

/**
 * A transaction that is not the one the attempt on the same request derives is refused.
 *
 * The requester stamps both the transaction and the attempt it was derived from, and the pair is what
 * names a release. Either field alone is not enough to check the other: an id with no attempt cannot
 * be ordered, and an attempt with a fabricated id names a release the boundary never derived. The
 * refusal is explicit rather than silent, because a takeoff held at the boundary on a request that
 * will never be installed is a different situation for the operator than one waiting for its own next
 * attempt -- and because silence is what a Commander that is not running looks like too.
 *
 * What the refusal is *worth* is that nothing was installed: the incoherent pair is refused rather
 * than adopted under whichever of its two fields happens to look right. The second half is what makes
 * that a statement about the pairing and not about the attempt -- the coherent request for the very
 * same attempt number is admitted, so the boundary was live, was asking the same question, and
 * answered it the other way on the strength of the pair alone.
 */
TEST_F(CommanderFixture, a_transaction_that_does_not_derive_from_its_attempt_is_refused)
{
	Session session;

	armOnTheGround();
	aircraft.announceGeometry(session);

	// A real transaction for one attempt, offered as if it belonged to another.
	const uint64_t mislabelled = session.transactionFor(7);

	uint8_t refusal = 0;
	bool accepted = false;
	const bool answered = wait_until([this, &session, mislabelled, &refusal, &accepted] {
		aircraft.askForRelease(session, mislabelled, /*attempt=*/8);
		return aircraft.answerFor(mislabelled, refusal, accepted);
	});
	ASSERT_TRUE(answered) << "Commander published no answer to the incoherent request";

	EXPECT_FALSE(accepted) << "a transaction that does not derive from its own attempt was accepted";
	EXPECT_EQ(refusal, phase5_disarm_handshake_ack_s::REFUSAL_TRANSACTION_ORDER)
			<< "the incoherent pair was refused for some other reason, or not refused";

	// The same attempt number, with the transaction it actually derives. It is admitted, which is
	// what the refusal above has to be measured against: the attempt was never the objection.
	const uint64_t coherent = aircraft.admitAttempt(session, 8);
	EXPECT_NE(coherent, mislabelled) << "the coherent transaction for attempt 8 is the mislabelled one, "
					 << "so this scenario never asked two different questions";
}

} // namespace


// Real mission gate orderings. Every pre-completion wait checks the module's published mode.
TEST_F(CommanderFixture, mission_completion_after_stop_consumes_only_fresh_approval)
{
	const Session session;
	armInObservedMission(); ASSERT_FALSE(HasFatalFailure());
	admitSession(session); takeOff(); land();
	bool stayed_mission = true;
	const bool early = wait_while_refreshing([this] { return !aircraft.isArmed(); }, [this, &session, &stayed_mission] {
		aircraft.reportMissionInputs(false); aircraft.reportRollout(session, true, false, true);
		stayed_mission &= aircraft.observedNavState() == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	}, severalDwells());
	ASSERT_TRUE(stayed_mission); ASSERT_FALSE(early);
	EXPECT_TRUE(wait_while_refreshing([this] { return !aircraft.isArmed(); }, [this, &session] {
		aircraft.reportMissionInputs(true); aircraft.reportRollout(session, true, false, true);
	}, kWaitUs));
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_LANDING));
}

TEST_F(CommanderFixture, stop_after_mission_completion_never_uses_stock_dwell)
{
	const Session session;
	armInObservedMission(); ASSERT_FALSE(HasFatalFailure());
	admitSession(session); takeOff(); land();
	ASSERT_EQ(aircraft.observedNavState(), vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION);
	ASSERT_FALSE(wait_while_refreshing([this] { return !aircraft.isArmed(); }, [this, &session] {
		aircraft.reportMissionInputs(true); aircraft.reportRollout(session, true, true, false);
	}, severalDwells()));
	EXPECT_TRUE(wait_while_refreshing([this] { return !aircraft.isArmed(); }, [this, &session] {
		aircraft.reportMissionInputs(true); aircraft.reportRollout(session, true, false, true);
	}, kWaitUs));
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_LANDING));
}

TEST_F(CommanderFixture, mission_completion_does_not_revive_stale_stop_approval)
{
	const Session session;
	armInObservedMission(); ASSERT_FALSE(HasFatalFailure());
	admitSession(session); takeOff(); land();
	aircraft.reportRollout(session, true, false, true);
	ASSERT_FALSE(wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this] { aircraft.reportMissionInputs(false); }, severalDwells()));
	ASSERT_EQ(aircraft.observedNavState(), vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION);
	ASSERT_FALSE(wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this] { aircraft.reportMissionInputs(true); }, severalDwells()));
	EXPECT_TRUE(wait_while_refreshing([this] { return !aircraft.isArmed(); }, [this, &session] {
		aircraft.reportMissionInputs(true); aircraft.reportRollout(session, true, false, true);
	}, kWaitUs));
}

TEST_F(CommanderFixture, stock_dwell_waits_for_actual_mission_completion)
{
	armInObservedMission(); ASSERT_FALSE(HasFatalFailure()); takeOff(); land();
	bool stayed_mission = true;
	ASSERT_FALSE(wait_while_refreshing([this] { return !aircraft.isArmed(); }, [this, &stayed_mission] {
		aircraft.reportMissionInputs(false);
		stayed_mission &= aircraft.observedNavState() == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	}, severalDwells()));
	ASSERT_TRUE(stayed_mission);
	EXPECT_TRUE(wait_while_refreshing([this] { return !aircraft.isArmed(); },
	[this] { aircraft.reportMissionInputs(true); }, kWaitUs));
	EXPECT_TRUE(aircraft.waitForDisarmReason(vehicle_status_s::ARM_DISARM_REASON_LANDING));
}
