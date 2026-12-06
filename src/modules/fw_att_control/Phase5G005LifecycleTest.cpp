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
 * @file Phase5G005LifecycleTest.cpp
 *
 * The real `fw_att_control` module lifecycle, on the real work queue.
 *
 * **What this test is for.** Every other Phase 5 test in this tree drives the wheel controller, the
 * registry or the arbiter as *objects*. This one drives the module: it brings up the PX4 runtime, calls
 * the production entry point `fw_att_control_main()`, lets the real `wq:nav_and_controllers` thread run
 * the real queued `Run()`, stops the module through the real `stop` command, and starts it again as a
 * second object. Nothing here fakes a schedule: `ModuleBase::main` -> `start_command` -> `task_spawn` ->
 * `new FixedwingAttitudeControl` -> `init()` -> registerCallback are the production calls, and the first
 * `Run()` is queued by publishing `vehicle_attitude` exactly as the estimator does in flight.
 *
 * **Why the lifecycle and not the algorithm.** `FixedwingAttitudeControl` settles its Phase 5
 * registration in the first `Run()` and never in the constructor or `init()`; it retires in the exit
 * branch of a `Run()`; and the registry's grant depends on whether the previous object retired. All
 * three are statements about a *sequence of module lifetimes*, and none of them can be observed in a
 * harness that owns the scheduling itself. That is what this file is for, and why it is a functional
 * test rather than an addition to the binding harness.
 *
 * **One process per scenario.** The registry is a process-global facility whose whole subject is what
 * survives across module lifetimes inside one process. A scenario that needs a pristine facility
 * therefore cannot share a process with another that has already used it, and each test asserts that
 * precondition rather than skipping: a run that silently lost its isolation would prove nothing. The
 * wrapper in `test/phase5_g005_production_test.py` runs each scenario with `--gtest_filter` in its own
 * process for that reason.
 *
 * **What is deliberately absent.** No preparation of controller state before the first cycle, and no
 * seeding of the three `WheelController` fields. After the revert those fields carry no declared
 * starting value, so a controller the class has not run holds indeterminate values -- that is the
 * property `test/phase5_phase3_wheel_differential_harness.cpp` exposes directly, and manufacturing a
 * defined state here would mask exactly the thing that has to stay visible. These scenarios observe
 * the module; they do not tidy it.
 *
 * **What this file does not claim.** It does not claim a forced `init()` failure is reachable through
 * the production entry point in this harness -- see `init_failure_gets_no_grantable_registration` for
 * what is reachable and what is not. It does not exercise the arbiter's evidence, quality or
 * edge-risk families; that is `phase5_g005_production_driver.cpp`. Green here is a statement about the
 * lifecycle and nothing wider.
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

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/fixed_wing_runway_control.h>
#include <uORB/topics/landing_gear_wheel.h>
#include <uORB/topics/phase5_rollout_status.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_status.h>

#include <cstring>
#include <functional>

#include "FixedwingAttitudeControl.hpp"
#include "../fw_mode_manager/runway_takeoff/Phase5Rollout.h"

namespace
{

using runwaytakeoff::Phase5WheelConsumerRegistry;
using runwaytakeoff::Phase5Rollout;
using runwaytakeoff::OwnershipBinding;

// The identity a real manager binds from the boot nonce PX4 generates for the power-on. Any fixed
// value does: what the facility compares is that the *same* one is presented throughout a process.
constexpr uint64_t kBootNonce      = 0x00000000c0ffee01ull;
constexpr uint64_t kSessionId      = 0x00000000000000a1ull;
constexpr uint64_t kSessionIdTwo   = 0x00000000000000a2ull;

// Long enough for a 50 Hz module to take several cycles on a loaded test machine, short enough that a
// module which is never going to run fails the scenario instead of hanging the suite.
constexpr uint64_t kWaitUs = 4'000'000ull;

// The production entry point, exactly as the shell command table names it.
extern "C" __EXPORT int fw_att_control_main(int argc, char *argv[]);

Phase5WheelConsumerRegistry &ledger()
{
	return runwaytakeoff::phase5WheelConsumerRegistry();
}

/**
 * The PX4 runtime, brought up out of the same parts a real PX4 process brings it up from.
 *
 * `gtest_functional_main` initialises uORB and parameters but starts no threads, and neither the work
 * queue manager nor the work queues exist until something asks for them. A module scheduled on
 * `wq:nav_and_controllers` needs all three of the rest, and each is needed for a different reason that
 * is worth naming rather than lumping into one "init everything" call:
 *
 *  - `hrt_init()`                      the hrt callout queue and its lock, which is what an hrt
 *                                      deadline is entered into;
 *  - `work_queues_init()`              the `hpwork`/`lpwork` threads. On posix there is no timer
 *                                      interrupt, so `hrt_call_every` -- and therefore
 *                                      `ScheduledWorkItem::ScheduleDelayed` -- is serviced by a
 *                                      simulated ISR posted to the high-priority work queue;
 *  - `hrt_work_queue_init()`           the dedicated `wkr_hrt` thread that runs those callouts;
 *  - `px4::WorkQueueManagerStart()`    the real work queue manager and the `wq:nav_and_controllers`
 *                                      thread the module's `Run()` executes on.
 *
 * Called once per process, before the first module start. A false return means the manager did not
 * come up, and a scenario that proceeds without it would be testing a module that can never be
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

/** The module's command line, driven through the production entry point and nothing else. */
int module_command(const char *command)
{
	char arg0[] = "fw_att_control";
	char arg1[32];
	strncpy(arg1, command, sizeof(arg1) - 1);
	arg1[sizeof(arg1) - 1] = '\0';
	char *argv[] = {arg0, arg1};

	return fw_att_control_main(2, argv);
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

uint64_t reserve_vision(uint8_t owner, uint64_t session, OwnershipBinding &binding, bool &allocated)
{
	return ledger().reserveVision(owner, session, hrt_absolute_time(), binding, allocated);
}

/**
 * One test process's view of the aircraft: the topics a fixed-wing attitude controller polls, and the
 * one it answers on.
 *
 * The publications are the inputs a real vehicle supplies -- `vehicle_status` told what airframe this
 * is, `vehicle_control_mode` told that rate control is enabled, `vehicle_attitude` fed at the module.
 * The subscription is the module's own output: a wheel frame published at the end of a control cycle is
 * the observable proof that a queued `Run()` really executed, which is the thing this suite cannot
 * assume.
 */
struct Airframe {
	uORB::Publication<vehicle_status_s> status{ORB_ID(vehicle_status)};
	uORB::Publication<vehicle_control_mode_s> control_mode{ORB_ID(vehicle_control_mode)};
	uORB::Publication<vehicle_attitude_s> attitude{ORB_ID(vehicle_attitude)};
	uORB::Publication<fixed_wing_runway_control_s> runway_control{ORB_ID(fixed_wing_runway_control)};
	uORB::Publication<phase5_rollout_status_s> rollout_status{ORB_ID(phase5_rollout_status)};
	uORB::Subscription wheel{ORB_ID(landing_gear_wheel)};

	void publish_airframe()
	{
		vehicle_status_s s{};
		s.timestamp = hrt_absolute_time();
		s.vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
		status.publish(s);

		vehicle_control_mode_s m{};
		m.timestamp = hrt_absolute_time();
		m.flag_control_rates_enabled = true;
		m.flag_control_auto_enabled = true;
		control_mode.publish(m);
	}

	/** Publishing this is what queues the module's first `Run()`: its callback schedules the work item. */
	void publish_attitude()
	{
		vehicle_attitude_s a{};
		a.timestamp = hrt_absolute_time();
		a.timestamp_sample = a.timestamp;
		a.q[0] = 1.f;
		attitude.publish(a);
	}

	bool wheel_frame_after(hrt_abstime since, landing_gear_wheel_s &out)
	{
		if (!wheel.copy(&out)) {
			return false;
		}

		return out.timestamp > since;
	}

	bool saw_wheel_frame_after(hrt_abstime since)
	{
		landing_gear_wheel_s frame{};

		if (!wheel_frame_after(since, frame)) {
			return false;
		}

		return true;
	}

	/**
	 * The consumer's own report of the complete clear, sampled until it is seen or the bound passes.
	 *
	 * This is not a convenience wrapper around the ledger. `completeCleanup` is a *read* -- it builds a
	 * receipt for the manager and writes nothing -- so the manager-side counters cannot see the clear at
	 * all: the only thing the consumer produces is the report it puts on this topic on the cycle that
	 * performed it. The topic is therefore the evidence, and it is sampled in a tight loop rather than
	 * waited on at module rate because the report is written once. The next cycle has no ownership left
	 * to clear, reports `NOT_OWED` against the same still-open obligation, and overwrites it; a sampler
	 * that only wakes every few milliseconds can walk straight past the one frame that carries the
	 * result. Missing it fails the scenario rather than passing it, which is the direction this file
	 * takes everywhere.
	 */
	bool wait_for_cleanup_report(uint64_t token, uint64_t timeout_us = kWaitUs)
	{
		const hrt_abstime deadline = hrt_absolute_time() + timeout_us;

		while (hrt_absolute_time() < deadline) {
			landing_gear_wheel_s frame{};

			if (wheel.updated() && wheel.copy(&frame)
			    && frame.wheel_consumer_purpose == landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_PHASE5_CLEANUP
			    && frame.wheel_consumer_result == landing_gear_wheel_s::WHEEL_CONSUMER_RESULT_COMPLETED
			    && frame.wheel_consumer_owner_token == token) {
				return true;
			}
		}

		return false;
	}

	/**
	 * The frame pair the manager publishes in one cycle: a wheel control frame and a status naming it,
	 * both stamped with the same `now`, because the module binds the two by that stamp and refuses a
	 * status whose stamp is not the one on the frame in its hand.
	 */
	void publish_vision_frame(uint64_t token, float heading_rad)
	{
		const hrt_abstime stamp = hrt_absolute_time();

		fixed_wing_runway_control_s rc{};
		rc.timestamp = stamp;
		rc.wheel_steering_enabled = true;
		rc.wheel_steering_heading_rad = heading_rad;
		runway_control.publish(rc);

		phase5_rollout_status_s st{};
		st.timestamp = stamp;
		st.frame_purpose = phase5_rollout_status_s::FRAME_PURPOSE_PHASE5_VISION;
		st.ownership_token = token;
		rollout_status.publish(st);
	}

	void publish_cleanup_frame(uint64_t token)
	{
		const hrt_abstime stamp = hrt_absolute_time();

		fixed_wing_runway_control_s rc{};
		rc.timestamp = stamp;
		rc.wheel_steering_enabled = true;
		runway_control.publish(rc);

		phase5_rollout_status_s st{};
		st.timestamp = stamp;
		st.frame_purpose = phase5_rollout_status_s::FRAME_PURPOSE_PHASE5_CLEANUP;
		st.ownership_token = token;
		rollout_status.publish(st);
	}
};

/**
 * The preconditions every scenario in this file shares, asserted rather than assumed.
 *
 * `consumerInstance() == 0` is the isolation check: no consumer object has ever registered in this
 * process, so the scenarios below start from a facility that has recorded nothing. It fails loudly
 * when the scenario was run in a process another scenario already used, which is a harness fault the
 * result must not be quoted over.
 */
void require_pristine_process()
{
	ASSERT_TRUE(bring_up_runtime()) << "the PX4 work queue manager did not start; no module can be scheduled";
	ASSERT_EQ(ledger().consumerInstance(), 0u)
			<< "this scenario needs a process no consumer has registered in; run it with --gtest_filter=<scenario>";
	ASSERT_EQ(ledger().registration(), runwaytakeoff::CONSUMER_ABSENT);
	ASSERT_FALSE(ledger().faulted());
}

/** Start the module and wait for the queued first `Run()` to have really happened. */
void start_and_settle(Airframe &airframe)
{
	ASSERT_EQ(start_module(), PX4_OK);
	ASSERT_TRUE(ModuleBase::is_running(FixedwingAttitudeControl::desc));

	const hrt_abstime before = hrt_absolute_time();

	airframe.publish_airframe();
	airframe.publish_attitude();

	ASSERT_TRUE(wait_until([&] { return ledger().registration() == runwaytakeoff::CONSUMER_GRANTABLE; }))
			<< "the module never settled its Phase 5 registration; the queued first Run() was not observed";
	ASSERT_TRUE(wait_until([&] { return airframe.saw_wheel_frame_after(before); }))
			<< "no wheel frame was published after the module was started; no control cycle ran";
}

/** Stop the module through the real command and wait for the exit branch to have retired it. */
void stop_and_retire()
{
	ASSERT_EQ(stop_module(), PX4_OK);
	ASSERT_FALSE(ModuleBase::is_running(FixedwingAttitudeControl::desc));
	ASSERT_TRUE(wait_until([&] { return ledger().registration() == runwaytakeoff::CONSUMER_RETIRED; }))
			<< "the module stopped without retiring its registration";
}

} // namespace

// ---------------------------------------------------------------------------------------------------
// A consumer that never owned anything: created, registered, retired, rebuilt.
// ---------------------------------------------------------------------------------------------------
TEST(Phase5G005Lifecycle, no_ownership_create_and_rebuild)
{
	require_pristine_process();

	Airframe airframe;

	// First lifetime. There is no Phase 5 ownership anywhere in this process, so the settle has nothing
	// to clear and nothing to repair: it registers and is granted.
	start_and_settle(airframe);

	EXPECT_EQ(ledger().registration(), runwaytakeoff::CONSUMER_GRANTABLE);
	EXPECT_EQ(ledger().consumerInstance(), 1u);
	EXPECT_EQ(ledger().priorInstanceUnretired(), 0u);
	EXPECT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_NONE);
	EXPECT_EQ(ledger().allocations(), 0u) << "nothing reserved a heading, so nothing was allocated";
	EXPECT_FALSE(ledger().residueMarked());
	EXPECT_FALSE(ledger().faulted());
	EXPECT_EQ(ledger().processId(), 0u) << "no manager has bound a process identity in this process";

	// **The clear is not invoked when there is nothing left behind**, and the module states that on its
	// own topic rather than leaving it to the ledger. The clear is conditional on `residueMarked()`, and
	// the marker is the facility's record rather than this object's opinion -- so the executable form of
	// "not invoked" is a cycle that reports no Phase 5 act at all while nonetheless being grantable. A
	// cycle that had run it would have named a cleanup purpose and the token it cleared; this one names
	// neither, and it ran on a registration the facility granted.
	landing_gear_wheel_s frame{};
	ASSERT_TRUE(wait_until([&] { return airframe.wheel_frame_after(0, frame); }))
			<< "the granted consumer never published a wheel frame at all";
	EXPECT_EQ(frame.wheel_consumer_purpose, landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_LEGACY)
			<< "a clear ran over a facility with no residue recorded";
	EXPECT_EQ(frame.wheel_consumer_result, landing_gear_wheel_s::WHEEL_CONSUMER_RESULT_NONE);
	EXPECT_EQ(frame.wheel_consumer_owner_token, 0u);
	EXPECT_EQ(frame.wheel_consumer_instance, 0u);
	EXPECT_EQ(ledger().cleanupsCompleted(), 0u);
	EXPECT_EQ(ledger().receiptsAccepted(), 0u);

	stop_and_retire();
	EXPECT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_NONE);
	EXPECT_FALSE(ledger().residueMarked());

	// Second lifetime, over a registration that retired itself. This is the grant the facility's
	// `prior_instance_unretired` exists to distinguish: retired is what makes a rebuild grantable.
	start_and_settle(airframe);

	EXPECT_EQ(ledger().registration(), runwaytakeoff::CONSUMER_GRANTABLE);
	EXPECT_EQ(ledger().consumerInstance(), 2u);
	EXPECT_EQ(ledger().priorInstanceUnretired(), 0u);
	EXPECT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_NONE);
	EXPECT_FALSE(ledger().residueMarked());
	EXPECT_FALSE(ledger().faulted());
	EXPECT_GT(ledger().rebuildSequence(), 0u) << "each consumer object has to move the rebuild sequence";

	stop_and_retire();
}

// ---------------------------------------------------------------------------------------------------
// A consumer that really held the wheel, then stopped while still holding it, then was rebuilt.
// ---------------------------------------------------------------------------------------------------
TEST(Phase5G005Lifecycle, held_ownership_then_exit_and_rebuild)
{
	require_pristine_process();

	Airframe airframe;

	// The manager's side, in the order the manager does it: bind this process's identity, start the
	// consumer, then reserve.
	ledger().settleProcessIdentity(kBootNonce);
	start_and_settle(airframe);
	ASSERT_EQ(ledger().processId(), kBootNonce);

	OwnershipBinding binding{};
	bool allocated = false;
	ASSERT_EQ(reserve_vision(runwaytakeoff::Phase5Rollout::OWNER_VISION, kSessionId, binding, allocated),
		  runwaytakeoff::REGISTRY_OK);
	ASSERT_TRUE(allocated) << "a first reservation in a pristine process has to allocate";
	ASSERT_NE(binding.owner_token, 0u);
	ASSERT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_POSSIBLY_OWNED);

	// The consumer takes the reserved heading for real: the frame pair reaches `run_phase5_wheel_consumer`
	// through the module's own cycle, and the ledger moves to active on the consumer's word rather than
	// on the arbiter's.
	airframe.publish_vision_frame(binding.owner_token, 0.2f);

	ASSERT_TRUE(wait_until([&] { return ledger().obligation() == runwaytakeoff::OBLIGATION_ACTIVE; }))
			<< "the reserved heading was never taken by the running consumer";

	// The heading now has to come out of the wheel. Owed is the state the exit below must not lose.
	ledger().markOwed(hrt_absolute_time());
	ASSERT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_OWED);
	ASSERT_TRUE(ledger().residueMarked()) << "a reserved heading that reached the controller is residue";

	// Stop while still holding it. The wheel was never handed back, so the next object starts over a
	// live wheel state -- which is exactly what the residue marker is for.
	stop_and_retire();

	EXPECT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_OWED) << "the exit does not close the obligation";
	EXPECT_TRUE(ledger().residueMarked()) << "the exit does not clear the residue marker either";

	// Rebuild. The new object's settle sees the residue, clears its own controller state, and -- because
	// the instance that owns the heading proved it stopped -- saves the rebuild proof in place of an
	// acknowledgement it cannot give.
	start_and_settle(airframe);

	EXPECT_EQ(ledger().registration(), runwaytakeoff::CONSUMER_GRANTABLE);
	EXPECT_EQ(ledger().priorInstanceUnretired(), 0u) << "the consumer that held the wheel retired before it went";
	EXPECT_EQ(ledger().rebuildProofSequence(), ledger().rebuildSequence());
	EXPECT_FALSE(ledger().faulted()) << "a proven teardown is not a fault";

	// The manager reads the proof and the obligation closes as closed-by-rebuild, not as an
	// acknowledgement the object never made.
	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	EXPECT_TRUE(ledger().offerRebuildProof(hrt_absolute_time(), refusal));
	EXPECT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_CLOSED_BY_REBUILD);
	EXPECT_FALSE(ledger().residueMarked()) << "closing the obligation is what releases the residue marker";

	stop_and_retire();
}

// ---------------------------------------------------------------------------------------------------
// Two ownership rounds with different allocations and different residue.
// ---------------------------------------------------------------------------------------------------
TEST(Phase5G005Lifecycle, differing_allocation_and_storage_residue)
{
	require_pristine_process();

	Airframe airframe;

	ledger().settleProcessIdentity(kBootNonce);
	start_and_settle(airframe);

	// Round one: reserved, taken, and settled by an acknowledgement from the owning instance.
	OwnershipBinding first{};
	bool allocated = false;
	ASSERT_EQ(reserve_vision(runwaytakeoff::Phase5Rollout::OWNER_VISION, kSessionId, first, allocated),
		  runwaytakeoff::REGISTRY_OK);
	ASSERT_TRUE(allocated);
	airframe.publish_vision_frame(first.owner_token, -0.15f);
	ASSERT_TRUE(wait_until([&] { return ledger().obligation() == runwaytakeoff::OBLIGATION_ACTIVE; }));

	ASSERT_TRUE(ledger().residueMarked()) << "a reserved heading that reached the controller is residue";
	ASSERT_EQ(first.consumer_instance, ledger().consumerInstance())
			<< "the reservation names the instance that registered for it";

	// The manager's receipt is built from the binding the ledger issued -- the same fields the consumer
	// reports back on the wheel topic. The subject here is the lifecycle, so the receipt is taken from
	// the binding rather than read off the topic: the frame transport itself is what the reserved-vision
	// harness drives, and re-reading the topic here would only add the length of one module cycle to
	// when this scenario can observe the consumer's write.
	runwaytakeoff::CleanupReceipt receipt{};
	receipt.owner_token      = first.owner_token;
	receipt.process_id       = first.process_id;
	receipt.consumer_instance = first.consumer_instance;
	receipt.owner            = first.owner;
	receipt.result           = runwaytakeoff::CLEANUP_COMPLETED;

	airframe.publish_cleanup_frame(first.owner_token);

	// The consumer's own cycle is what clears the wheel, and the report it writes on that cycle is the
	// only place the clear is visible: `completeCleanup` leaves the ledger untouched. So the observation
	// is the report, and the manager-side counter is asserted *not* to have moved on it -- the counter
	// belongs to `recordReceipt`, and a test that waited on it would be waiting on its own next line.
	ASSERT_TRUE(airframe.wait_for_cleanup_report(first.owner_token))
			<< "the running consumer never reported the complete clear for the token it held";
	ASSERT_EQ(ledger().cleanupsCompleted(), 0u)
			<< "the counter moves on the manager's receipt, not on the consumer's clear";

	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	ASSERT_TRUE(ledger().recordReceipt(receipt, hrt_absolute_time(), refusal));
	ASSERT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_CLOSED_ACK);
	ASSERT_FALSE(ledger().residueMarked()) << "the acknowledgement releases the residue marker";
	ASSERT_EQ(ledger().cleanupsCompleted(), 1u) << "the acknowledgement is what counts the completion";
	ASSERT_EQ(ledger().allocations(), 1u);

	// A whole consumer lifetime between the rounds. This is what makes the second allocation an
	// allocation rather than a re-affirmation of the first: the object behind the token has gone.
	stop_and_retire();
	start_and_settle(airframe);

	// Round two: the facility has to allocate a *different* token and name a *different* instance. A
	// token reused across a rebuild would make "which ownership is this" unanswerable, which is the
	// whole job of the binding.
	OwnershipBinding second{};
	ASSERT_EQ(reserve_vision(runwaytakeoff::Phase5Rollout::OWNER_VISION, kSessionIdTwo, second, allocated),
		  runwaytakeoff::REGISTRY_OK);
	EXPECT_TRUE(allocated) << "a reservation over a rebuilt consumer is a new allocation";
	EXPECT_NE(second.owner_token, first.owner_token);
	EXPECT_EQ(second.consumer_instance, ledger().consumerInstance());
	EXPECT_NE(second.consumer_instance, first.consumer_instance)
			<< "the second reservation names the second object";
	EXPECT_EQ(ledger().allocations(), 2u);

	// The residue marker is per-round and not sticky: it is set again for the second ownership, and the
	// second acknowledgement is what releases it. Two rounds, two residue intervals, one clean end.
	airframe.publish_vision_frame(second.owner_token, 0.25f);
	ASSERT_TRUE(wait_until([&] { return ledger().obligation() == runwaytakeoff::OBLIGATION_ACTIVE; }));
	ledger().markOwed(hrt_absolute_time());
	EXPECT_TRUE(ledger().residueMarked()) << "the second round marks residue of its own";

	runwaytakeoff::CleanupReceipt second_receipt{};
	second_receipt.owner_token       = second.owner_token;
	second_receipt.process_id        = second.process_id;
	second_receipt.consumer_instance = second.consumer_instance;
	second_receipt.owner             = second.owner;
	second_receipt.result            = runwaytakeoff::CLEANUP_COMPLETED;

	airframe.publish_cleanup_frame(second.owner_token);
	ASSERT_TRUE(airframe.wait_for_cleanup_report(second.owner_token))
			<< "the rebuilt consumer never reported the complete clear for the token it held";

	refusal = runwaytakeoff::REGISTRY_OK;
	ASSERT_TRUE(ledger().recordReceipt(second_receipt, hrt_absolute_time(), refusal));
	EXPECT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_CLOSED_ACK);
	EXPECT_EQ(ledger().cleanupsCompleted(), 2u);
	EXPECT_FALSE(ledger().residueMarked());
	EXPECT_FALSE(ledger().faulted());

	stop_and_retire();
}

// ---------------------------------------------------------------------------------------------------
// A status naming the previous instance, read before the new instance has registered.
// ---------------------------------------------------------------------------------------------------
TEST(Phase5G005Lifecycle, old_topic_read_before_new_instance_registration)
{
	require_pristine_process();

	Airframe airframe;

	ledger().settleProcessIdentity(kBootNonce);
	start_and_settle(airframe);

	OwnershipBinding binding{};
	bool allocated = false;
	ASSERT_EQ(reserve_vision(runwaytakeoff::Phase5Rollout::OWNER_VISION, kSessionId, binding, allocated),
		  runwaytakeoff::REGISTRY_OK);
	airframe.publish_vision_frame(binding.owner_token, 0.3f);
	ASSERT_TRUE(wait_until([&] { return ledger().obligation() == runwaytakeoff::OBLIGATION_ACTIVE; }));
	const uint64_t old_token = binding.owner_token;
	const uint32_t old_instance = ledger().consumerInstance();
	const uint32_t old_rebuild_sequence = ledger().rebuildSequence();

	stop_and_retire();

	// The status topic still carries the frame the retired instance was acting on. It is not withdrawn
	// when that instance goes -- nothing in the design withdraws it -- so the rebuilt object starts in a
	// process where a Phase 5 frame naming the ownership before it is sitting on the topic.
	airframe.publish_vision_frame(old_token, 0.4f);

	// The manager's read of the ledger *before* the rebuilt instance has registered. This is the read
	// the snapshot pair exists for: the answer is the retired instance's, and it is not a registration
	// any consumer can be granted against. The obligation is deliberately left open -- this run never
	// marked it owed -- so the rebuild has something to inherit.
	const runwaytakeoff::RegistrationSnapshot stale = ledger().snapshot();
	EXPECT_EQ(stale.consumer_instance, old_instance);
	EXPECT_EQ(stale.registration, runwaytakeoff::CONSUMER_RETIRED)
			<< "a registration read before the rebuild must not be grantable";
	EXPECT_EQ(stale.owner_token, old_token) << "the binding survives the instance that held it";
	EXPECT_NE(stale.obligation, runwaytakeoff::OBLIGATION_NONE) << "the previous instance left it open";

	start_module();
	ASSERT_TRUE(ModuleBase::is_running(FixedwingAttitudeControl::desc));
	airframe.publish_attitude();

	ASSERT_TRUE(wait_until([&] { return ledger().registration() == runwaytakeoff::CONSUMER_GRANTABLE; }));

	const hrt_abstime before = hrt_absolute_time();
	ASSERT_TRUE(wait_until([&] { return airframe.saw_wheel_frame_after(before); }));

	// The new instance is a different object, and the ledger says so. The stale frame did not become an
	// ownership under the previous instance's name.
	EXPECT_EQ(ledger().consumerInstance(), old_instance + 1u);
	EXPECT_EQ(ledger().priorInstanceUnretired(), 0u) << "the previous instance retired before it went";

	// **The property the scenario is for.** A frame sitting on the topic is not a receipt. However the
	// facility treats the surviving reservation, the stale read cannot close it: `CLOSED_ACK` is only
	// ever produced by a receipt naming the instance the ledger reserved for, and no instance ever
	// answered for this frame. A stale topic read that closed an obligation is the failure this asserts
	// against -- the alternative routes (left open, or closed by the proof the rebuild saves) are both
	// refusals of the stale read and either is acceptable.
	EXPECT_NE(ledger().obligation(), runwaytakeoff::OBLIGATION_CLOSED_ACK)
			<< "a stale frame closed an obligation no consumer acknowledged";

	// The pair is what makes that read trustworthy: a reader that saw the registration move knows to
	// read again rather than trust either half.
	const runwaytakeoff::RegistrationSnapshot rebuilt = ledger().snapshot();
	EXPECT_FALSE(runwaytakeoff::registrationUnchanged(stale, rebuilt))
			<< "the rebuild has to be visible to a reader that took a pair around it";
	EXPECT_NE(rebuilt.rebuild_sequence, old_rebuild_sequence);
	EXPECT_EQ(rebuilt.consumer_instance, old_instance + 1u);

	// Whatever the new instance reports, it reports as itself: a frame naming a Phase 5 purpose names
	// the running instance and the ledger's token, never the object that has gone.
	landing_gear_wheel_s frame{};

	if (airframe.wheel_frame_after(before, frame)
	    && frame.wheel_consumer_purpose != landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_LEGACY) {
		EXPECT_EQ(frame.wheel_consumer_instance, ledger().consumerInstance());
		EXPECT_EQ(frame.wheel_consumer_owner_token, ledger().ownerToken());
	}

	stop_and_retire();
}

// ---------------------------------------------------------------------------------------------------
// A start that fails, and a start that never reaches its first cycle.
// ---------------------------------------------------------------------------------------------------
TEST(Phase5G005Lifecycle, init_failure_gets_no_grantable_registration)
{
	require_pristine_process();

	Airframe airframe;

	// **What is reachable here, and what is not.** A forced failure *inside* `FixedwingAttitudeControl::
	// init()` is not reachable through the production entry point in this harness: `init()` makes exactly
	// one demand, `_att_sub.registerCallback()`, and that returns false only when uORB cannot name the
	// topic for `vehicle_attitude` -- a topic which exists, in a process whose uORB is initialised by
	// `gtest_functional_main`. Manufacturing the failure would mean reaching past the entry point into
	// the object, which is the substitution this test exists to avoid. What *is* reachable, and is
	// asserted below, are the two real ways a start leaves the facility with no grantable consumer:
	// a refused start, and a start whose first cycle never runs.
	//
	// A start the descriptor refuses, because the module is already running. No second object is
	// constructed, so no second `beginConsumer` may appear either.
	ASSERT_EQ(start_module(), PX4_OK);
	airframe.publish_airframe();
	airframe.publish_attitude();
	ASSERT_TRUE(wait_until([&] { return ledger().registration() == runwaytakeoff::CONSUMER_GRANTABLE; }));

	const uint32_t instance = ledger().consumerInstance();
	ASSERT_NE(instance, 0u);

	EXPECT_NE(start_module(), PX4_OK) << "a start over a running module is refused";
	EXPECT_EQ(ledger().consumerInstance(), instance)
			<< "a refused start constructs no object, so it registers no consumer";
	EXPECT_EQ(ledger().registration(), runwaytakeoff::CONSUMER_GRANTABLE);
	EXPECT_FALSE(ledger().residueMarked());
	EXPECT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_NONE);

	stop_and_retire();
	ASSERT_EQ(ledger().registration(), runwaytakeoff::CONSUMER_RETIRED);

	// Nothing the refused start did was recorded as owned: a fresh object over that retired registration
	// is granted, names no unretired predecessor and raises no fault. Asserted here, before the case
	// below, because that case leaves the process unable to run another module.
	start_and_settle(airframe);

	EXPECT_EQ(ledger().registration(), runwaytakeoff::CONSUMER_GRANTABLE);
	EXPECT_EQ(ledger().priorInstanceUnretired(), 0u);
	EXPECT_FALSE(ledger().faulted());
	EXPECT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_NONE);
	EXPECT_FALSE(ledger().residueMarked());

	stop_and_retire();

	// A start whose first cycle never runs. The object is constructed and `init()` succeeds -- the
	// callback is registered -- but nothing publishes `vehicle_attitude`, so no callback fires, no work
	// item is scheduled, and no `Run()` ever executes. The registry is the observable: a consumer that
	// never reached its first cycle has no registration, so there is nothing to grant, and there is
	// nothing left behind for a rebuild to inherit.
	//
	// **This case is last, and the reason is in the case itself.** The exit request is read in `Run()`,
	// and this object never had one, so `ModuleBase::stop` waits out its bound and then forces the task
	// down -- a forced stop that takes the process's controller work queue with it. Anything scheduled
	// after it in this process cannot run, so a scenario that asserted a later rebuild would be asserting
	// against a queue that no longer exists. The claim this case can make is the one below, and it is
	// made before the stop rather than after it.
	const uint32_t instance_before = ledger().consumerInstance();

	ASSERT_EQ(start_module(), PX4_OK);
	ASSERT_TRUE(ModuleBase::is_running(FixedwingAttitudeControl::desc));

	// Long enough that a scheduled cycle would certainly have run.
	px4_usleep(200000);

	EXPECT_EQ(ledger().registration(), runwaytakeoff::CONSUMER_RETIRED)
			<< "an object that never ran a cycle must not change the registration left by the last one";
	EXPECT_EQ(ledger().consumerInstance(), instance_before)
			<< "an object that never ran a cycle takes no instance";
	EXPECT_FALSE(ledger().residueMarked());
	EXPECT_FALSE(ledger().faulted());
	EXPECT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_NONE);

	// The stop records the case rather than tolerating it: a module that never ran a cycle cannot observe
	// the exit request, so the stop is the forced one. A tolerant assertion here would let a future change
	// that made this stop graceful pass without anyone noticing the case had stopped being the case.
	EXPECT_NE(stop_module(), PX4_OK)
			<< "an object whose first cycle never ran cannot observe the exit request";
	ASSERT_FALSE(ModuleBase::is_running(FixedwingAttitudeControl::desc))
			<< "the forced stop still has to take the task down";
	EXPECT_EQ(ledger().registration(), runwaytakeoff::CONSUMER_RETIRED)
			<< "a forced stop leaves the registration the last real object retired";
}

// ---------------------------------------------------------------------------------------------------
// The consumer and the manager rebuilt in either order.
// ---------------------------------------------------------------------------------------------------
TEST(Phase5G005Lifecycle, consumer_and_manager_rebuilt_in_either_order)
{
	require_pristine_process();

	Airframe airframe;

	ledger().settleProcessIdentity(kBootNonce);

	// --- order one: the manager reserves before the consumer has been rebuilt ------------------------
	//
	// Start the consumer, take an ownership, and leave it open with the residue marked by stopping the
	// object while it still holds the wheel.
	start_and_settle(airframe);

	OwnershipBinding held{};
	bool allocated = false;
	ASSERT_EQ(reserve_vision(runwaytakeoff::Phase5Rollout::OWNER_VISION, kSessionId, held, allocated),
		  runwaytakeoff::REGISTRY_OK);
	airframe.publish_vision_frame(held.owner_token, 0.1f);
	ASSERT_TRUE(wait_until([&] { return ledger().obligation() == runwaytakeoff::OBLIGATION_ACTIVE; }));
	ledger().markOwed(hrt_absolute_time());

	stop_and_retire();

	ASSERT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_OWED);

	// The manager comes back first: with no consumer registered at all, there is nothing to reserve the
	// wheel for, and the facility has to say so rather than hand a heading to a wheel nobody is holding.
	OwnershipBinding premature{};
	EXPECT_NE(reserve_vision(runwaytakeoff::Phase5Rollout::OWNER_VISION, kSessionIdTwo, premature, allocated),
		  runwaytakeoff::REGISTRY_OK)
			<< "an OWED obligation with no consumer must refuse a new reservation";
	EXPECT_NE(ledger().lastRefusal(), runwaytakeoff::REGISTRY_OK);
	EXPECT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_OWED);
	EXPECT_TRUE(ledger().residueMarked()) << "a refused reservation must not release the residue";

	// Now the consumer rebuilds. Its settle clears the state the old ownership left and, because the
	// teardown was proven, offers the rebuild proof in place of the acknowledgement it cannot give.
	start_and_settle(airframe);

	ASSERT_EQ(ledger().registration(), runwaytakeoff::CONSUMER_GRANTABLE);
	ASSERT_EQ(ledger().rebuildProofSequence(), ledger().rebuildSequence());

	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	ASSERT_TRUE(ledger().offerRebuildProof(hrt_absolute_time(), refusal));
	ASSERT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_CLOSED_BY_REBUILD);
	ASSERT_FALSE(ledger().residueMarked());

	// Only now, with the old obligation closed and the residue released, is a fresh ownership available
	// -- and it is a new allocation, not the dead one re-affirmed.
	OwnershipBinding fresh{};
	ASSERT_EQ(reserve_vision(runwaytakeoff::Phase5Rollout::OWNER_VISION, kSessionIdTwo, fresh, allocated),
		  runwaytakeoff::REGISTRY_OK);
	EXPECT_TRUE(allocated);
	EXPECT_NE(fresh.owner_token, held.owner_token);
	EXPECT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_POSSIBLY_OWNED);

	stop_and_retire();

	// --- order two: the consumer rebuilds before the manager -------------------------------------------------
	//
	// Same ownership, left open again, but this time the object comes back before the manager does
	// anything. What does *not* differ is that the reservation still has to wait for the closure: an open
	// obligation refuses a new owner whoever rebuilt first, and the manager that arrived second meets the
	// same refusal the manager that arrived first did. The orders differ in who closes it, not in whether
	// it has to be closed.
	start_and_settle(airframe);

	OwnershipBinding premature_second{};
	EXPECT_EQ(reserve_vision(runwaytakeoff::Phase5Rollout::OWNER_VISION, kSessionIdTwo, premature_second, allocated),
		  runwaytakeoff::REGISTRY_REFUSED_OBLIGATION_OPEN)
			<< "an open obligation refuses a new reservation in either order";
	EXPECT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_POSSIBLY_OWNED);
	EXPECT_TRUE(ledger().residueMarked()) << "a refused reservation must not release the residue";

	// The rebuild saved the proof before the manager asked for it. Reading it is the whole difference
	// between this order and the other -- the act is the manager's, the evidence was already there.
	ASSERT_TRUE(ledger().offerRebuildProof(hrt_absolute_time(), refusal));
	ASSERT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_CLOSED_BY_REBUILD);
	ASSERT_FALSE(ledger().residueMarked());

	// Only now does the reservation land, on a consumer that already exists, is already clean, and did
	// not have to be rebuilt again for it.
	OwnershipBinding second{};
	ASSERT_EQ(reserve_vision(runwaytakeoff::Phase5Rollout::OWNER_VISION, kSessionIdTwo, second, allocated),
		  runwaytakeoff::REGISTRY_OK);
	EXPECT_TRUE(allocated);
	EXPECT_NE(second.owner_token, held.owner_token);
	EXPECT_NE(second.owner_token, fresh.owner_token);

	airframe.publish_vision_frame(second.owner_token, -0.2f);
	ASSERT_TRUE(wait_until([&] { return ledger().obligation() == runwaytakeoff::OBLIGATION_ACTIVE; }));
	ledger().markOwed(hrt_absolute_time());

	stop_and_retire();

	ASSERT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_OWED);

	start_and_settle(airframe);

	ASSERT_EQ(ledger().registration(), runwaytakeoff::CONSUMER_GRANTABLE);
	ASSERT_FALSE(ledger().faulted());
	ASSERT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_OWED) << "the proof is the manager's to read";

	ASSERT_TRUE(ledger().offerRebuildProof(hrt_absolute_time(), refusal));
	EXPECT_EQ(ledger().obligation(), runwaytakeoff::OBLIGATION_CLOSED_BY_REBUILD);
	EXPECT_FALSE(ledger().residueMarked());

	// In both orders the same three things hold, and they are what "either order" has to mean: no
	// double ownership, the obligation closed exactly once, and a token that moved.
	//
	// "Closed by the proof, not by an acknowledgement" is stated as the accepted-receipt count rather
	// than as the completed-cleanup count: a consumer that sat on a live heading past its own lease
	// would legitimately complete a cleanup on its own initiative, and that route is the consumer's,
	// not the manager's closure. An accepted receipt is the one thing neither round produced.
	EXPECT_EQ(ledger().receiptsAccepted(), 0u) << "no acknowledgement closed either round";
	EXPECT_GE(ledger().allocations(), 3u);

	stop_and_retire();
}
