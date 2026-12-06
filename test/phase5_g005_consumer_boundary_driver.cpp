/**
 * @file phase5_g005_consumer_boundary_driver.cpp
 *
 * Test-only driver for the three Phase 5 wheel-consumer boundaries that no existing facility drives.
 *
 * Why this file exists
 * --------------------
 * The Phase 5 wheel-consumer path inside `FixedwingAttitudeControl::run_phase5_wheel_consumer` has
 * four observable boundaries, and the existing suites between them cover only some:
 *
 *   * the purpose/token guard (`:344`) -- driven by `phase5_g005_phase3_legacy_status_probe.cpp`,
 *     which publishes a real `FRAME_PURPOSE_LEGACY` / token-0 status through the real wheel block;
 *   * the granted-ownership claim and the OWED/CLOSED lifecycles -- driven by
 *     `Phase5G005LifecycleTest.cpp` (the real module on the real work queue) and by
 *     `phase5_reserved_vision_harness.cpp` (the real arbiter, `Phase5Rollout.cpp`, with
 *     `Inputs::phase5_registry` attached);
 *   * the **freshness refusal at `:357`** and the **consumer lease at `:332`** -- driven by
 *     *nothing*. `test/phase5_reserved_vision_production_test.py` currently covers both as
 *     **source text**: `test_the_lease_outlives_a_manager_that_stops_publishing` reads the function
 *     body out of `FixedwingAttitudeControl.cpp` and asserts the ordering of the checks with
 *     `index()`/`count()`. That proves the code says the right thing in the right order; it does not
 *     execute the boundary, and it cannot see whether the release the boundary is meant to reach
 *     actually runs.
 *
 * This driver executes those, and the one pairing differential beside them, on the host:
 *
 *   `section=freshness`  The same reserved token, published twice, with the **only** difference being
 *                        the stamp on the status and on the runway frame: 2 s old on the first
 *                        cycle, current on the second. Because the two stamps are always *equal* to
 *                        each other, the consumer's `frame_bound` identity check is true on both
 *                        cycles, so the pairing cannot explain a difference. The ledger is the
 *                        tie-breaker and it is unambiguous: `reserveVision` leaves the obligation
 *                        `POSSIBLY_OWNED`, and the only thing that moves it to `ACTIVE` is a
 *                        `consumeVision` the consumer reaches only if the freshness guard did *not*
 *                        return. So `possibly_owned` vs `active` after the two cycles is a direct
 *                        observation of that guard, not an inference from it.
 *   `section=claim`      The granted cycle, printed with the consumer's own internals
 *                        (`_phase5_had_ownership`, `_phase5_owned_token`, `_phase5_lease_deadline_us`)
 *                        and the report it puts on the frame, so the lease start is a measured
 *                        instant rather than a claim about one.
 *   `section=frameless`  Cycles with no runway frame and no status at all -- the manager stopped, or
 *                        its frames were dropped, which is exactly the case the lease exists for.
 *                        The clock advances by the module's own 20 ms per cycle and every cycle is
 *                        printed, so the cycle on which `hrt_absolute_time()` first reaches the
 *                        deadline is visible, together with what changed on it and what did not.
 *   `section=closure`    The receipt the release produced, fed back to the ledger, closing the
 *                        obligation as `CLOSED_ACK`; then a second ownership reserved and consumed, and
 *                        the same token consumed again, which is what a "retained old target" frame
 *                        looks like at this boundary.
 *   `section=pairing`    The **frame-pairing differential**, and the reason it is here. F1's
 *                        counterexample is a VISION status whose stamp differs from the
 *                        `fixed_wing_runway_control` stamp: `frame_bound` at `:372` is then false, the
 *                        grant at `:378` is skipped, and the frame takes the arm at `:405-407`. That is
 *                        the *same* arm a refused `consumeVision` takes, so a tape showing the arm on a
 *                        `bound=0` cycle does not say which of the two caused it -- and the Phase-3
 *                        probe's back-dated cycles show the arm on a `bound=1` cycle as well, so the
 *                        ledger alone is sufficient. Two cycles here hold session, token, purpose,
 *                        heading and freshness equal and differ **only** in the pairing (one
 *                        microsecond on the status stamp), and the ledger is asked about that same
 *                        token between them, so its own verdict is on the tape next to both. This is
 *                        the only facility that can carry the comparison: it holds a real reservation
 *                        and prints the ledger, and the two-tree production driver cannot reach the
 *                        grant at all (the pre-change tree has no registry -- `Phase5Rollout.h` there
 *                        has no `Phase5WheelConsumerRegistry`, and `grep -ci phase5` over its
 *                        `FixedwingAttitudeControl.hpp` is 0).
 *
 * What it does not do
 * -------------------
 * It asserts nothing. It is a tape, like the production driver: the values are printed with their bit
 * patterns and the ledger's own token names, and the reader decides. It never edits a production
 * file, never attaches a `source_override` (it reads consumer members the pre-change tree does not
 * have, so it is compiled against the working tree only), starts no simulator, and touches no
 * baseline copy.
 *
 * The runtime is the binding harness's own, included with its `main` renamed, for the reason the
 * production driver gives: a second hand-written scaffold would be a second thing that could be
 * wrong. The `private` redefinition is scoped to the one include that needs it, as there.
 */

#define main phase5_navigator_landing_binding_harness_main
#include "phase5_navigator_landing_binding_harness.cpp"
#undef main

#define private public
#include "FixedwingAttitudeControl.hpp"
#undef private

// The arbitration's own status topic and the wheel-consumer report. Named by this file rather than
// inherited, for the reason the production driver gives: a driver that named them through whatever a
// particular tree happened to include would be a driver whose include set is a property of the tree.
#include <uORB/topics/phase5_rollout_status.h>

#include <cstdint>
#include <cstdio>
#include <cstring>

namespace
{

using runwaytakeoff::Phase5WheelConsumerRegistry;
using runwaytakeoff::OwnershipBinding;
using runwaytakeoff::CleanupReceipt;

constexpr unsigned char kCbPoison = 0x3f;

// The identity a real manager binds from the boot nonce PX4 generates for the power-on, and the two
// sessions the reservations below are made for. None of the three is zero, because zero is what "no
// process" and "no session" mean to the facility.
constexpr uint64_t kCbBootNonce = 0x00000000beefcafeull;
constexpr uint64_t kCbSessionOne = 0x0000000000000b01ull;
constexpr uint64_t kCbSessionTwo = 0x0000000000000b02ull;
constexpr uint64_t kCbSessionThree = 0x0000000000000b03ull;

// The consumer's own freshness bound, restated here to state how far the stale status is back-dated:
// the section's whole point is which side of this number the stamp is on.
constexpr uint64_t kCbFreshnessUs = 1'000'000ull;

Phase5WheelConsumerRegistry &cbLedger()
{
	return runwaytakeoff::phase5WheelConsumerRegistry();
}

void cbPoison(void *const storage, const size_t bytes)
{
	std::memset(storage, kCbPoison, bytes);
}

// Bit patterns, not decimals: a rendering layer in the middle of a tape would round whatever it did
// not hide, and the fields below are compared by a reader across cycles.
void cbEmit(const char *section, const int cycle, const char *name, const float value)
{
	uint32_t bits = 0u;
	std::memcpy(&bits, &value, sizeof(bits));
	std::printf("VALUE %s %d %s %08x\n", section, cycle, name, bits);
}

alignas(FixedwingAttitudeControl) unsigned char cb_storage[sizeof(FixedwingAttitudeControl)];
FixedwingAttitudeControl *cb_wheel = nullptr;

int cb_cycle = 0;
int cb_run_entries = 0;

// The ledger's state, in the ledger's own words. Printed after every cycle that can have moved it,
// because the obligation and the residue marker are the two facts this driver is using as its
// tie-breaker and neither is visible on any topic.
void cbLedgerLine(const char *tag)
{
	const Phase5WheelConsumerRegistry &l = cbLedger();
	std::printf("LEDGER %s registration=%s instance=%u prior_unretired=%u process_id=%llu "
		    "obligation=%s token=%llu allocations=%u cleanups=%u receipts=%u/%u residue=%d fault=%d "
		    "last_refusal=%s\n",
		    tag,
		    Phase5WheelConsumerRegistry::registrationToken(l.registration()),
		    (unsigned)l.consumerInstance(), (unsigned)l.priorInstanceUnretired(),
		    (unsigned long long)l.processId(),
		    Phase5WheelConsumerRegistry::obligationToken(l.obligation()),
		    (unsigned long long)l.ownerToken(), (unsigned)l.allocations(),
		    (unsigned)l.cleanupsCompleted(), (unsigned)l.receiptsAccepted(),
		    (unsigned)l.receiptAttempts(), l.residueMarked() ? 1 : 0, l.faulted() ? 1 : 0,
		    Phase5WheelConsumerRegistry::refusalToken(l.lastRefusal()));
}

// The consumer object's own record, which is the half of the protocol no topic carries. Every one of
// these is written by `run_phase5_wheel_consumer` alone.
void cbConsumerLine(const char *tag)
{
	std::printf("CONSUMER %s had_ownership=%d owned_token=%llu lease_deadline_us=%llu "
		    "frame_refused=%d report=%u/%u/%llu process=%llu instance=%u owner=%u\n",
		    tag, cb_wheel->_phase5_had_ownership ? 1 : 0,
		    (unsigned long long)cb_wheel->_phase5_owned_token,
		    (unsigned long long)cb_wheel->_phase5_lease_deadline_us,
		    cb_wheel->_phase5_frame_refused ? 1 : 0,
		    (unsigned)cb_wheel->_phase5_report_purpose, (unsigned)cb_wheel->_phase5_report_result,
		    (unsigned long long)cb_wheel->_phase5_report_token,
		    (unsigned long long)cb_wheel->_phase5_report_process_id,
		    (unsigned)cb_wheel->_phase5_report_instance, (unsigned)cb_wheel->_phase5_report_owner);
}

// The report as it reached the wire. The frame is the only thing the reservation side ever sees, so
// the report is read back off the topic rather than taken from the members printed above.
void cbFrameLine(const char *tag, const landing_gear_wheel_s &wheel, const bool published)
{
	// The final wheel output is printed as a bit pattern beside its finiteness flag: the flag alone
	// says whether the wheel was commanded, and the pattern is what says with what.
	uint32_t normalized_bits = 0u;
	std::memcpy(&normalized_bits, &wheel.normalized_wheel_setpoint, sizeof(normalized_bits));

	std::printf("FRAME %s published=%d purpose=%u result=%u token=%llu process=%llu instance=%u "
		    "owner=%u normalized=%d normalized_bits=%08x\n",
		    tag, published ? 1 : 0, (unsigned)wheel.wheel_consumer_purpose,
		    (unsigned)wheel.wheel_consumer_result,
		    (unsigned long long)wheel.wheel_consumer_owner_token,
		    (unsigned long long)wheel.wheel_consumer_process_id,
		    (unsigned)wheel.wheel_consumer_instance, (unsigned)wheel.wheel_consumer_owner,
		    PX4_ISFINITE(wheel.normalized_wheel_setpoint) ? 1 : 0, normalized_bits);
}

// The vehicle state the wheel block reads, published on this cycle's clock. The clock advance is the
// module's own 20 ms, so a lease that lapses does so over the same number of cycles it would in a
// flight and every `dt` inside `Run()` stays a real one. Mirrors the production driver and the
// Phase-3 probe; the ground speed is above the 1 m/s the wheel controller only integrates past, so a
// cycle that clears state is distinguishable from one that never ran.
void cbPublishVehicleState(const float yaw_rad, const float vx)
{
	g_now += 20'000ull;

	vehicle_attitude_s attitude{};
	attitude.timestamp = g_now;
	attitude.timestamp_sample = g_now;
	const matrix::Quatf q(matrix::Eulerf(0.f, 0.f, yaw_rad));
	q.copyTo(attitude.q);
	sim_publish(ORB_ID(vehicle_attitude), attitude);

	vehicle_status_s status{};
	status.timestamp = g_now;
	status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
	sim_publish(ORB_ID(vehicle_status), status);

	vehicle_control_mode_s control{};
	control.timestamp = g_now;
	control.flag_control_auto_enabled = true;
	sim_publish(ORB_ID(vehicle_control_mode), control);

	vehicle_land_detected_s land{};
	land.timestamp = g_now;
	land.landed = true;
	sim_publish(ORB_ID(vehicle_land_detected), land);

	vehicle_local_position_s local{};
	local.timestamp = g_now;
	local.xy_valid = true;
	local.v_xy_valid = true;
	local.vx = vx;
	sim_publish(ORB_ID(vehicle_local_position), local);

	vehicle_angular_velocity_s rates{};
	rates.timestamp = g_now;
	rates.xyz[2] = 0.1f;
	sim_publish(ORB_ID(vehicle_angular_velocity), rates);

	manual_control_setpoint_s manual{};
	manual.timestamp = g_now;
	manual.yaw = 0.25f;
	sim_publish(ORB_ID(manual_control_setpoint), manual);
}

/**
 * One wheel cycle, with every input the consumer reads stated explicitly.
 *
 * `status_present` decides whether `phase5_rollout_status` is published or withdrawn; `status_age_us`
 * back-dates **both** the status and the runway frame by the same amount, which is what leaves the
 * consumer's `frame_bound` pairing true while moving the stamp on the far side of the freshness
 * bound. `runway_present` decides whether there is a runway frame at all, which is the shape of a
 * cycle whose manager has stopped publishing. `status_offset_us` is the one field that moves the two
 * stamps **apart**: it leaves the runway frame on `g_now - age_us` and back-dates the status by this
 * many microseconds further, which is a pairing mismatch inside the freshness bound -- the only way
 * to reach `frame_bound` false with a status the consumer will still act on. It is zero everywhere
 * except in the pairing section, so the cycles of every earlier section are unchanged.
 */
struct CbStatus {
	bool present{false};
	uint8_t purpose{phase5_rollout_status_s::FRAME_PURPOSE_LEGACY};
	uint64_t token{0};
	uint64_t age_us{0};
	uint64_t status_offset_us{0};
};

void cbCycle(const char *section, const char *tag, const float yaw_rad, const float vx,
	     const bool runway_present, const bool frame_enabled, const float heading,
	     const CbStatus &st)
{
	const int index = cb_cycle++;

	cbPublishVehicleState(yaw_rad, vx);

	if (runway_present) {
		fixed_wing_runway_control_s runway{};
		runway.timestamp = g_now - st.age_us;
		runway.wheel_steering_enabled = frame_enabled;
		runway.wheel_steering_neutral = false;
		runway.wheel_steering_heading_rad = heading;
		runway.wheel_steering_nudging_rate = 0.f;
		sim_publish(ORB_ID(fixed_wing_runway_control), runway);

	} else {
		sim_withdraw(ORB_ID(fixed_wing_runway_control));
	}

	// The consumer's `frame_bound` pairing is `runway_control.timestamp == status.timestamp`. Both
	// stamps are derived from the same `g_now - st.age_us` unless `status_offset_us` is set, so the
	// pairing is true when there is a status and a runway frame and the offset is zero. Every section
	// before `pairing` leaves the offset at zero, where the pairing is therefore never the variable a
	// difference can be attributed to; the `pairing` section sets it and the pairing is then the only
	// variable.
	const bool bound = st.present && runway_present && st.status_offset_us == 0;

	if (st.present) {
		phase5_rollout_status_s s{};
		s.timestamp = g_now - st.age_us - st.status_offset_us;
		s.frame_purpose = st.purpose;
		s.ownership_token = st.token;
		sim_publish(ORB_ID(phase5_rollout_status), s);

	} else {
		sim_withdraw(ORB_ID(phase5_rollout_status));
	}

	// Withdrawn before the run, so a cycle that publishes no wheel cannot be read as one that
	// published the previous cycle's.
	sim_withdraw(ORB_ID(landing_gear_wheel));

	++cb_run_entries;
	cb_wheel->Run();

	landing_gear_wheel_s wheel{};
	const bool published = sim_read(ORB_ID(landing_gear_wheel), wheel);

	std::printf("CYCLE %s %d tag=%s now_us=%llu runway=%d status=%d bound=%d status_age_us=%llu\n",
		    section, index, tag, (unsigned long long)g_now, runway_present ? 1 : 0,
		    st.present ? 1 : 0, bound ? 1 : 0, (unsigned long long)st.age_us);
	cbEmit(section, index, "vehicle_yaw_rad", yaw_rad);
	cbEmit(section, index, "frame_heading_rad", heading);
	cbEmit(section, index, "steering_wheel_yaw_setpoint", cb_wheel->_steering_wheel_yaw_setpoint);
	cbConsumerLine(tag);
	cbFrameLine(tag, wheel, published);
}

} // namespace

// =====================================================================================================
// The driver
// =====================================================================================================

int main()
{
	// Unbuffered, so the cycles a crash interrupts are still on stdout.
	std::setvbuf(stdout, nullptr, _IONBF, 0);

	std::printf("DRIVER phase5_g005_consumer_boundary_driver storage_poison=%02x\n",
		    static_cast<unsigned>(kCbPoison));

	topics().clear();
	dataman_store().clear();
	param_overrides().clear();
	g_now = 90'000'000ull;

	// The feature set the wheel block's own gate is defined over. Set before the object exists
	// because the controller reads its gains once, in the constructor.
	sim_set_int("FW_W_EN", 1);
	sim_set_float("FW_WR_P", 0.5f);
	sim_set_float("FW_WR_I", 0.1f);
	sim_set_float("FW_WR_TC", 0.5f);
	sim_set_float("FW_W_RMAX", 30.f);
	sim_set_float("FW_AIRSPD_STALL", 8.f);

	// The manager's side of the identity, before the consumer registers: the facility refuses every
	// new owner until a process identity is settled, which is why a real manager binds this from the
	// boot nonce before it reserves anything.
	cbLedger().settleProcessIdentity(kCbBootNonce);

	// Poisoned, not zeroed, for the reason the production driver gives: the wheel controller the
	// attitude controller holds carries three fields with no declared starting value, and this object
	// is placed over bytes this driver chose.
	cbPoison(cb_storage, sizeof(cb_storage));
	cb_wheel = new (cb_storage) FixedwingAttitudeControl();

	std::printf("SETUP boot_nonce=%llu session_one=%llu session_two=%llu\n",
		    (unsigned long long)kCbBootNonce, (unsigned long long)kCbSessionOne,
		    (unsigned long long)kCbSessionTwo);

	// ---------------------------------------------------------------------------------------------
	// 0. Registration. The first `Run()` is where `settle_phase5_registration` takes the consumer
	//    instance and asks for the grant, so this cycle exists to have one and its report is expected
	//    to be empty: no status named a Phase 5 purpose.
	// ---------------------------------------------------------------------------------------------
	{
		CbStatus none;
		cbCycle("registration", "reg0", 0.10f, 3.f, true, true, 0.25f, none);
		cbLedgerLine("registration");
	}

	// ---------------------------------------------------------------------------------------------
	// 1. The reservation, made the way the arbiter makes it: the facility fills the process identity
	//    and the consumer instance from its own records, and the caller supplies only the owner and
	//    the session. The obligation lands on POSSIBLY_OWNED -- a claim nobody has read anything
	//    against yet.
	// ---------------------------------------------------------------------------------------------
	uint64_t token_one = 0;
	{
		OwnershipBinding binding{};
		bool allocated = false;
		const uint8_t result = cbLedger().reserveVision(runwaytakeoff::Phase5Rollout::OWNER_VISION,
				      kCbSessionOne, g_now, binding, allocated);
		token_one = binding.owner_token;
		std::printf("RESERVE one result=%u allocated=%d token=%llu process_id=%llu instance=%u owner=%u\n",
			    (unsigned)result, allocated ? 1 : 0, (unsigned long long)binding.owner_token,
			    (unsigned long long)binding.process_id, (unsigned)binding.consumer_instance,
			    (unsigned)binding.owner);
		cbLedgerLine("after_reserve_one");
	}

	// ---------------------------------------------------------------------------------------------
	// 2. The freshness differential.
	//
	//    Both cycles publish the *same* reserved token under the same purpose, and on both cycles the
	//    status stamp equals the runway frame stamp, so `frame_bound` is true on both and the pairing
	//    is not a variable. The only thing that changes is the age of that shared stamp: past the
	//    consumer's own 1 s bound on the first cycle, current on the second.
	//
	//    The ledger answers which guard fired. `consumeVision` is the only writer that moves the
	//    obligation to ACTIVE, and the consumer reaches it only by falling past `:357`. So
	//    `possibly_owned` after the stale cycle is the guard in force, and `active` after the fresh
	//    one is the guard not in force.
	// ---------------------------------------------------------------------------------------------
	{
		CbStatus stale;
		stale.present = true;
		stale.purpose = phase5_rollout_status_s::FRAME_PURPOSE_PHASE5_VISION;
		stale.token = token_one;
		stale.age_us = 2ull * kCbFreshnessUs;
		cbCycle("freshness", "stale", 1.20f, 3.f, true, true, 0.25f, stale);
		cbLedgerLine("after_stale");

		CbStatus fresh;
		fresh.present = true;
		fresh.purpose = phase5_rollout_status_s::FRAME_PURPOSE_PHASE5_VISION;
		fresh.token = token_one;
		fresh.age_us = 0;
		cbCycle("freshness", "fresh", 1.30f, 3.f, true, true, 0.25f, fresh);
		cbLedgerLine("after_fresh");
	}

	// ---------------------------------------------------------------------------------------------
	// 3. Cycles with no frame at all: no runway frame and no status, which is the manager stopped or
	//    its publishes dropped. The clock advances 20 ms a cycle, the module's own rate, and every
	//    cycle is printed. The lease deadline recorded on the granted cycle above is the reference:
	//    a cycle is marked `crossing=1` on the first one where `hrt_absolute_time()` has reached it.
	// ---------------------------------------------------------------------------------------------
	{
		const uint64_t deadline = cb_wheel->_phase5_lease_deadline_us;
		std::printf("FRAMELESS_BEGIN deadline_us=%llu now_us=%llu cycles_to_deadline=%llu\n",
			    (unsigned long long)deadline, (unsigned long long)g_now,
			    deadline > g_now ? (unsigned long long)((deadline - g_now) / 20'000ull) : 0ull);

		CbStatus none;
		bool seen_crossing = false;
		uint32_t i = 0;

		for (; i < 60; ++i) {
			const bool was_owned = cb_wheel->_phase5_had_ownership;
			const uint64_t was_deadline = cb_wheel->_phase5_lease_deadline_us;

			cbCycle("frameless", "nolink", 1.40f, 3.f, false, false, NAN, none);

			// The crossing is read off the consumer's own record, not off the clock: the release is
			// the only thing in this loop that clears `_phase5_had_ownership` and the deadline, so a
			// cycle on which both moved is the cycle the boundary fired on.
			const bool fired = was_owned && !cb_wheel->_phase5_had_ownership;

			std::printf("FRAMELESS_LINE cycle=%u now_us=%llu deadline_us=%llu under_deadline_us=%lld "
				    "was_deadline=%llu fired=%d\n",
				    i, (unsigned long long)g_now, (unsigned long long)deadline,
				    (long long)((int64_t)g_now - (int64_t)deadline),
				    (unsigned long long)was_deadline, fired ? 1 : 0);

			if (fired) {
				seen_crossing = true;
				cbLedgerLine("at_crossing");
			}

			if (seen_crossing) {
				// The release's own report, which is what the manager reads. Printed for the cycle
				// that carries it and for the cycles after it, so "reported once" is visible as a
				// change on the wire rather than asserted.
				cbLedgerLine("after_release");
			}
		}

		std::printf("FRAMELESS_END cycles=%u seen_crossing=%d\n", i, seen_crossing ? 1 : 0);
	}

	// ---------------------------------------------------------------------------------------------
	// 4. Closure. The receipt the release built is the manager's to record, and the ledger is the
	//    only place the closure shows. The residue marker is what the rebuild route needs, so it is
	//    printed before and after.
	// ---------------------------------------------------------------------------------------------
	{
		const CleanupReceipt receipt = cbLedger().completeCleanup(token_one,
					      runwaytakeoff::CLEANUP_COMPLETED);
		std::printf("RECEIPT one token=%llu process_id=%llu instance=%u owner=%u result=%u\n",
			    (unsigned long long)receipt.owner_token, (unsigned long long)receipt.process_id,
			    (unsigned)receipt.consumer_instance, (unsigned)receipt.owner,
			    (unsigned)receipt.result);

		uint8_t refusal = runwaytakeoff::REGISTRY_OK;
		const bool closed = cbLedger().recordReceipt(receipt, g_now, refusal);
		std::printf("RECORD one closed=%d refusal=%s\n", closed ? 1 : 0,
			    Phase5WheelConsumerRegistry::refusalToken(refusal));
		cbLedgerLine("after_closure_one");
	}

	// ---------------------------------------------------------------------------------------------
	// 5. A second ownership, for a second session: `reserveVision` allocates because nothing is open.
	//    Then the consumer consumes that token, and consumes it again on the following cycle.
	//
	//    The second frame is the shape of a "retained old target": the same ownership, the same
	//    session, the same token, a fresh publish. The ledger's `allocations` counter is unchanged by
	//    it, and the token is unchanged, so at this boundary the two frames are the same frame. The
	//    manager is the only party that can tell them apart, and it does so with its own
	//    `ownership_allocated` field, which this consumer never sees.
	// ---------------------------------------------------------------------------------------------
	uint64_t token_two = 0;
	{
		OwnershipBinding binding{};
		bool allocated = false;
		const uint8_t result = cbLedger().reserveVision(runwaytakeoff::Phase5Rollout::OWNER_VISION,
				      kCbSessionTwo, g_now, binding, allocated);
		token_two = binding.owner_token;
		std::printf("RESERVE two result=%u allocated=%d token=%llu\n", (unsigned)result,
			    allocated ? 1 : 0, (unsigned long long)binding.owner_token);
		cbLedgerLine("after_reserve_two");

		CbStatus vision;
		vision.present = true;
		vision.purpose = phase5_rollout_status_s::FRAME_PURPOSE_PHASE5_VISION;
		vision.token = token_two;
		cbCycle("closure", "claim_two", 1.50f, 3.f, true, true, 0.30f, vision);
		cbLedgerLine("after_claim_two");

		cbCycle("closure", "repeat_two", 1.60f, 3.f, true, true, 0.30f, vision);
		cbLedgerLine("after_repeat_two");
	}

	// ---------------------------------------------------------------------------------------------
	// 6. The frame-pairing differential. Sections 2 and 3 vary the *age* of a pair whose two stamps
	//    are equal; this one holds the age and every other input constant and varies the *pairing*.
	//
	//    F1's counterexample is a VISION status published against a runway frame it does not name:
	//    `frame_bound` at `:372` is false, the grant at `:378` is skipped, and the frame takes the arm
	//    at `:405-407`. That arm is reached whether the pairing is false or the ledger refused, so a
	//    tape showing the arm on a `bound=0` cycle attributes nothing -- which is why the counterexample
	//    has stayed "reached but not uniquely attributed". The two cycles below separate the causes:
	//    same session, same token, same purpose, same heading, same freshness, and one microsecond on
	//    the status stamp, so `frame_bound` is true on the first cycle and false on the second. The
	//    ledger is asked about that same token between them and its own answer is printed, and the
	//    ledger line after each cycle is printed too, so the reader has the facility's verdict on the
	//    cycle that granted, on the cycle that refused, and on the state in between.
	// ---------------------------------------------------------------------------------------------
	uint64_t token_three = 0;
	{
		// 6.0 Close the second ownership the way the manager closes one -- `completeCleanup` builds the
		//     receipt and the manager records it -- so the next reservation is an allocation rather
		//     than a refusal over an obligation still open. Same route as section 4.
		const CleanupReceipt receipt = cbLedger().completeCleanup(token_two,
					      runwaytakeoff::CLEANUP_COMPLETED);
		uint8_t closure_refusal = runwaytakeoff::REGISTRY_OK;
		const bool closed = cbLedger().recordReceipt(receipt, g_now, closure_refusal);
		std::printf("RECORD two closed=%d refusal=%s\n", closed ? 1 : 0,
			    Phase5WheelConsumerRegistry::refusalToken(closure_refusal));
		cbLedgerLine("after_closure_two");

		// 6.1 The reservation the two cycles below share. One token, one session, one owner: the pair
		//     differs in the pairing and in nothing the ledger can see.
		OwnershipBinding binding{};
		bool allocated = false;
		const uint8_t result = cbLedger().reserveVision(runwaytakeoff::Phase5Rollout::OWNER_VISION,
				      kCbSessionThree, g_now, binding, allocated);
		token_three = binding.owner_token;
		std::printf("RESERVE three result=%u allocated=%d token=%llu process_id=%llu instance=%u "
			    "owner=%u\n",
			    (unsigned)result, allocated ? 1 : 0, (unsigned long long)binding.owner_token,
			    (unsigned long long)binding.process_id, (unsigned)binding.consumer_instance,
			    (unsigned)binding.owner);
		cbLedgerLine("after_reserve_three");

		// 6.2 The bound cycle. Both stamps are `g_now`, so `frame_bound` is true, the purpose is
		//     Phase 5 VISION, and the ledger holds a matching reservation for this instance -- the
		//     shape of the plan's accepted-ownership cycle. Both pairing cycles carry the *same* yaw
		//     and the *same* frame heading, so the steering setpoint each one leaves is directly
		//     comparable: the frame heading on the cycle that was granted, and no heading at all on the
		//     cycle that was not.
		CbStatus paired;
		paired.present = true;
		paired.purpose = phase5_rollout_status_s::FRAME_PURPOSE_PHASE5_VISION;
		paired.token = token_three;
		cbCycle("pairing", "bound", 1.70f, 3.f, true, true, 0.40f, paired);
		cbLedgerLine("after_bound");

		// 6.3 The registry's own verdict, taken by this driver on the very token the unbound cycle is
		//     about to be published under, immediately before it. Printed with the facility's own token
		//     name for the result, so the answer is the ledger's and not this driver's reading of it.
		const uint8_t probe = cbLedger().consumeVision(token_three, g_now);
		std::printf("PAIR_VERDICT before_unbound token=%llu result=%s\n",
			    (unsigned long long)token_three,
			    Phase5WheelConsumerRegistry::refusalToken(probe));
		cbLedgerLine("after_probe");

		// 6.4 The unbound cycle: the same token, the same session, the same freshness, the same
		//     heading, and the status one microsecond older than the runway frame it names. That is
		//     `frame_bound` false with a status present and fresh -- F1's counterexample, on a cycle
		//     the ledger has just accepted the token for.
		CbStatus unbound;
		unbound.present = true;
		unbound.purpose = phase5_rollout_status_s::FRAME_PURPOSE_PHASE5_VISION;
		unbound.token = token_three;
		unbound.status_offset_us = 1;
		cbCycle("pairing", "unbound", 1.70f, 3.f, true, true, 0.40f, unbound);
		cbLedgerLine("after_unbound");
	}

	std::printf("SUMMARY run_entries=%d token_one=%llu token_two=%llu token_three=%llu\n",
		    cb_run_entries, (unsigned long long)token_one, (unsigned long long)token_two,
		    (unsigned long long)token_three);
	// The exit status is the driver's own: it asserts nothing and produces a tape.
	return 0;
}
