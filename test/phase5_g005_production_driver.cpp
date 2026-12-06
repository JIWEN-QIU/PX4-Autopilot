/**
 * @file phase5_g005_production_driver.cpp
 *
 * The Phase 5 production differential driver: one source, compiled twice -- once against the tree
 * under test and once against the pre-change copy preserved at
 * `outputs/phase5_g005_implementation/baseline/PX4-Autopilot` -- and the two runs compared.
 *
 * Why this file exists
 * --------------------
 * `phase5_phase3_differential_test.py` already runs the whole host-buildable production tree through
 * `phase5_navigator_landing_binding_harness.cpp`, but its subject is the navigator's landing
 * geometry, and the three translation units this change actually rewrites on a *flight* path --
 * `FixedWingModeManager.cpp`, `FixedwingAttitudeControl.cpp` and the `WheelController` underneath
 * it -- are driven there only as an instrument for the geometry. A differential that never enters
 * them is a differential over source that is not the change.
 *
 * This driver is the missing half. It enters each of the three, counts the entries, and prints the
 * raw per-cycle output of each, so the comparison is between what the production code *did* and not
 * between what it says:
 *
 *   FixedWingModeManager::Run()   driven through AUTO_TAKEOFF with the takeoff setpoint current,
 *                                 with and without a verdict, through the release, the stale
 *                                 verdict, the refusal and the identity bindings -- twice, once
 *                                 with the ownership ledger detached (`P5R_EN=0`, the Phase 3
 *                                 baseline path the change must not move) and once with it
 *                                 attached (`P5R_EN=1`, where the new settlement runs every cycle).
 *   FixedwingAttitudeControl::Run()
 *                                 driven through the three branches of the wheel block with real
 *                                 `fixed_wing_runway_control` frames -- neutral, enabled with a
 *                                 finite heading, enabled with a non-finite one, and disabled --
 *                                 followed by cycles where an arbitration names the frame in hand
 *                                 under a reservation the object does not hold, which is the arm
 *                                 this change adds to the consumer.
 *   WheelController::control_attitude() / control_bodyrate()
 *                                 driven directly over a fixed battery, printing the two returns and
 *                                 the controller state they leave behind.
 *
 * What is counted, and what is not
 * --------------------------------
 * Nothing in the production tree is instrumented, and nothing could be: the same source has to
 * compile against both trees. An "entry count" here is therefore the number of times *this driver*
 * entered the production entry point, printed next to the values that entry point produced. A count
 * with no output behind it would be a claim about a call, not evidence of a run, which is why every
 * entry is printed with the cycle it produced.
 *
 * The runtime, reused rather than rebuilt
 * ---------------------------------------
 * The parameter store, the uORB registry, the in-memory dataman device, the work-queue and event
 * stubs the two modules need to link are all the binding harness's, re-used verbatim by including
 * its translation unit with its `main` renamed for the duration of the include. That is deliberate:
 * a second, hand-written scaffold would be a second thing that could differ between the two builds,
 * and every difference it introduced would be indistinguishable from a difference in the production
 * sources. The harness's own scenario functions come along and are never called; only its transport
 * is used.
 *
 * The one access this file takes that the harness does not
 * --------------------------------------------------------
 * `FixedwingAttitudeControl::Run()` is private and overrides a protected virtual, and the wheel
 * controller's state has no getter, so the header is included once with `private` redefined, exactly
 * as the harness does for the same two reasons. The redefinition is scoped to that one include and
 * dropped immediately; it has no effect on layout or linkage, which is why the separately-compiled
 * `FixedwingAttitudeControl.cpp` still defines the same class.
 */

// `main` is renamed for exactly as long as this include lasts. The harness's entry point is compiled
// with it -- unused, because this driver's own `main` below is the one that runs -- and no symbol in
// either build collides. The token is not used as an identifier anywhere in the PX4 or C++ headers
// the harness includes; `-Werror` is off for this build, but the rename is checked by the build
// succeeding at all rather than assumed.
#define main phase5_navigator_landing_binding_harness_main
#include "phase5_navigator_landing_binding_harness.cpp"
#undef main

#define private public
#include "FixedwingAttitudeControl.hpp"
#undef private

// The arbitration's own status topic. The pre-change tree's attitude controller does not include it
// -- it is the change that taught the wheel about the arbitration -- and a driver compiled against
// both trees cannot inherit an include from either, so it names it itself. The generated header is
// the working tree's in both builds, which is the same rule the existing differential builds under.
#include <uORB/topics/phase5_rollout_status.h>

// =============================================================================================
// Shared printing
// =============================================================================================
//
// Every floating value is emitted as its bit pattern rather than as a decimal rendering: `-0.0f` and
// `0.0f` compare equal as floats, two NaNs with different payloads do not, and a formatting layer
// would round whatever it did not hide. A differential that compares rendered decimals is comparing
// the renderer.

namespace
{
void g005Emit(const char *sequence, const int cycle, const char *name, const float value)
{
	uint32_t bits = 0u;
	std::memcpy(&bits, &value, sizeof(bits));
	std::printf("VALUE %s %d %s %08x\n", sequence, cycle, name, bits);
}

// The events raised on this cycle, in the order they were raised. The recorder the harness installs
// is cleared at the top of every cycle, so this is this cycle's tape and not a whole-run one. It is
// printed rather than counted because an alarm is the one thing the mode manager's change can add
// that no value on a topic would show.
void g005EmitEvents(const char *sequence, const int cycle)
{
	std::printf("EVENTS %s %d", sequence, cycle);

	for (const uint32_t id : sent_event_ids()) {
		std::printf(" %08x", id);
	}

	std::printf("\n");
}

// The bytes every one of the three objects below is placed over.
//
// This is the difference between a differential and a comparison of two zero-initialised objects.
// The wheel controller's three carried fields (`_last_output`, `_integrator`, `_body_rate_setpoint`)
// declare no starting value in *either* tree, and neither does anything the two trees disagree about
// at declaration level get a starting value in one and not the other -- but that is a claim about
// the sources, and a driver that had only zeroed storage could not tell the difference between it
// being true and it being hidden. So the storage is poisoned with a known byte instead: a field the
// live tree leaves uninitialised reads the poison in *both* trees and the two traces still have to
// agree on it, and a field one tree initialises and the other does not would read the poison on one
// side and the initialiser on the other, which is exactly the difference the differential is for.
//
// 0x3f and not 0xff: a poisoned read is meant to stay arithmetic. 0x3f3f3f3f is a finite, non-zero
// float (~0.747), where 0xffffffff is a NaN whose propagation can erase the distinction between a
// value that came from uninitialised storage and a value that came from an initialiser of 0.f.
constexpr unsigned char kStoragePoison = 0x3f;

void g005Poison(void *const storage, const size_t bytes)
{
	std::memset(storage, kStoragePoison, bytes);
}
} // namespace

// =============================================================================================
// 1. FixedWingModeManager::Run()
// =============================================================================================

namespace
{
int g005_manager_run_entries = 0;
int g005_manager_cycle = 0;

void g005ManagerStep(const char *sequence, const int setpoint_type, const bool armed,
		     const phase5_landing_target_s *verdict)
{
	// The entry, counted and printed before the call and the output after it, so a cycle that
	// aborts inside the production code still leaves the entry it made on the tape.
	const int index = g005_manager_cycle++;
	++g005_manager_run_entries;

	std::printf("CYCLE %s %d setpoint_type=%d armed=%d\n", sequence, index, setpoint_type,
		    armed ? 1 : 0);

	const ManagerObs obs = managerCycle(setpoint_type, armed, verdict);

	std::printf("OBS %s %d long_pub=%d rwy_pub=%d takeoff_event=%d takeoff_initialized=%d "
		    "pending_alarm=%d refused_alarm=%d\n", sequence, index,
		    obs.longitudinal_published ? 1 : 0, obs.runway_published ? 1 : 0,
		    obs.takeoff_event ? 1 : 0, obs.takeoff_initialized ? 1 : 0,
		    obs.pending_alarm ? 1 : 0, obs.refused_alarm ? 1 : 0);
	g005Emit(sequence, index, "longitudinal_throttle_direct", obs.longitudinal.throttle_direct);
	g005Emit(sequence, index, "longitudinal_pitch_direct", obs.longitudinal.pitch_direct);
	g005Emit(sequence, index, "longitudinal_height_rate", obs.longitudinal.height_rate);
	std::printf("RWY %s %d steering_enabled=%d steering_neutral=%d\n", sequence, index,
		    obs.runway.wheel_steering_enabled ? 1 : 0,
		    obs.runway.wheel_steering_neutral ? 1 : 0);
	g005Emit(sequence, index, "runway_wheel_heading_rad", obs.runway.wheel_steering_heading_rad);
	g005Emit(sequence, index, "runway_wheel_nudging_rate", obs.runway.wheel_steering_nudging_rate);
	g005EmitEvents(sequence, index);
}

// The three cycles the harness's `managerStartHoldingCase` runs, spelled out here so that every
// entry into the production `Run()` passes through this driver's own counter rather than through a
// helper that would add three entries the counter never saw.
void g005ManagerResetHoldingCase(const char *sequence, const phase5_landing_target_s &matching)
{
	g005ManagerStep(sequence, position_setpoint_s::SETPOINT_TYPE_POSITION, true, nullptr);
	g005ManagerStep(sequence, position_setpoint_s::SETPOINT_TYPE_TAKEOFF, true, &matching);
	g005ManagerStep(sequence, position_setpoint_s::SETPOINT_TYPE_POSITION, true, nullptr);
}

void g005ManagerBattery(const char *sequence, const uint64_t base_us, const int32_t p5r_en)
{
	std::printf("SECTION manager %s p5r_en=%d\n", sequence, p5r_en);

	// A transport of its own, so what a previous battery left in the registry cannot be read as this
	// battery's vehicle.
	topics().clear();
	dataman_store().clear();
	param_overrides().clear();
	g_now = base_us;

	// The feature set the release gate is defined over, set before the object exists because
	// `ModuleParams` reads the store once, in the constructor, and only again on a `parameter_update`
	// -- which this driver never publishes.
	sim_set_int("RWTO_TKOFF", 1);
	sim_set_int("P5G_EN", 1);
	// The ownership ledger is attached only while `P5R_EN` is set. Off is the Phase 3 baseline path
	// this change must not move. On is the path it adds: the registry is attached, and
	// `settle_phase5_wheel_ledger` runs on every cycle. Both are driven, because a differential over
	// only the second could not say anything about the first.
	sim_set_int("P5R_EN", p5r_en);
	// Phase 3 alignment stays disabled, which is what keeps `_phase3_ground_alignment_configured`
	// false and the takeoff controller running as far as the Phase 5 gate.
	sim_set_int("G3_ALIGN_EN", 0);

	// Poisoned, not zeroed: see `kStoragePoison`. Every member this object's constructor leaves
	// uninitialised has to read the same poison in both trees for the battery to be a comparison.
	g005Poison(g_manager_storage, sizeof(g_manager_storage));
	g_manager = new (g_manager_storage) FixedWingModeManager();

	// Cycled per battery so each battery's tape reads on its own.
	const int entries_before = g005_manager_run_entries;
	g005_manager_cycle = 0;
	const char *const kManager = sequence;

	// A disarmed cycle first: the arm edge is what opens the armed session, and its identity is what
	// every verdict below has to name. The setpoint is a plain position one rather than the takeoff
	// one, because a *disarmed* cycle that is also in the takeoff mode reaches the gate and raises
	// the pending alarm.
	g005ManagerStep(kManager, position_setpoint_s::SETPOINT_TYPE_POSITION, false, nullptr);

	// Armed, in AUTO_TAKEOFF, takeoff setpoint current, nothing published for this flight: the
	// release is withheld and the operator is told the geometry is not established.
	g005ManagerStep(kManager, position_setpoint_s::SETPOINT_TYPE_TAKEOFF, true, nullptr);

	// The identity the manager published for this flight, read back off the topic it publishes it
	// on, so every verdict below is built from the manager's own session rather than from a value
	// this driver chose.
	phase5_session_record_s record{};
	const bool record_read = sim_read(ORB_ID(phase5_session_record), record);
	std::printf("SESSION read=%d armed_session_id=%llu boot_nonce=%08llx\n", record_read ? 1 : 0,
		    (unsigned long long)record.armed_session_id, (unsigned long long)record.px4_boot_nonce);

	const phase5_landing_target_s matching = managerVerdict(record);

	// A verdict about this flight: the takeoff is released.
	g005ManagerStep(kManager, position_setpoint_s::SETPOINT_TYPE_TAKEOFF, true, &matching);

	// The verdict stops being published and the clock passes the bound: the hold comes back.
	g005ManagerStep(kManager, position_setpoint_s::SETPOINT_TYPE_POSITION, true, nullptr);
	g_now += 2'000'000;
	g005ManagerStep(kManager, position_setpoint_s::SETPOINT_TYPE_TAKEOFF, true, nullptr);

	// A verdict for this flight that says no.
	g005ManagerResetHoldingCase(kManager, matching);
	phase5_landing_target_s refused = managerVerdict(record);
	refused.valid = false;
	refused.reason = runwaytakeoff::LandingGeometry::REASON_CLEARANCE_ABSENT;
	std::snprintf(refused.reason_token, sizeof(refused.reason_token), "%s",
		      runwaytakeoff::Phase5LandingPlan::reasonToken(refused.reason));
	g005ManagerStep(kManager, position_setpoint_s::SETPOINT_TYPE_TAKEOFF, true, &refused);

	// And a verdict that belongs to another flight: the previous armed session, another power-on,
	// another upload. Each is the matching verdict with exactly one field replaced.
	for (int which = 0; which < 3; ++which) {
		phase5_landing_target_s foreign = managerVerdict(record);

		if (which == 0) {
			foreign.armed_session_id = record.armed_session_id + 1;

		} else if (which == 1) {
			foreign.px4_boot_nonce = record.px4_boot_nonce ^ 0xdeadull;

		} else {
			// The upload this verdict names is not the one the manager was given. The record
			// carries no mission id -- it is the manager's own -- so the value replaced is the
			// one `managerVerdict` put there.
			foreign.mission_id = kManagerMissionId + 1u;
		}

		g005ManagerResetHoldingCase(kManager, matching);
		g005ManagerStep(kManager, position_setpoint_s::SETPOINT_TYPE_TAKEOFF, true, &foreign);
	}

	// With a matching verdict restored the vehicle is still releasable, so the holds above are the
	// identity checks and not a run that has simply stopped releasing.
	g005ManagerResetHoldingCase(kManager, matching);
	g005ManagerStep(kManager, position_setpoint_s::SETPOINT_TYPE_TAKEOFF, true, &matching);

	std::printf("ENTRY FixedWingModeManager::Run battery=%s calls=%d\n", sequence,
		    g005_manager_run_entries - entries_before);
}
} // namespace

// =============================================================================================
// 2. FixedwingAttitudeControl::Run()
// =============================================================================================

namespace
{
alignas(FixedwingAttitudeControl) unsigned char g005_wheel_storage[sizeof(FixedwingAttitudeControl)];
FixedwingAttitudeControl *g005_wheel = nullptr;

int g005_wheel_run_entries = 0;
int g005_wheel_enabled_frames = 0;
int g005_wheel_cycle = 0;

// One `fixed_wing_runway_control` frame, which is the whole input to the wheel block.
struct g005Frame {
	bool enabled{false};
	bool neutral{false};
	float heading{NAN};
	float nudging{0.f};
};

// The vehicle state the wheel block reads. Published every cycle because the two facts whose
// *staleness* is a rule -- the runway frame and the local position -- would otherwise be frozen at
// whatever the previous cycle left them at, which is a harness artifact and not a vehicle.
void g005PublishWheelState(const float yaw_rad, const float vx)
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

	// Above the 1 m/s the wheel controller only integrates over, so a cycle that clears the
	// integrator is observable: on a stationary vehicle there would be nothing to clear and the
	// branch would be indistinguishable from one that never ran.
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

// `rollout` is the arbitration's status for this cycle, when the battery is driving the Phase 5
// consumer path. It is published bound to the runway frame -- the stamp is the identity the consumer
// matches on -- so a battery with it set is a battery where the arbitration claims the frame in hand.
void g005WheelCycle(const char *sequence, const float yaw_rad, const float vx, const g005Frame &frame,
		    const phase5_rollout_status_s *rollout = nullptr)
{
	const int index = g005_wheel_cycle++;

	g005PublishWheelState(yaw_rad, vx);

	fixed_wing_runway_control_s runway{};
	runway.timestamp = g_now;
	runway.wheel_steering_enabled = frame.enabled;
	runway.wheel_steering_neutral = frame.neutral;
	runway.wheel_steering_heading_rad = frame.heading;
	runway.wheel_steering_nudging_rate = frame.nudging;
	sim_publish(ORB_ID(fixed_wing_runway_control), runway);

	if (rollout != nullptr) {
		phase5_rollout_status_s status = *rollout;
		status.timestamp = runway.timestamp;
		sim_publish(ORB_ID(phase5_rollout_status), status);

	} else {
		// Withdrawn, so that a cycle with no arbitration cannot read the previous cycle's and a
		// battery that means "no status" says so on the topic rather than in a comment.
		sim_withdraw(ORB_ID(phase5_rollout_status));
	}

	// Withdrawn before the run so that a cycle which publishes no wheel cannot be read as one that
	// published the previous cycle's.
	sim_withdraw(ORB_ID(landing_gear_wheel));
	clear_sent_events();

	// This is the fact the driver can state about the *input*: the frame hands the wheel over and
	// does not ask for neutral. Inside `Run()` that is the frame-side half of the condition under
	// which the controller's two entry points are reached -- the vehicle-side half (the feature
	// parameter, the auto flag, freshness) is fixed by this section's setup -- and the values
	// printed below are what they answered. A frame that reached neither leaves the controller's
	// state exactly as the previous cycle left it.
	const bool enabled_frame = frame.enabled && !frame.neutral;

	if (enabled_frame) { ++g005_wheel_enabled_frames; }

	++g005_wheel_run_entries;
	g005_wheel->Run();

	landing_gear_wheel_s wheel{};
	const bool published = sim_read(ORB_ID(landing_gear_wheel), wheel);

	std::printf("WCYCLE %s %d enabled=%d neutral=%d wheel_published=%d\n",
		    sequence, index, frame.enabled ? 1 : 0, frame.neutral ? 1 : 0, published ? 1 : 0);
	g005Emit(sequence, index, "vehicle_yaw_rad", yaw_rad);
	g005Emit(sequence, index, "groundspeed", vx);
	g005Emit(sequence, index, "frame_heading_rad", frame.heading);
	g005Emit(sequence, index, "frame_nudging_rate", frame.nudging);
	g005Emit(sequence, index, "steering_wheel_yaw_setpoint", g005_wheel->_steering_wheel_yaw_setpoint);
	g005Emit(sequence, index, "wheel_ctrl_last_output", g005_wheel->_wheel_ctrl._last_output);
	g005Emit(sequence, index, "wheel_ctrl_integrator", g005_wheel->_wheel_ctrl._integrator);
	g005Emit(sequence, index, "wheel_ctrl_body_rate_setpoint", g005_wheel->_wheel_ctrl._body_rate_setpoint);
	g005Emit(sequence, index, "normalized_wheel_setpoint", wheel.normalized_wheel_setpoint);
	// The report the frame carries back to whoever reserved the wheel. Written on every frame by the
	// tree under test and on none by the pre-change tree, so it is printed rather than counted: it is
	// the frame's own statement about which object produced it, and a value here is evidence the
	// consumer's registration ran.
	std::printf("REPORT %s %d published=%d purpose=%u result=%u instance=%u owner=%u\n",
		    sequence, index, published ? 1 : 0, (unsigned)wheel.wheel_consumer_purpose,
		    (unsigned)wheel.wheel_consumer_result, (unsigned)wheel.wheel_consumer_instance,
		    (unsigned)wheel.wheel_consumer_owner);
	g005EmitEvents(sequence, index);
}

void g005SectionWheelModule()
{
	std::printf("SECTION wheel_module\n");

	topics().clear();
	dataman_store().clear();
	param_overrides().clear();
	g_now = 60'000'000ull;

	// Set before the object exists: the controller reads its gains once, in the constructor.
	sim_set_int("FW_W_EN", 1);
	sim_set_float("FW_WR_P", 0.5f);
	sim_set_float("FW_WR_I", 0.1f);
	sim_set_float("FW_WR_TC", 0.5f);
	sim_set_float("FW_W_RMAX", 30.f);
	sim_set_float("FW_AIRSPD_STALL", 8.f);

	// Poisoned, not zeroed. The wheel controller the attitude controller holds carries three state
	// fields with no declared starting value, and this object is placed over bytes the driver chose;
	// `kStoragePoison` names those bytes and says why they are not zero.
	g005Poison(g005_wheel_storage, sizeof(g005_wheel_storage));
	g005_wheel = new (g005_wheel_storage) FixedwingAttitudeControl();

	const char *const kModule = "wheel";
	const float yaw = 0.5f;
	const float vx = 3.f;

	// Neutral: the reset branch, which is the one that has to leave no residue behind.
	g005Frame neutral;
	neutral.enabled = true;
	neutral.neutral = true;
	neutral.heading = NAN;
	g005WheelCycle(kModule, yaw, vx, neutral);

	// Enabled with a finite reserved heading, repeated so the integrator accumulates.
	for (int i = 0; i < 4; ++i) {
		g005Frame enabled;
		enabled.enabled = true;
		enabled.heading = 0.25f;
		enabled.nudging = 0.1f;
		g005WheelCycle(kModule, yaw + 0.02f * static_cast<float>(i), vx, enabled);
	}

	// Enabled with no heading at all: the capture-the-current-yaw arm.
	g005Frame no_heading;
	no_heading.enabled = true;
	no_heading.heading = NAN;
	g005WheelCycle(kModule, yaw + 0.1f, vx, no_heading);

	// Neutral again: the reset has to take the integrator and the cached heading back out.
	g005WheelCycle(kModule, yaw + 0.1f, vx, neutral);

	// Disabled: the manual-yaw fallback, which is the Phase 3 path this change must not move.
	g005Frame disabled;
	g005WheelCycle(kModule, yaw + 0.1f, vx, disabled);

	// The changed path: an arbitration that names this cycle's frame under a reservation this object
	// does not hold. The frame is bound to the status by its stamp, so the heading on the frame in
	// hand is one the ledger will not attribute to this object -- which is the arm the change adds,
	// and the one a wheel that keeps steering on the heading it was handed is wrong about. Two cycles
	// at two different vehicle headings, so "released to the current heading" and "still steering on
	// the frame's" cannot both be printed.
	phase5_rollout_status_s vision{};
	vision.frame_purpose = phase5_rollout_status_s::FRAME_PURPOSE_PHASE5_VISION;
	vision.ownership_token = 0x0000'0000'0000'ABCDull;

	g005Frame bound;
	bound.enabled = true;
	bound.heading = 0.25f;
	g005WheelCycle(kModule, yaw + 0.2f, vx, bound, &vision);
	g005WheelCycle(kModule, yaw + 0.3f, vx, bound, &vision);

	std::printf("ENTRY FixedwingAttitudeControl::Run calls=%d wheel_branch_frames=%d\n",
		    g005_wheel_run_entries, g005_wheel_enabled_frames);
}
} // namespace

// =============================================================================================
// 3. WheelController::control_attitude() / control_bodyrate()
// =============================================================================================
//
// The two entry points the wheel block reaches through the attitude controller, driven here
// directly and over a fixed battery. The attitude controller's own cycles above say what the wheel
// was handed; this says what the controller does with a heading once it has one, at entry points
// that are reachable from a host build without the module around them -- which is what makes the
// count exact rather than inferred.

namespace
{
alignas(WheelController) unsigned char g005_ctrl_storage[sizeof(WheelController)];

int g005_control_attitude_entries = 0;
int g005_control_bodyrate_entries = 0;

void g005SectionWheelController()
{
	std::printf("SECTION wheel_controller\n");

	// The same poisoned placement as above, and for the same reason: all three of the fields the
	// controller carries across a cycle have no declared starting value in either tree, so a battery
	// that began from zeroed bytes would be measuring the memset and not the declaration.
	g005Poison(g005_ctrl_storage, sizeof(g005_ctrl_storage));
	WheelController *const ctrl = new (g005_ctrl_storage) WheelController();

	// The gains are the fixed battery's, not tuned here: the differential compares two trees, so
	// any settings would do as long as both get the same ones.
	ctrl->set_time_constant(0.1f);
	ctrl->set_k_p(0.2f);
	ctrl->set_k_i(0.1f);
	ctrl->set_k_ff(0.4f);
	ctrl->set_integrator_max(0.4f);
	ctrl->set_max_rate(1.0471976f);

	const char *const kController = "ctrl";

	// The battery: a finite hold, a heading that moves, a non-finite heading (the arm that returns
	// the last output rather than zero), and a rate input that is not finite.
	static const float kYawSetpoints[] = {0.25f, 0.25f, 0.30f, 0.10f, NAN, -0.40f, 0.60f};
	static const float kYaws[] = {0.50f, 0.52f, 0.28f, 0.12f, 0.05f, -0.35f, 0.66f};
	static const float kRates[] = {0.f, 0.1f, -0.2f, 0.3f, 0.05f, NAN, -0.15f};
	static const float kGroundspeeds[] = {3.f, 3.f, 4.f, 2.f, 1.f, 3.f, 0.5f};

	for (int i = 0; i < 7; ++i) {
		const float attitude_return = ctrl->control_attitude(kYawSetpoints[i], kYaws[i]);
		++g005_control_attitude_entries;

		const float bodyrate_return = ctrl->control_bodyrate(0.02f, kRates[i], kGroundspeeds[i],
					       kGroundspeeds[i] > 8.f ? 8.f / kGroundspeeds[i] : 1.f);
		++g005_control_bodyrate_entries;

		std::printf("KYCLE %s %d\n", kController, i);
		g005Emit(kController, i, "attitude_return", attitude_return);
		g005Emit(kController, i, "bodyrate_return", bodyrate_return);
		g005Emit(kController, i, "integrator", ctrl->_integrator);
		g005Emit(kController, i, "last_output", ctrl->_last_output);
		g005Emit(kController, i, "body_rate_setpoint", ctrl->_body_rate_setpoint);
	}

	std::printf("ENTRY WheelController::control_attitude calls=%d\n", g005_control_attitude_entries);
	std::printf("ENTRY WheelController::control_bodyrate calls=%d\n", g005_control_bodyrate_entries);
}
} // namespace

// =============================================================================================

int main()
{
	// Unbuffered, so the cycles a crash interrupts are still on stdout.
	std::setvbuf(stdout, nullptr, _IONBF, 0);

	// The poison byte is on the tape, not just in the source: a reader of the two logs can see what
	// the three objects were placed over without opening this file.
	std::printf("DRIVER phase5_g005_production_driver storage_poison=%02x\n",
		    static_cast<unsigned>(kStoragePoison));

	// The two manager batteries first, so the wheel batteries run with the ledger in the state the
	// manager left it in -- the same order in both builds, which is what makes the comparison one.
	g005ManagerBattery("mgr_p5r_off", 50'000'000ull, 0);
	g005ManagerBattery("mgr_p5r_on", 50'000'000ull, 1);
	g005SectionWheelModule();
	g005SectionWheelController();

	std::printf("SUMMARY manager_run_calls=%d attitude_run_calls=%d attitude_wheel_frames=%d "
		    "control_attitude_calls=%d control_bodyrate_calls=%d\n",
		    g005_manager_run_entries, g005_wheel_run_entries, g005_wheel_enabled_frames,
		    g005_control_attitude_entries, g005_control_bodyrate_entries);
	// The exit status is the driver's own: nothing here asserts, because what it produces is a tape
	// for a comparison and not a verdict. A run that reached these lines ran.
	return 0;
}
