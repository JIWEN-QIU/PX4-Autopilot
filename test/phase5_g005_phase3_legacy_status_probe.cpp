/**
 * @file phase5_g005_phase3_legacy_status_probe.cpp
 *
 * Test-only probe for one narrow question: on a cycle whose `phase5_rollout_status` names a Phase 3
 * frame (`frame_purpose == FRAME_PURPOSE_LEGACY`, `ownership_token == 0`), is the first arm of the
 * wheel block's heading chain -- the arm the Phase 5 change added at
 * `FixedwingAttitudeControl.cpp:708` (`if (_phase5_frame_refused)`) -- taken?
 *
 * Why this file exists rather than reusing the production driver
 * -------------------------------------------------------------
 * `phase5_g005_production_driver.cpp` does drive the real wheel block, but its wheel battery never
 * publishes a `phase5_rollout_status` on the cycles it means to be Phase 3 shaped: it *withdraws*
 * the topic, so the consumer returns at the missing-status guard and never reaches the purpose
 * guard at all. The Phase 3 session this probe is about does not look like that. The mode manager
 * publishes the status topic on every auto-position cycle (`FixedWingModeManager.cpp:3666`), and
 * with `P5R_EN` off -- which is the Phase 3 baseline, and the parameter's default -- it publishes
 * `frame_purpose = FRAME_PURPOSE_LEGACY` and `ownership_token = 0` on every one of them, because the
 * purpose and the token are written only inside `if (ledger_attached)`
 * (`FixedWingModeManager.cpp:3647-3662`). So the Phase 3 shape that actually reaches the wheel block
 * is "a fresh LEGACY/token-0 status is present", which is the guard at `:345`, not the guard at
 * `:342`. This probe drives that shape.
 *
 * What it drives, and how the answer is made visible
 * --------------------------------------------------
 * The arm is observable without reading the flag: it is the only route by which the wheel's cached
 * heading becomes the *vehicle's* yaw while a finite `wheel_steering_heading_rad` is being handed
 * over. So every cycle is driven at a vehicle yaw that differs from the frame heading by a
 * different amount, and the probe prints the vehicle yaw, the frame heading and the resulting
 * `_steering_wheel_yaw_setpoint` side by side. On a Phase-3-shaped cycle the setpoint must be the
 * frame heading (or the cached heading on a non-finite frame); if the arm were taken it would be the
 * vehicle yaw, which is printed next to it. The probe does not read `_phase5_frame_refused` itself,
 * because that member does not exist in the pre-change header and this file has to compile against
 * both trees.
 *
 * The three sections, in order, and what each one is for
 * -----------------------------------------------------
 *   `p3`     Phase-3-shaped cycles: LEGACY/token-0 statuses, a VISION-purpose status with a zero
 *            token, a CLEANUP-purpose status with a zero token, and a withdrawn topic. These must
 *            trace byte-identically across the two trees, because the pre-change tree has no arm to
 *            take and the claim is that the current tree's arm is not taken either.
 *   `p5ctl`  Positive controls: the two routes that DO reach the arm (a bound, ledger-refused VISION
 *            frame; an unbound one) plus a stale-status negative control. These must differ between
 *            the trees, which is what makes the equality of `p3` a measurement rather than a
 *            comparison of a no-op build.
 *   `stale`  The cross-cycle staleness probe: an arm-taken cycle immediately followed by a
 *            LEGACY/token-0 cycle, and by a no-status cycle. If the flag were stale rather than
 *            per-cycle, the following cycles would inherit the arm and their setpoints would be the
 *            vehicle yaw instead of the frame heading.
 *
 * The runtime is the navigator-landing-binding harness's own, included with its `main` renamed, for
 * the same reason the production driver does it: a second hand-written scaffold would be a second
 * thing that could differ between the two builds, and the conclusion is a comparison of two builds.
 */

#define main phase5_navigator_landing_binding_harness_main
#include "phase5_navigator_landing_binding_harness.cpp"
#undef main

#define private public
#include "FixedwingAttitudeControl.hpp"
#undef private

// Named by this file rather than inherited from either tree, for the reason the production driver
// gives: the pre-change attitude controller does not include it, and the generated header is the
// working tree's in both builds.
#include <uORB/topics/phase5_rollout_status.h>

#include <cstdint>
#include <cstdio>
#include <cstring>

namespace
{
constexpr unsigned char kProbePoison = 0x3f;

void probePoison(void *const storage, const size_t bytes)
{
	std::memset(storage, kProbePoison, bytes);
}

// Bit patterns, not decimals: the comparison is between two builds and a rendering layer in the
// middle of it would round whatever it did not hide.
void probeEmit(const char *section, const int cycle, const char *name, const float value)
{
	uint32_t bits = 0u;
	std::memcpy(&bits, &value, sizeof(bits));
	std::printf("VALUE %s %d %s %08x\n", section, cycle, name, bits);
}

alignas(FixedwingAttitudeControl) unsigned char probe_storage[sizeof(FixedwingAttitudeControl)];
FixedwingAttitudeControl *probe_wheel = nullptr;

int probe_cycle = 0;
int probe_run_entries = 0;

struct ProbeFrame {
	bool enabled{false};
	bool neutral{false};
	float heading{NAN};
	float nudging{0.f};
};

// The vehicle state the wheel block reads, published on this cycle's clock. Mirrors the production
// driver: `vehicle_attitude` is what makes the `_att_sub` callback fire and what the vehicle yaw is
// taken from, and the ground speed is above the 1 m/s the wheel controller only integrates past, so
// a cycle that clears the integrator is distinguishable from one that never ran.
void probePublishVehicleState(const float yaw_rad, const float vx)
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

// `status` is this cycle's arbitration account, or null for a cycle with nothing on the topic.
// `status_age_us` back-dates the status relative to the runway frame, which is what decides whether
// the consumer's `frame_bound` identity check passes. `pre_run_advance_us` moves the clock between
// the publishes and `Run()`, which is the only way to reach the freshness guard with the frame
// still recent -- both bounds are 1 s and the status is the one back-dated.
void probeCycle(const char *section, const float yaw_rad, const float vx, const ProbeFrame &frame,
		const phase5_rollout_status_s *status = nullptr,
		const uint64_t status_age_us = 0,
		const uint64_t pre_run_advance_us = 0)
{
	const int index = probe_cycle++;

	probePublishVehicleState(yaw_rad, vx);

	fixed_wing_runway_control_s runway{};
	runway.timestamp = g_now;
	runway.wheel_steering_enabled = frame.enabled;
	runway.wheel_steering_neutral = frame.neutral;
	runway.wheel_steering_heading_rad = frame.heading;
	runway.wheel_steering_nudging_rate = frame.nudging;
	sim_publish(ORB_ID(fixed_wing_runway_control), runway);

	bool bound = false;

	if (status != nullptr) {
		phase5_rollout_status_s s = *status;
		s.timestamp = runway.timestamp - status_age_us;
		bound = (s.timestamp == runway.timestamp);
		sim_publish(ORB_ID(phase5_rollout_status), s);

	} else {
		sim_withdraw(ORB_ID(phase5_rollout_status));
	}

	if (pre_run_advance_us != 0) {
		g_now += pre_run_advance_us;
	}

	sim_withdraw(ORB_ID(landing_gear_wheel));

	++probe_run_entries;
	probe_wheel->Run();

	landing_gear_wheel_s wheel{};
	const bool published = sim_read(ORB_ID(landing_gear_wheel), wheel);

	std::printf("CYCLE %s %d yaw=%d enabled=%d neutral=%d status=%d bound=%d published=%d\n",
		    section, index, 1, frame.enabled ? 1 : 0, frame.neutral ? 1 : 0,
		    status != nullptr ? 1 : 0, bound ? 1 : 0, published ? 1 : 0);
	probeEmit(section, index, "yaw_rad", yaw_rad);
	probeEmit(section, index, "frame_heading_rad", frame.heading);
	probeEmit(section, index, "setpoint", probe_wheel->_steering_wheel_yaw_setpoint);
	probeEmit(section, index, "last_output", probe_wheel->_wheel_ctrl._last_output);
	probeEmit(section, index, "integrator", probe_wheel->_wheel_ctrl._integrator);
	probeEmit(section, index, "body_rate_setpoint", probe_wheel->_wheel_ctrl._body_rate_setpoint);
	probeEmit(section, index, "normalized_wheel_setpoint", wheel.normalized_wheel_setpoint);
}

// A status naming a Phase 3 frame: the shape the mode manager publishes on every cycle while
// `P5R_EN` is clear. `enabled` is false and every Phase 5 field is neutral, which is what
// `phase5_rollout_status.msg` says a flight that never attaches a facility produces.
phase5_rollout_status_s probeLegacyStatus()
{
	phase5_rollout_status_s status{};
	status.frame_purpose = phase5_rollout_status_s::FRAME_PURPOSE_LEGACY;
	status.ownership_token = 0;
	return status;
}

phase5_rollout_status_s probeVisionStatus()
{
	phase5_rollout_status_s status{};
	status.frame_purpose = phase5_rollout_status_s::FRAME_PURPOSE_PHASE5_VISION;
	status.ownership_token = 0x0000'0000'0000'ABCDull;
	return status;
}

void probeSectionP3()
{
	const char *const kSection = "p3";
	const float vx = 3.f;

	// Neutral first: `_wheel_ctrl.reset_integrator()` and the cached heading dropped, so every claim
	// below starts from a defined cached heading rather than from the poison.
	ProbeFrame neutral;
	neutral.enabled = true;
	neutral.neutral = true;
	probeCycle(kSection, 0.10f, vx, neutral);

	const phase5_rollout_status_s legacy = probeLegacyStatus();

	// A LEGACY/token-0 status with a finite heading, twice at two different vehicle yaws: the arm is
	// taken if and only if the setpoint column reads the yaw column.
	ProbeFrame finite;
	finite.enabled = true;
	finite.heading = 0.25f;
	finite.nudging = 0.1f;
	probeCycle(kSection, 0.20f, vx, finite, &legacy);
	probeCycle(kSection, 0.30f, vx, finite, &legacy);

	// A LEGACY/token-0 status with no heading at all: the chain's third arm captures the cached
	// heading, which is 0.25 from the two cycles above, and not the vehicle yaw.
	ProbeFrame no_heading;
	no_heading.enabled = true;
	no_heading.heading = NAN;
	probeCycle(kSection, 0.40f, vx, no_heading, &legacy);

	// The purpose is Phase 5's but the token is zero. `:345` refuses on the token alone, so this is
	// also a Phase-3-shaped cycle and the frame heading must survive.
	phase5_rollout_status_s zero_token_vision = probeVisionStatus();
	zero_token_vision.ownership_token = 0;
	probeCycle(kSection, 0.50f, vx, finite, &zero_token_vision);

	phase5_rollout_status_s zero_token_cleanup{};
	zero_token_cleanup.frame_purpose = phase5_rollout_status_s::FRAME_PURPOSE_PHASE5_CLEANUP;
	zero_token_cleanup.ownership_token = 0;
	probeCycle(kSection, 0.60f, vx, finite, &zero_token_cleanup);

	// No status on the topic at all: the other Phase 3 shape (a manager that has not published yet,
	// or a consumer whose copy failed).
	probeCycle(kSection, 0.70f, vx, finite, nullptr);

	// And a last LEGACY/token-0 cycle to close the section.
	probeCycle(kSection, 0.80f, vx, finite, &legacy);
}

void probeSectionControls()
{
	const char *const kSection = "p5ctl";
	const float vx = 3.f;

	ProbeFrame finite;
	finite.enabled = true;
	finite.heading = 0.25f;

	const phase5_rollout_status_s vision = probeVisionStatus();

	// Bound: the status names this cycle's frame and the ledger has no obligation under that token,
	// so `consumeVision` refuses and the arm is taken.
	probeCycle(kSection, 0.90f, vx, finite, &vision);

	// Unbound: the status is a millisecond older than the frame, so the identity pairing fails and
	// the arm is taken by the other route.
	probeCycle(kSection, 1.00f, vx, finite, &vision, 1'000ull);

	// Stale: back-dated past the consumer's own freshness bound. The guard at `:357` returns before
	// the purpose is looked at, so the arm is NOT taken, and the frame heading survives.
	probeCycle(kSection, 1.10f, vx, finite, &vision, 1'500'000ull);
}

void probeSectionStaleness()
{
	const char *const kSection = "stale";
	const float vx = 3.f;

	ProbeFrame finite;
	finite.enabled = true;
	finite.heading = 0.25f;

	const phase5_rollout_status_s legacy = probeLegacyStatus();
	const phase5_rollout_status_s vision = probeVisionStatus();

	// Arm taken, then immediately a LEGACY/token-0 cycle and a no-status cycle. If the flag were
	// stale rather than per-cycle, both followers would read the vehicle yaw instead of 0.25.
	probeCycle(kSection, 1.20f, vx, finite, &vision);
	probeCycle(kSection, 1.30f, vx, finite, &legacy);
	probeCycle(kSection, 1.40f, vx, finite, nullptr);

	// Repeated, with the interleaving reversed, so the order of the followers is not what carried it.
	probeCycle(kSection, 1.50f, vx, finite, &vision);
	probeCycle(kSection, 1.60f, vx, finite, nullptr);
	probeCycle(kSection, 1.70f, vx, finite, &legacy);

	// And a neutral cycle straight after an arm-taken one: the reset branch is upstream of the whole
	// chain, so this checks nothing is left standing across it either.
	probeCycle(kSection, 1.80f, vx, finite, &vision);

	ProbeFrame neutral;
	neutral.enabled = true;
	neutral.neutral = true;
	probeCycle(kSection, 1.90f, vx, neutral, nullptr);
}
} // namespace

int main()
{
	std::setvbuf(stdout, nullptr, _IONBF, 0);

	std::printf("PROBE phase5_g005_phase3_legacy_status_probe storage_poison=%02x\n",
		    static_cast<unsigned>(kProbePoison));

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

	probePoison(probe_storage, sizeof(probe_storage));
	probe_wheel = new (probe_storage) FixedwingAttitudeControl();

	probeSectionP3();
	probeSectionControls();
	probeSectionStaleness();

	std::printf("ENTRY FixedwingAttitudeControl::Run calls=%d\n", probe_run_entries);
	// No assertions: what this produces is a tape for a comparison, and the comparison is what
	// decides. A run that reached this line ran.
	return 0;
}
