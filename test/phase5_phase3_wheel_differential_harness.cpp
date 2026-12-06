/**
 * @file phase5_phase3_wheel_differential_harness.cpp
 *
 * The Phase 3 wheel-path differential. One source, compiled twice: once against the pre-change
 * (`outputs/phase5_g005_implementation/baseline`) copy of the wheel controller and once against the
 * working tree's, and the two traces have to be byte-identical.
 *
 * Why this file exists at all
 * ---------------------------
 * `WheelController` is the only Phase 5-changed translation unit that is also a Phase 3 execution
 * path, and it is the only one of the three that is host-linkable: `FixedWingModeManager.cpp` and
 * `FixedwingAttitudeControl.cpp` both need uORB, `ModuleParams` and the generated parameter headers
 * to link, so no host binary can execute them. For those two the differential is region-scoped and
 * source-level (see `phase5_phase3_differential_test.py`); for this one it can be a real execution
 * differential, and this is it.
 *
 * What it drives
 * --------------
 * The three branches of the wheel block in `FixedwingAttitudeControl::Run()`, in the order and with
 * the sequencing the module actually uses, as a fixed battery of cycles:
 *
 *   SHAPE_NEUTRAL   `runway_control.wheel_steering_neutral`: `reset_integrator()` and the cached
 *                   heading dropped; the published wheel setpoint is the branch's own initialiser.
 *   SHAPE_ENABLED   the heading-selection chain (finite heading / non-finite heading with a cached
 *                   heading / non-finite heading with no cached heading), then `control_attitude()`
 *                   and `control_bodyrate()`, then `wheel_u = output + nudging_rate`.
 *   SHAPE_DISABLED  the manual-yaw fallback: `reset_integrator()`, cached heading dropped,
 *                   `wheel_u = manual yaw`.
 *
 * and it prints, per cycle, the exact bit pattern of every value the module then publishes, plus the
 * two controller returns that carry the controller's internal state out where a trace can see it.
 *
 * The three claims, stated separately because they are not the same claim
 * --------------------------------------------------------------------
 * 1. EQUALITY FROM A DEFINED STATE, which is the differential proper. Given the same *defined*
 *    controller state, every Phase 3 cycle publishes bit-identical values in both trees. The battery
 *    below runs every sequence from all-zero storage, which is the one starting state both trees can
 *    be put in on purpose; `run_prepared()` reaches the same claim a second way, by putting the
 *    controller into a defined state with the production methods themselves rather than with its
 *    storage, so that the equality does not rest on the storage duration of the object.
 *
 * 2. THE STATE THE DIFFERENTIAL STARTS FROM IS DEFINED, and how it comes to be. The controller's
 *    three state fields are uninitialised members in *both* trees -- the Phase 5 change does not
 *    declare starting values for them, and the only thing it adds is a method that writes zero into
 *    all three on demand -- so a controller nobody has driven holds whatever its storage held. The
 *    preparation below is therefore not decoration: `reset_integrator()` defines the integrator,
 *    then a finite `control_attitude()` defines the body-rate setpoint, and then the *first*
 *    `control_bodyrate()` with a ground speed at or below the integration gate defines the last
 *    output without touching the integrator it just wrote. Finite input alone does not define these
 *    fields -- `control_attitude()` leaves the last output alone and `control_bodyrate()` leaves the
 *    setpoint alone -- which is exactly why the order is spelled out here and why it is asserted
 *    rather than assumed.
 *
 * 3. THE NEVER-RUN READ IS EXPOSED RATHER THAN MASKED, because it is the reason claim 2 is not
 *    vacuous. `run_residue()` constructs a controller on bytes of the caller's choosing and asks it
 *    for a wheel command before anything has prepared it: two runs over two different fill patterns
 *    must answer differently, and that difference is the read of uninitialised storage, measured
 *    rather than remarked. What this harness does *not* do is claim that a never-run controller is
 *    neutral: it is not, in either tree, and the clear is a defined write rather than a synonym for
 *    a run that never happened.
 *
 * This file names nothing Phase 5-specific, includes nothing but the controller it is testing, and
 * takes no compile-time switch: the same program is compiled against both trees. That is the point.
 */

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <new>

#include "fw_wheel_controller.h"

// --- trace output ------------------------------------------------------------------------------

// A value is emitted by its bit pattern rather than by a decimal rendering: `-0.0f` and `0.0f`
// compare equal as floats, and so does anything a formatting layer cares to round.
static void emit_value(const char *sequence, int cycle, const char *name, float value)
{
	uint32_t bits = 0u;
	std::memcpy(&bits, &value, sizeof(bits));
	std::printf("VALUE %s %d %s %08x\n", sequence, cycle, name, bits);
}

// --- the shapes, mirroring FixedwingAttitudeControl::Run() --------------------------------------

enum Shape {
	SHAPE_NEUTRAL = 0,
	SHAPE_ENABLED = 1,
	SHAPE_DISABLED = 2,
};

// One cycle of the wheel block. `heading` may be a NaN, which is how the module's own
// `PX4_ISFINITE(runway_control.wheel_steering_heading_rad)` arm distinguishes "the arbitration
// reserved a heading" from "it did not"; `refused` is the Phase 5 refusal arm, which in this
// differential is never set, because a Phase 3 baseline has no frame that can set it.
struct Step {
	int shape;
	float heading;
	bool refused;
	float yaw;          // euler_angles.psi()
	float dt;
	float z_rate;       // angular_velocity.xyz[2]
	float groundspeed;
	float groundspeed_scale;
	float nudging_rate;
	float manual_yaw;
};

// The module's own member, carried across cycles exactly as the module carries it.
struct Consumer {
	WheelController ctrl;
	float cached_yaw_setpoint{NAN};
	float published{0.f};

	// `configure()` is `parameters_update()`. The values are the fixed battery's, not tuned here:
	// the differential compares two trees, so any settings would do as long as both get the same.
	void configure()
	{
		ctrl.set_time_constant(0.1f);
		ctrl.set_k_p(0.2f);
		ctrl.set_k_i(0.1f);
		ctrl.set_k_ff(0.4f);
		ctrl.set_integrator_max(0.4f);
		ctrl.set_max_rate(1.0471976f); // FW_W_RMAX, 60 deg/s
	}

	void run(const Step &step, int cycle, const char *sequence)
	{
		float wheel_u = 0.f;

		if (step.shape == SHAPE_NEUTRAL) {
			ctrl.reset_integrator();
			cached_yaw_setpoint = NAN;

		} else if (step.shape == SHAPE_ENABLED) {
			// The heading-selection chain, three arms plus the refusal arm that Phase 5 adds and that
			// this battery never enters.
			if (step.refused) {
				cached_yaw_setpoint = step.yaw;

			} else if (std::isfinite(step.heading)) {
				cached_yaw_setpoint = step.heading;

			} else if (!std::isfinite(cached_yaw_setpoint)) {
				cached_yaw_setpoint = step.yaw;
			}

			const float attitude_return = ctrl.control_attitude(cached_yaw_setpoint, step.yaw);
			const float bodyrate_return = ctrl.control_bodyrate(step.dt, step.z_rate, step.groundspeed,
						       step.groundspeed_scale);

			emit_value(sequence, cycle, "attitude_return", attitude_return);
			emit_value(sequence, cycle, "bodyrate_return", bodyrate_return);

			wheel_u = bodyrate_return + step.nudging_rate;

		} else {
			ctrl.reset_integrator();
			cached_yaw_setpoint = NAN;
			wheel_u = step.manual_yaw;
		}

		// The publication at the end of the block, verbatim.
		published = std::isfinite(wheel_u) ? wheel_u : 0.f;

		emit_value(sequence, cycle, "cached_setpoint", cached_yaw_setpoint);
		emit_value(sequence, cycle, "wheel_u", wheel_u);
		emit_value(sequence, cycle, "published", published);
	}
};

// A finite cycle: the shape the module spends its life in, used for the bulk of every battery.
static Step finite_cycle(float heading, float yaw, float z_rate, float groundspeed)
{
	Step s{};
	s.shape = SHAPE_ENABLED;
	s.heading = heading;
	s.refused = false;
	s.yaw = yaw;
	s.dt = 0.02f;
	s.z_rate = z_rate;
	s.groundspeed = groundspeed;
	s.groundspeed_scale = 1.f;
	s.nudging_rate = 0.f;
	s.manual_yaw = 0.f;
	return s;
}

// Every sequence's consumer has static storage duration, and that is the premise of the equality
// claim rather than a style choice: static storage is zero-initialised before any other
// initialisation runs, in both trees, so both controllers start from the same state and the trace is
// a statement about the code rather than about what was on the stack. What the baseline cannot offer
// is the same guarantee for a consumer the module constructs on its own stack -- that difference is
// measured by `run_residue_differential()`.
static void run_sequence_a()
{
	// A reserved heading held across cycles: the heading arrives finite and is cached, the yaw moves
	// under it, the ground speed changes the scaling region, and the phase ends on the neutral branch.
	const char *name = "A";
	static Consumer c;
	c.configure();

	c.run(finite_cycle(0.30f, 0.10f, 0.05f, 8.f), 0, name);

	Step s = finite_cycle(0.30f, 0.20f, 0.10f, 12.f);
	s.groundspeed_scale = 0.6f;
	c.run(s, 1, name);

	s = finite_cycle(0.30f, 0.30f, -0.40f, 20.f);
	s.groundspeed_scale = 0.35f;
	c.run(s, 2, name);

	s = finite_cycle(0.30f, 0.30f, -0.90f, 25.f);
	s.groundspeed_scale = 0.3f;
	c.run(s, 3, name);

	s = {};
	s.shape = SHAPE_NEUTRAL;
	c.run(s, 4, name);

	// Post-clear integration must start from nothing, which is what `reset_integrator()` is for.
	c.run(finite_cycle(0.30f, 0.30f, 0.2f, 10.f), 5, name);

	// The non-finite-input probe, after finite calls only.
	s = finite_cycle(NAN, NAN, NAN, NAN);
	s.dt = NAN;
	c.run(s, 6, name);
}

static void run_sequence_b()
{
	// The manual fallback: disabled cycles interleaved with enabled ones, so both the integrator and
	// the cached heading cross branch boundaries in both directions.
	const char *name = "B";
	static Consumer c;
	c.configure();

	c.run(finite_cycle(0.20f, -0.10f, 0.03f, 6.f), 0, name);

	Step s = {};
	s.shape = SHAPE_DISABLED;
	s.manual_yaw = -0.55f;
	c.run(s, 1, name);

	c.run(finite_cycle(NAN, 0.40f, 0.30f, 18.f), 2, name); // no heading, no cache: yaw is used

	s = {};
	s.shape = SHAPE_NEUTRAL;
	c.run(s, 3, name);

	c.run(finite_cycle(0.45f, 0.40f, 0.10f, 9.f), 4, name);

	s = {};
	s.shape = SHAPE_DISABLED;
	s.manual_yaw = 0.75f;
	c.run(s, 5, name);

	s = {};
	s.shape = SHAPE_NEUTRAL;
	c.run(s, 6, name);

	// Non-finite angular rate only: `control_bodyrate()` returns its last output constrained, and
	// `control_attitude()` returns the body-rate setpoint it already holds.
	s = finite_cycle(0.10f, 0.30f, NAN, 10.f);
	s.groundspeed_scale = NAN;
	c.run(s, 7, name);
}

static void run_sequence_c()
{
	// The integrator's own limits: enough saturated cycles to drive it to both clamps, and enough
	// ground speed for the `groundspeed > 1.f` integration gate to be exercised on both sides.
	const char *name = "C";
	static Consumer c;
	c.configure();

	c.run(finite_cycle(1.20f, -1.20f, 0.0f, 0.4f), 0, name); // below the integration gate
	c.run(finite_cycle(1.20f, -1.20f, 0.0f, 3.0f), 1, name);

	for (int i = 2; i < 6; i++) {
		Step s = finite_cycle(1.20f, -1.20f, -0.80f, 15.f);
		s.groundspeed_scale = 0.5f;
		c.run(s, i, name);
	}

	for (int i = 6; i < 10; i++) {
		Step s = finite_cycle(-1.20f, 1.20f, 0.80f, 15.f);
		s.groundspeed_scale = 0.5f;
		c.run(s, i, name);
	}

	c.run(finite_cycle(-1.20f, 1.20f, 0.0f, 0.9f), 10, name);
}

static void run_sequence_d()
{
	// A wrap across the pi boundary, and the zero-order hold that a cached heading keeps when the
	// published heading goes non-finite while a cache exists.
	const char *name = "D";
	static Consumer c;
	c.configure();

	c.run(finite_cycle(3.00f, -3.00f, 0.0f, 5.f), 0, name);
	c.run(finite_cycle(NAN, -3.05f, 0.0f, 5.f), 1, name); // cached heading survives the NaN publish
	c.run(finite_cycle(NAN, 3.10f, 0.0f, 5.f), 2, name);

	Step s = finite_cycle(0.0f, -3.14f, 0.0f, 5.f);
	s.nudging_rate = 0.25f;
	c.run(s, 3, name);

	s = {};
	s.shape = SHAPE_DISABLED;
	s.manual_yaw = -1.f;
	c.run(s, 4, name);

	c.run(finite_cycle(NAN, -3.14f, 0.0f, 5.f), 5, name); // cache was dropped: yaw is used
}

static void run_sequence_e()
{
	// A controller that has never run, asked for an answer anyway. `control_attitude()` with no setpoint
	// and `control_bodyrate()` with a non-finite angular rate are the two inputs that return state
	// rather than compute it -- so on a virgin controller both answers are statements about the
	// controller's starting state and nothing else.
	//
	// Read this sequence for what it is: a statement about *static storage duration*, not about the
	// class. Static storage is zero-initialised before any other initialisation runs, and the default
	// constructor does not write these three fields, so this consumer's bytes are zero in both trees
	// and the two answers agree. Nothing here says a controller the aircraft default-initialises is
	// neutral -- `run_residue()` is what asks that question, and its answer is that it is not.
	const char *name = "E";
	static Consumer c;
	c.configure();

	emit_value(name, 0, "attitude_return", c.ctrl.control_attitude(NAN, 0.f));
	emit_value(name, 0, "bodyrate_return", c.ctrl.control_bodyrate(0.02f, NAN, 12.f, 1.f));

	// And the first real cycle, whose integrator and last-output reads are the ones the residue
	// exposure below is about.
	emit_value(name, 1, "first_finite", c.ctrl.control_bodyrate(0.02f, 0.0f, 12.f, 1.f));
}

// --- the sensitivity measurement ------------------------------------------------------------------

// Storage for a controller that is *not* zeroed by the language, so that the two trees can be asked
// the same question about the same non-zero starting bytes.
alignas(Consumer) static unsigned char residue_storage[sizeof(Consumer)];

// Fill the whole buffer with one repeating 32-bit pattern, so that every float in it is the same
// finite, in-range-looking value regardless of the class's member offsets. The differential does not
// need to know where the fields are: it needs only that the bytes are not zero and not a NaN, so that
// whichever field a tree reads, it reads a definite number.
static void fill_residue(uint32_t pattern)
{
	for (size_t i = 0; i + sizeof(pattern) <= sizeof(residue_storage); i += sizeof(pattern)) {
		std::memcpy(residue_storage + i, &pattern, sizeof(pattern));
	}
}

// Constructing a controller on bytes of the caller's choosing, and asking it two questions in the two
// different orders the claims need.
//
// The construction is `new Consumer` and not `new Consumer()`, and that is the whole measurement: a
// `FixedwingAttitudeControl` default-initialises `_wheel_ctrl` -- its constructor does not mention it
// -- so a controller in the aircraft is constructed the first way. Value-initialising here would
// zero the storage before the constructor ran and hide exactly the read being measured.

// Claim 3: the read of state that nothing has written yet. No preparation, no defined state, no
// claim of neutrality -- just the two calls that return state instead of computing it, plus the first
// finite call. Run twice over two patterns, the answers have to move with the pattern, because the
// bytes are the only thing that changed.
static void run_residue(const char *tag, uint32_t pattern)
{
	fill_residue(pattern);

	Consumer *c = new (residue_storage) Consumer;
	c->configure();

	emit_value(tag, 0, "attitude_return", c->ctrl.control_attitude(0.25f, 0.10f));
	emit_value(tag, 0, "bodyrate_return", c->ctrl.control_bodyrate(0.02f, 0.0f, 12.f, 1.f));
	emit_value(tag, 1, "bodyrate_return", c->ctrl.control_bodyrate(0.02f, 0.05f, 12.f, 1.f));

	c->~Consumer();
}

// Claim 2, and then claim 1 again from a state the *code* wrote rather than the storage. The three
// calls are the production methods, in the order that makes each one's job unambiguous:
//
//   * `reset_integrator()` writes `_integrator`. It is Phase 3's own neutral mechanism and it is
//     deliberately not enough on its own -- the point of using it first is that it defines exactly one
//     field, so nothing below can be credited with defining two.
//   * a finite `control_attitude()` writes `_body_rate_setpoint`, and reads nothing but its arguments
//     and `_tc`, `_max_rate`, both of which `configure()` has already written.
//   * the first `control_bodyrate()` with `groundspeed <= 1.f` writes `_last_output` and -- because
//     the integration branch is guarded on `groundspeed > 1.f` -- does not read `_integrator` on the
//     way. It does read `_body_rate_setpoint` and `_last_output`'s own value is not read back, so
//     after it nothing is left undefined. That "at or below the gate" is load-bearing: at 12 m/s the
//     same call would read `_last_output` and `_integrator` in the integration branch before writing
//     either, which is the read this preparation exists to remove.
//
// Only then is the battery run, and it is run over the same value names the Phase 3 battery uses, so
// the comparison is between two traces of the same shape.
static void run_prepared(const char *tag, uint32_t pattern)
{
	fill_residue(pattern);

	Consumer *c = new (residue_storage) Consumer;
	c->configure();

	c->ctrl.reset_integrator();
	c->ctrl.control_attitude(0.25f, 0.10f);
	c->ctrl.control_bodyrate(0.02f, 0.0f, 1.f, 1.f);

	// From here the controller is in a state both trees can reach on purpose, and the battery below
	// is the differential: every published value has to match bit for bit.
	c->run(finite_cycle(0.25f, 0.10f, 0.05f, 8.f), 0, tag);

	Step s = finite_cycle(0.25f, 0.20f, -0.30f, 14.f);
	s.groundspeed_scale = 0.5f;
	c->run(s, 1, tag);

	s = finite_cycle(0.25f, 0.30f, 0.10f, 22.f);
	s.groundspeed_scale = 0.3f;
	s.nudging_rate = 0.15f;
	c->run(s, 2, tag);

	s = finite_cycle(NAN, 0.35f, 0.20f, 9.f); // cache survives a NaN publish, per the production arm
	c->run(s, 3, tag);

	s = finite_cycle(0.25f, 0.40f, NAN, 10.f);
	s.groundspeed_scale = NAN;
	c->run(s, 4, tag); // the non-finite-input arms of both stages

	s = {};
	s.shape = SHAPE_NEUTRAL;
	c->run(s, 5, tag); // and the Phase 3 neutral reset, which must leave the state defined too

	c->run(finite_cycle(0.25f, 0.45f, 0.15f, 11.f), 6, tag);

	c->~Consumer();
}

static void run_state_differentials()
{
	// Zeroed storage: the state the battery above starts from, and the one state both trees can be put
	// in on purpose. Whatever the trees disagree about, they must not disagree here.
	run_residue("R0", 0x00000000u);

	// 1.0e7f, repeated. Finite, positive, far outside every range the controller clamps to, and not a
	// pattern any real prior cycle produces -- so an answer that moves with it is an answer that read
	// storage rather than state.
	run_residue("R1", 0x4B189680u);

	// The same two patterns again, with the production preparation in between, so that the equality
	// the test driver asserts is between two defined states rather than between two guesses.
	run_prepared("P0", 0x00000000u);
	run_prepared("P1", 0x4B189680u);
}

int main()
{
	std::printf("HARNESS phase5_phase3_wheel_differential 1\n");

	run_sequence_a();
	run_sequence_b();
	run_sequence_c();
	run_sequence_d();
	run_sequence_e();
	run_state_differentials();

	std::printf("DONE\n");
	return 0;
}
