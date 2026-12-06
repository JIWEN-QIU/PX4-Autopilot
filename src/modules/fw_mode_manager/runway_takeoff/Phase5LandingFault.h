/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
#pragma once

// Phase 5 fault policy: what the vehicle does when the landing geometry it was released on stops
// being the geometry it can fly.
//
// `LandingGeometry` decides whether an uploaded landing pattern is landable, and
// `Phase5LandingPlan::groundReleaseBlocked()` / `uploadedLandingPatternBlocked()` decide whether that
// verdict permits a release or a conversion. None of them says what happens afterwards, to a vehicle
// that is already flying a validated geometry when the attestation behind it goes away. That is this
// type, and it is the only place in the tree where "the accepted target is gone" is turned into a
// flight action.
//
// Three properties are load-bearing, and each is a place where a plausible simplification would be
// unsafe:
//
//   * **The branches are layered by where the vehicle is, not by what went wrong.** A validated
//     geometry can be lost at any point between the release and the flare, and the correct response
//     is different at each point: on the ground nothing moves at all, before the LAND leg the
//     vehicle holds above the landing site, on the LAND leg before the flare it is sent around, and
//     after the flare there is nothing left to command because the landing is already committed. The
//     phase is therefore an input. The first response is latched until flare commitment; crossing
//     into flare permanently closes automated climb requests, including a delayed or rejected retry.
//
//   * **A command is never a transition.** Publishing `VEHICLE_CMD_DO_REPOSITION` or
//     `VEHICLE_CMD_DO_GO_AROUND` is a request; PX4 refuses, delays or drops it for its own reasons --
//     the mode switch can be rejected, the landing controller refuses every *automatic* abort
//     criterion once it is flaring (it exempts the operator's own, which is why withholding ours
//     past the flare is a policy choice and not a platform limit), and the navigator only turns an
//     abort status into a loiter on a cycle where the
//     landing status is newer than its own setpoint. So every command carries a bounded wait for an
//     *observation* that proves it took effect, and the verdict distinguishes "asked" from
//     "confirmed". When the observation never arrives the verdict says so and stops claiming the
//     descent was prevented; it does not report the request as the outcome.
//
//   * **An unmeasured bound is reported, not invented.** The bound is the operator's
//     `P5G_ABRT_WDOG`, in microseconds, and `0` means "unresolved": no developmental SITL run has
//     measured PX4's landing-abort transition latency on this airframe yet, so there is no honest
//     number to default to. An unresolved bound does not weaken the response -- the command is still
//     issued, once -- but it cannot ever certify the transition by elapsing, so an unconfirmed
//     request stays reported as unconfirmed and operator-required for as long as it lasts. That is
//     the fail-closed reading of "report the unresolved parameter instead of inventing a value".
//
// The type is deliberately free of PX4 headers, like its neighbours: the whole policy above -- which
// action each phase takes, when a command is issued, when it is retried, when it is abandoned and
// what the operator is told -- is executed on the host by `test/phase5_landing_fault_snapshot_test.py`
// rather than only read out of the navigator that drives it. The navigator adapts uORB topics to
// `Inputs`, owns a `State`, and acts on the returned `Verdict`; nothing else decides any of it.

#include <cmath>
#include <cstdint>

namespace runwaytakeoff
{

class Phase5LandingFault
{
public:
	// Where the vehicle is relative to the landing the geometry describes. The distinction that
	// matters is not altitude but what is still reversible: `LandActive` is the window in which PX4's
	// own go-around still does something, and `Flaring` is the window in which it does not.
	enum class Phase : uint8_t {
		None = 0,        // not flying a Phase 5 landing: feature off, no pattern, or nothing pending
		OnGround = 1,    // on the ground, before the takeoff roll has started
		Airborne = 2,    // airborne, the LAND item is not the active setpoint yet
		LandActive = 3,  // the LAND item is the active setpoint and the flare has not started
		Flaring = 4,     // the flare has started: the point of no return
	};

	// What the caller has to do. One action per verdict, so a caller cannot execute half of a branch.
	// Unscoped with a fixed underlying type, like `Reason` below and like `Phase5LandingPlan::Reason`,
	// so a caller can carry one in a `uint8_t` status field without a cast at every use.
	enum Action : uint8_t {
		ACTION_NONE = 0,                 // nothing to do; the caller keeps its own default behaviour
		ACTION_INHIBIT_RELEASE = 1,      // hold the release; no command, the takeoff roll may not start
		ACTION_REQUEST_HOLD = 2,         // command a native reposition-hold at the abort clearance
		ACTION_REQUEST_GO_AROUND = 3,    // command a native go-around off the LAND leg
		ACTION_KEEP_NATIVE_LANDING = 4,  // command nothing: the landing is committed, alarm only
	};

	enum Severity : uint8_t {
		SEVERITY_NONE = 0,
		SEVERITY_WARNING = 1,   // reported, mitigation in progress or already in force
		SEVERITY_CRITICAL = 2,  // operator action required; the vehicle is not protected by this policy
	};

	// Why the fault fired and, once the watchdog has run, what came of the response. `cause` is the
	// reason the geometry stopped being usable and never changes for a latched fault; `reason` is the
	// current operator-facing state and does change, because "we asked and it timed out" is a
	// different thing to tell the operator than "we asked".
	enum Reason : uint8_t {
		REASON_NONE = 0,
		REASON_SESSION_INVALID = 1,        // the session record no longer attests the captured positions
		REASON_SESSION_MISMATCH = 2,       // the live session is not the one the plan was derived for
		REASON_TARGET_INVALID = 3,         // the held effective plan is no longer valid
		REASON_GEOMETRY_NOT_ACCEPTED = 4,  // on the ground and no geometry has been accepted at all
		REASON_UNRESOLVED_WATCHDOG = 5,    // waiting on a bound no SITL evidence has measured
		REASON_TRANSITION_TIMEOUT = 6,     // the bound elapsed without the transition being observed
		REASON_TRANSITION_REJECTED = 7,    // PX4 answered the request with a non-accepted result
		REASON_MITIGATION_CONFIRMED = 8,   // the requested transition was observed
		REASON_POINT_OF_NO_RETURN = 9,     // past the flare; the landing is committed
	};

	// The bounded wait a command is under. `Idle` is also the state before any command.
	enum class Transition : uint8_t {
		Idle = 0,
		Awaiting = 1,   // issued, waiting for the observation
		Confirmed = 2,  // the observation arrived
		Expired = 3,    // the bound elapsed first
		Rejected = 4,   // PX4 answered with a non-accepted result
	};

	// One command, plus one retry. A third attempt would be a different intervention than the one
	// this policy claims to make, and an unbounded retry loop against a mode manager that keeps
	// refusing is how a "safe" response turns into a fight with the vehicle.
	static constexpr uint8_t kMaxAttempts = 2;

	struct Inputs {
		bool enabled{false};
		bool pattern_present{false};

		// A validated geometry was accepted for this flight, at some point. Latched by the caller: it
		// is what separates "the target we were released on is gone" from "there was never a target",
		// and only the first of those is this policy's business. A caller that reported only the
		// current validity could not tell the two apart, and would answer a mission that never had
		// Phase 5 geometry with a Phase 5 abort.
		bool accepted_ever{false};

		// The three facts that make the accepted target usable *now*. Kept separate rather than
		// pre-combined so the verdict can name which one went away.
		bool target_valid{false};      // the held effective plan is still valid
		bool session_valid{false};     // the session record still attests the captures
		bool session_matches{false};   // ...and is the session the plan was derived for

		Phase phase{Phase::None};

		// The bounded wait, in microseconds. `0` is "unresolved" and never expires.
		uint64_t watchdog_bound_us{0};

		// Observations for the attempt currently in flight. The caller reports them for the command
		// this policy issued, matched by command id and issue time, so a stale ack from an unrelated
		// command cannot confirm one of these.
		bool command_ack_received{false};
		bool command_ack_accepted{false};
		bool transition_proven{false};
	};

	// The caller-owned latch. Everything in it is set by `evaluate()` and survives between cycles;
	// the caller resets it (assigns a default one) exactly when the flight it describes has ended.
	struct State {
		bool latched{false};             // a fault has been decided for this flight
		bool flare_committed{false};     // once observed, no automated climb request for this flight
		Action action{ACTION_NONE};      // frozen at the first fault
		Phase phase{Phase::None};        // frozen at the first fault
		uint8_t cause{REASON_NONE};      // the reason the geometry stopped being usable

		Transition transition{Transition::Idle};
		uint64_t attempt_started_us{0};
		uint8_t attempts{0};

		bool exhausted{false};           // the bounded attempts are spent; nothing more will be sent
		uint8_t exhaust_reason{REASON_NONE};
	};

	struct Verdict {
		bool fault{false};               // a validated geometry was lost; latched for the flight
		Action action{ACTION_NONE};
		uint8_t severity{SEVERITY_NONE};
		uint8_t cause{REASON_NONE};
		uint8_t reason{REASON_NONE};
		Phase phase{Phase::None};

		bool issue_command{false};       // publish the action's command this cycle
		bool retry{false};               // ...and it is the one retry, not the first attempt
		bool operator_required{false};   // severity is critical: the policy is not protecting the flight
		bool point_of_no_return{false};  // past the flare
		bool watchdog_unresolved{false}; // the bound is 0: no transition can be certified by elapsing

		Transition transition{Transition::Idle};
		uint64_t elapsed_us{0};          // since the current attempt was issued
		uint8_t attempts{0};
	};

	// Evaluate one cycle. `state` carries the latch across cycles and is updated in place.
	static Verdict evaluate(const Inputs &inputs, uint64_t now_us, State &state);

	static const char *phaseToken(Phase phase);
	static const char *actionToken(Action action);
	static const char *severityToken(uint8_t severity);
	static const char *reasonToken(uint8_t reason);
	static const char *transitionToken(Transition transition);

	// The operator-readable sentence for `reason`. Never empty, and distinct per reason.
	static const char *reasonText(uint8_t reason);

private:
	static bool usable(const Inputs &inputs);
	static uint8_t causeOf(const Inputs &inputs);
	static Action actionForPhase(Phase phase);

	// The action that is a request and therefore under the watchdog, as opposed to one that is a
	// condition the caller applies itself.
	static bool commanded(Action action);
};

} // namespace runwaytakeoff
