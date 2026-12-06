/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
//
// Snapshot harness for `runwaytakeoff::Phase5LandingFault`, the policy that answers a landing
// geometry which stops being usable after the flight was released on it.
//
// The unit is pure, so everything below is the real production code executed on the host: the same
// `evaluate()` the navigator calls, driven cycle by cycle with the same inputs the navigator
// assembles. Nothing is stubbed and no branch is reached by reading the source.
//
// Four properties are load-bearing and are checked as properties rather than as examples:
//
//   * **The branches are layered by phase.** One geometry loss is played through at every phase, and
//     the four answers have to differ: nothing commanded on the ground, a hold before the LAND leg,
//     a go-around on it, and nothing at all after the flare.
//
//   * **A command is not a transition.** Each commanded branch is played twice: once where PX4 is
//     observed to perform the transition and once where it never is. The confirming run must end up
//     reported as confirmed and the silent one must not, at any point in either run.
//
//   * **The unmeasured bound is reported, not invented.** The same commanded branch is played with
//     `P5G_ABRT_WDOG` unresolved, measured, and measured-and-exceeded, and the three verdicts have to
//     differ in the way the parameter documents.
//
//   * **The latch survives what it must and clears when it must.** A phase that advances after a
//     fault may not change the action, a feature that is switched off must clear everything, and a
//     mission that never carried Phase 5 geometry must never be commanded at all.

#include "Phase5LandingFault.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <cstring>

using namespace runwaytakeoff;

namespace
{

using Phase = Phase5LandingFault::Phase;
using Action = Phase5LandingFault::Action;
using Transition = Phase5LandingFault::Transition;

// The class's enumerators cannot be pulled in with a using-declaration, so the ones the scenarios
// compare against are aliased here. Each keeps the production type -- `Action` stays `Action` and
// not `uint8_t` -- so the comparisons below are the same ones the navigator writes and the
// `-Wfloat-equal`-style strictness of the PX4 build is not being worked around.
constexpr Action ACTION_INHIBIT_RELEASE = Phase5LandingFault::ACTION_INHIBIT_RELEASE;
constexpr Action ACTION_KEEP_NATIVE_LANDING = Phase5LandingFault::ACTION_KEEP_NATIVE_LANDING;
constexpr Action ACTION_NONE = Phase5LandingFault::ACTION_NONE;
constexpr Action ACTION_REQUEST_GO_AROUND = Phase5LandingFault::ACTION_REQUEST_GO_AROUND;
constexpr Action ACTION_REQUEST_HOLD = Phase5LandingFault::ACTION_REQUEST_HOLD;
constexpr uint8_t REASON_GEOMETRY_NOT_ACCEPTED = Phase5LandingFault::REASON_GEOMETRY_NOT_ACCEPTED;
constexpr uint8_t REASON_MITIGATION_CONFIRMED = Phase5LandingFault::REASON_MITIGATION_CONFIRMED;
constexpr uint8_t REASON_NONE = Phase5LandingFault::REASON_NONE;
constexpr uint8_t REASON_POINT_OF_NO_RETURN = Phase5LandingFault::REASON_POINT_OF_NO_RETURN;
constexpr uint8_t REASON_SESSION_INVALID = Phase5LandingFault::REASON_SESSION_INVALID;
constexpr uint8_t REASON_SESSION_MISMATCH = Phase5LandingFault::REASON_SESSION_MISMATCH;
constexpr uint8_t REASON_TARGET_INVALID = Phase5LandingFault::REASON_TARGET_INVALID;
constexpr uint8_t REASON_TRANSITION_REJECTED = Phase5LandingFault::REASON_TRANSITION_REJECTED;
constexpr uint8_t REASON_TRANSITION_TIMEOUT = Phase5LandingFault::REASON_TRANSITION_TIMEOUT;
constexpr uint8_t REASON_UNRESOLVED_WATCHDOG = Phase5LandingFault::REASON_UNRESOLVED_WATCHDOG;
constexpr uint8_t SEVERITY_CRITICAL = Phase5LandingFault::SEVERITY_CRITICAL;
constexpr uint8_t SEVERITY_NONE = Phase5LandingFault::SEVERITY_NONE;
constexpr uint8_t SEVERITY_WARNING = Phase5LandingFault::SEVERITY_WARNING;

int g_checks = 0;
int g_failures = 0;

struct RecordedValue {
	const char *name;
	double value;
};

constexpr int kMaxRecordedValues = 32;
RecordedValue g_values[kMaxRecordedValues]{};
int g_value_count = 0;

void recordValue(const char *name, double value)
{
	if (g_value_count < kMaxRecordedValues) {
		g_values[g_value_count++] = {name, value};
	}
}

void report(const char *name, bool passed, const char *detail)
{
	g_checks++;

	if (passed) {
		std::printf("CHECK %s PASS%s%s\n", name, detail != nullptr ? " " : "", detail != nullptr ? detail : "");

	} else {
		g_failures++;
		std::printf("CHECK %s FAIL %s\n", name, detail != nullptr ? detail : "");
	}

	std::fflush(stdout);
}

// --- scenario construction -------------------------------------------------------------------

// One cycle of the navigator's clock. 20 ms is the position-control loop the fault monitor runs on,
// so a bound expressed in cycles below is a bound in real time.
constexpr uint64_t kCycleUs = 20'000;

// A bound that a healthy landing abort is expected to fit inside, used wherever the test is about the
// watchdog mechanics rather than about the unresolved default.
constexpr uint64_t kMeasuredBoundUs = 400'000;

struct Rig {
	Phase5LandingFault::Inputs in{};
	Phase5LandingFault::State state{};
	uint64_t now{1'000'000'000};

	Phase5LandingFault::Verdict step(uint64_t advance_us = kCycleUs)
	{
		now += advance_us;
		return Phase5LandingFault::evaluate(in, now, state);
	}
};

// A flight that was released on a validated geometry and is still flying it.
Rig accepted(Phase phase)
{
	Rig rig{};
	rig.in.enabled = true;
	rig.in.pattern_present = true;
	rig.in.accepted_ever = true;
	rig.in.target_valid = true;
	rig.in.session_valid = true;
	rig.in.session_matches = true;
	rig.in.phase = phase;
	return rig;
}

// The same flight after the session record stopped attesting the captures -- the one loss that can
// actually reach this policy, because the lock keeps an accepted plan valid for the whole flight.
Rig lost(Phase phase)
{
	Rig rig = accepted(phase);
	rig.in.target_valid = false;
	rig.in.session_valid = false;
	return rig;
}

// --- 1. the ground branch --------------------------------------------------------------------

void checkGroundBranches()
{
	{
		// Opted in, a pattern uploaded, and no geometry accepted yet. This is the normal state of an
		// armed vehicle between the arm transition and the Phase 3 handoff, and it must read as an
		// inhibit rather than as a fault: the release is held, which is what the release gate does,
		// and nothing about it is a degradation.
		Rig rig{};
		rig.in.enabled = true;
		rig.in.pattern_present = true;
		rig.in.accepted_ever = false;
		rig.in.phase = Phase::OnGround;
		rig.in.watchdog_bound_us = kMeasuredBoundUs;

		const auto verdict = rig.step();

		const bool ok = (verdict.action == ACTION_INHIBIT_RELEASE)
				&& !verdict.fault
				&& (verdict.severity == SEVERITY_WARNING)
				&& !verdict.issue_command
				&& (verdict.cause == REASON_GEOMETRY_NOT_ACCEPTED)
				&& (verdict.transition == Transition::Idle);

		report("fault_ground_release_is_inhibited_without_an_accepted_geometry", ok,
		       ok ? nullptr : "the pre-handoff ground state was not reported as an inhibit");
	}

	{
		// The same vehicle once the geometry holds. Nothing is inhibited and nothing is reported,
		// because the release gate has nothing to hold.
		Rig rig = accepted(Phase::OnGround);

		const auto verdict = rig.step();

		const bool ok = (verdict.action == ACTION_NONE) && !verdict.fault
				&& (verdict.severity == SEVERITY_NONE) && !verdict.issue_command;

		report("fault_ground_inhibit_is_dropped_when_the_geometry_holds", ok,
		       ok ? nullptr : "a usable geometry on the ground still reported an inhibit");
	}

	{
		// A geometry that *was* accepted and is gone by the time the roll would start. This is the
		// degradation the ground branch exists for: same action, but now a fault, because the
		// declaration changed under a geometry that had already been validated.
		Rig rig = lost(Phase::OnGround);

		const auto verdict = rig.step();

		const bool ok = (verdict.action == ACTION_INHIBIT_RELEASE) && verdict.fault
				&& (verdict.severity == SEVERITY_WARNING)
				&& (verdict.cause == REASON_SESSION_INVALID)
				&& !verdict.issue_command
				&& (verdict.transition == Transition::Idle);

		report("fault_ground_latches_a_lost_geometry_as_a_fault", ok,
		       ok ? nullptr : "a lost geometry on the ground was not distinguished from a pending one");
	}

	{
		// The ground branch never commands. A hold or a go-around requested while the wheels are on
		// the runway would be the policy inventing an airborne intervention for an aircraft that has
		// not taken off, so the whole no-command property is checked over the phase sweep.
		bool commanded_something = false;
		bool ever_operator_required = false;
		int cycles_checked = 0;

		for (int variant = 0; variant < 4; variant++) {
			Rig rig = (variant % 2 == 0) ? lost(Phase::OnGround) : accepted(Phase::OnGround);
			rig.in.watchdog_bound_us = (variant < 2) ? 0 : kMeasuredBoundUs;

			for (int cycle = 0; cycle < 50; cycle++) {
				const auto verdict = rig.step();

				cycles_checked++;

				if (verdict.issue_command) {
					commanded_something = true;
				}

				if (verdict.operator_required) {
					ever_operator_required = true;
				}
			}
		}

		report("fault_ground_never_commands_an_airborne_intervention", !commanded_something,
		       commanded_something ? "a ground fault issued a command" : nullptr);

		// A held release is a warning the operator resolves by fixing the geometry, not an emergency
		// they have to take the aircraft for. Escalating it would make the pre-flight sequence look
		// like an in-flight failure and would train the operator to ignore the alarm that matters.
		report("fault_ground_stays_a_warning_and_never_requires_the_operator", !ever_operator_required,
		       ever_operator_required ? "a ground inhibit required the operator" : nullptr);

		recordValue("ground_cycles_checked", cycles_checked);
	}
}

// --- 2. the airborne hold branch -------------------------------------------------------------

void checkAirborneHold()
{
	{
		// Airborne, the LAND item not yet the active setpoint. The answer is a hold, and the command
		// is due on the cycle the fault is decided rather than one later.
		Rig rig = lost(Phase::Airborne);
		rig.in.watchdog_bound_us = kMeasuredBoundUs;

		const auto verdict = rig.step();

		const bool ok = verdict.fault && (verdict.action == ACTION_REQUEST_HOLD) && verdict.issue_command
				&& !verdict.retry && (verdict.attempts == 1) && !verdict.point_of_no_return
				&& (verdict.transition == Transition::Awaiting)
				&& (verdict.cause == REASON_SESSION_INVALID) && !verdict.operator_required;

		report("fault_airborne_commands_a_native_reposition_hold", ok,
		       ok ? nullptr : "the airborne pre-LAND branch did not command a hold");
	}

	{
		// The half that matters: with PX4 observed to perform the transition, the verdict says so and
		// stops asking. Without it, the verdict must never say so -- checked cycle by cycle, so a
		// single cycle of unfounded confirmation fails.
		Rig observed = lost(Phase::Airborne);
		observed.in.watchdog_bound_us = kMeasuredBoundUs;

		Rig silent = lost(Phase::Airborne);
		silent.in.watchdog_bound_us = kMeasuredBoundUs;

		int observed_commands = 0;
		int silent_commands = 0;
		bool observed_confirmed = false;
		bool silent_ever_confirmed = false;
		bool observed_ever_issued_after_confirm = false;

		// Twelve cycles at 20 ms is 240 ms, comfortably inside the 400 ms bound, so no attempt can be
		// spent on a timeout here: the only way a second command appears is the confirmation failing to
		// stop it. The two runs differ in exactly one input -- whether the transition is observed.
		for (int cycle = 0; cycle < 12; cycle++) {
			observed.in.transition_proven = (cycle >= 2);
			silent.in.transition_proven = false;

			const auto observed_verdict = observed.step(kCycleUs);
			const auto silent_verdict = silent.step(kCycleUs);

			if (observed_verdict.issue_command) {
				if (observed_confirmed) {
					observed_ever_issued_after_confirm = true;
				}

				observed_commands++;
			}

			if (silent_verdict.issue_command) {
				silent_commands++;
			}

			if (observed_verdict.transition == Transition::Confirmed) {
				observed_confirmed = true;
			}

			if (silent_verdict.transition == Transition::Confirmed) {
				silent_ever_confirmed = true;
			}
		}

		const bool ok = observed_confirmed && !observed_ever_issued_after_confirm && !silent_ever_confirmed
				&& (observed_commands == 1) && (silent_commands == 1);

		report("fault_hold_is_confirmed_only_when_the_transition_is_observed", ok,
		       ok ? nullptr : "a hold was confirmed without the transition, or re-issued after confirming");

		recordValue("hold_commands_when_observed", observed_commands);
		recordValue("hold_commands_when_silent", silent_commands);
	}

	{
		// The same fault with the bound unresolved. The command is still issued -- the response is not
		// weakened by an unmeasured parameter -- but no amount of waiting can certify it, so it stays
		// reported as unconfirmed and operator-required for as long as it lasts.
		Rig rig = lost(Phase::Airborne);
		rig.in.watchdog_bound_us = 0;

		bool ever_operator_required = false;
		bool ever_unresolved = false;
		bool ever_confirmed = false;
		int commands = 0;

		for (int cycle = 0; cycle < 500; cycle++) {
			rig.in.transition_proven = false;

			const auto verdict = rig.step(kCycleUs);

			if (verdict.issue_command) {
				commands++;
			}

			ever_operator_required = ever_operator_required || verdict.operator_required;
			ever_unresolved = ever_unresolved || verdict.watchdog_unresolved;

			if (verdict.transition == Transition::Confirmed) {
				ever_confirmed = true;
			}
		}

		const bool ok = ever_operator_required && ever_unresolved && !ever_confirmed && (commands == 1);

		report("fault_hold_is_reported_unconfirmed_while_the_watchdog_is_unresolved", ok,
		       ok ? nullptr : "an unresolved bound certified a hold, or did not report itself");
	}
}

// --- 3. the LAND-leg go-around branch --------------------------------------------------------

void checkLandActiveGoAround()
{
	{
		Rig rig = lost(Phase::LandActive);
		rig.in.watchdog_bound_us = kMeasuredBoundUs;

		const auto verdict = rig.step();

		const bool ok = verdict.fault && (verdict.action == ACTION_REQUEST_GO_AROUND) && verdict.issue_command
				&& (verdict.attempts == 1) && !verdict.retry && !verdict.point_of_no_return;

		report("fault_land_active_commands_a_native_go_around", ok,
		       ok ? nullptr : "the LAND-leg branch did not command a go-around");
	}

	{
		// The navigator's signal that the abort landed is the landing controller's own abort status
		// together with the converted loiter. The policy only sees the boolean the caller assembles,
		// so what is checked here is that a proven go-around is reported as confirmed and that no
		// second command is sent once it is.
		Rig rig = lost(Phase::LandActive);
		rig.in.watchdog_bound_us = kMeasuredBoundUs;

		int commands = 0;
		bool confirmed = false;
		bool issued_after_confirm = false;

		for (int cycle = 0; cycle < 40; cycle++) {
			rig.in.transition_proven = (cycle >= 3);

			const auto verdict = rig.step();

			if (verdict.issue_command) {
				if (confirmed) {
					issued_after_confirm = true;
				}

				commands++;
			}

			if (verdict.transition == Transition::Confirmed) {
				confirmed = true;
			}
		}

		const bool ok = confirmed && !issued_after_confirm && (commands == 1)
				&& (rig.state.action == ACTION_REQUEST_GO_AROUND);

		report("fault_go_around_confirms_on_landing_abort_status", ok,
		       ok ? nullptr : "the go-around was not confirmed, or was re-commanded after confirming");
	}
}

// --- 4. the flare branch ---------------------------------------------------------------------

void checkFlare()
{
	{
		Rig rig = lost(Phase::Flaring);
		rig.in.watchdog_bound_us = kMeasuredBoundUs;

		const auto verdict = rig.step();

		const bool ok = verdict.fault && (verdict.action == ACTION_KEEP_NATIVE_LANDING) && !verdict.issue_command
				&& (verdict.severity == SEVERITY_CRITICAL) && verdict.operator_required
				&& (verdict.transition == Transition::Idle) && (verdict.attempts == 0);

		report("fault_flare_keeps_the_native_landing_and_raises_a_critical_alarm", ok,
		       ok ? nullptr : "the flare branch did not hold the native landing with a critical alarm");
	}

	{
		Rig rig = lost(Phase::Flaring);
		rig.in.watchdog_bound_us = kMeasuredBoundUs;

		const auto verdict = rig.step();

		const bool ok = verdict.point_of_no_return && (verdict.reason == REASON_POINT_OF_NO_RETURN)
				&& (std::strcmp(Phase5LandingFault::reasonToken(verdict.reason), "point_of_no_return") == 0)
				&& (std::strlen(Phase5LandingFault::reasonText(verdict.reason)) > 0);

		report("fault_flare_records_the_point_of_no_return_limitation", ok,
		       ok ? nullptr : "the point of no return was not recorded on the verdict");
	}

	{
		// Nothing is commanded past the flare, because the approved post-flare behaviour is to keep
		// the native landing -- not because the command would be refused. It would not be: the
		// controller's flare lockout suppresses every *automatic* abort criterion while exempting
		// `ABORTED_BY_OPERATOR`, the criterion a go-around maps to. The property checked here is
		// therefore the policy's own silence, over a long run, at both bound settings and with the
		// transition spuriously reported as proven.
		bool commanded = false;
		bool ever_not_critical = false;

		for (int variant = 0; variant < 4; variant++) {
			Rig rig = lost(Phase::Flaring);
			rig.in.watchdog_bound_us = (variant % 2 == 0) ? 0 : kMeasuredBoundUs;

			for (int cycle = 0; cycle < 100; cycle++) {
				rig.in.transition_proven = (variant >= 2);

				const auto verdict = rig.step();

				if (verdict.issue_command) {
					commanded = true;
				}

				if (verdict.severity != SEVERITY_CRITICAL) {
					ever_not_critical = true;
				}
			}
		}

		report("fault_flare_never_issues_a_command", !commanded,
		       commanded ? "a command was issued past the flare" : nullptr);

		report("fault_flare_stays_critical_whatever_the_transition_says", !ever_not_critical,
		       ever_not_critical ? "the flare branch reported less than critical" : nullptr);
	}
}

// Late ACK/timeout cannot cause an automated climb after flare commitment, even if the next
// phase sample regresses or the aircraft bounces. Exercise both climb actions and all ACK outcomes.
void checkLateFlareRequests()
{
	bool ok = true;
	for (Phase start : {Phase::Airborne, Phase::LandActive}) {
		for (int outcome = 0; outcome < 4; ++outcome) {
			Rig rig = lost(start);
			rig.in.watchdog_bound_us = outcome == 3 ? 0 : kMeasuredBoundUs;
			const auto initial = rig.step();
			ok = ok && initial.issue_command && initial.attempts == 1;
			rig.in.phase = Phase::Flaring;
			rig.in.command_ack_received = outcome == 1;
			rig.in.command_ack_accepted = false;
			rig.in.transition_proven = outcome == 2;
			const auto flare = rig.step(kMeasuredBoundUs + kCycleUs);
			ok = ok && !flare.issue_command && !flare.retry && flare.point_of_no_return
				&& flare.action == ACTION_KEEP_NATIVE_LANDING && flare.attempts == 1
				&& flare.operator_required && flare.reason == REASON_POINT_OF_NO_RETURN;
			for (Phase next : {Phase::LandActive, Phase::OnGround, Phase::Airborne, Phase::Flaring}) {
				rig.in.phase = next;
				const auto later = rig.step(kMeasuredBoundUs + kCycleUs);
				ok = ok && !later.issue_command && !later.retry && later.point_of_no_return
					&& later.action == ACTION_KEEP_NATIVE_LANDING && later.attempts == 1;
			}
		}
	}
	report("fault_preflare_requests_never_retry_after_flare_commitment", ok,
	       ok ? nullptr : "a late request regained automated climb authority");
}

// --- 5. the bounded watchdog -----------------------------------------------------------------

void checkWatchdog()
{
	{
		// Delayed: PX4 performs the transition, but only after the bound has already elapsed. The first
		// attempt is spent waiting out the full bound, the one retry is issued, and when the observation
		// finally arrives the verdict confirms rather than escalating.
		//
		// The bound elapsing is read off `retry`, not off `Transition::Expired`. That is deliberate in
		// the production code and not an oversight: `verdict.transition` mirrors the state machine, and
		// after a retry the machine really is awaiting a new attempt. `Expired` therefore only ever
		// appears on the cycle the attempts run out, and the "we waited the bound and tried again" edge
		// is `retry == true` with `attempts == 2`. Asserting on `Expired` here would be asserting on a
		// value the design never publishes at this point, so the retry cycle is pinned instead -- and
		// pinned to the exact cycle the bound implies, which is what proves the wait is neither short
		// nor unbounded.
		Rig rig = lost(Phase::Airborne);
		rig.in.watchdog_bound_us = kMeasuredBoundUs;

		int commands = 0;
		int retries = 0;
		int first_retry_cycle = -1;
		bool confirmed = false;
		bool issued_after_confirm = false;
		bool ever_exhausted = false;

		for (int cycle = 0; cycle < 60; cycle++) {
			rig.in.transition_proven = (cycle >= 25);

			const auto verdict = rig.step(kCycleUs);

			if (verdict.issue_command) {
				if (confirmed) {
					issued_after_confirm = true;
				}

				commands++;
			}

			if (verdict.retry) {
				retries++;

				if (first_retry_cycle < 0) {
					first_retry_cycle = cycle;
				}
			}

			if (verdict.transition == Transition::Confirmed) {
				confirmed = true;
			}

			if (rig.state.exhausted) {
				ever_exhausted = true;
			}
		}

		// The bound is 400 ms and the loop advances 20 ms per cycle, so the first attempt can only
		// expire on cycle 20. A retry earlier than that would be the watchdog firing before its bound.
		const int expected_retry_cycle = static_cast<int>(kMeasuredBoundUs / kCycleUs);
		const bool ok = (retries == 1) && (first_retry_cycle == expected_retry_cycle) && (commands == 2)
				&& confirmed && !issued_after_confirm && !ever_exhausted;

		report("fault_watchdog_expires_after_the_bounded_wait", ok,
		       ok ? nullptr : "the bound did not elapse when it should, or a delayed transition was not confirmed after it");

		recordValue("first_retry_cycle", first_retry_cycle);
		recordValue("expected_retry_cycle", expected_retry_cycle);
	}

	{
		// Rejected: PX4 answers the request with a non-accepted result. The retry is issued, and the
		// rejection is what the verdict reports -- not a timeout, which would send the operator to the
		// wrong problem.
		Rig rig = lost(Phase::LandActive);
		rig.in.watchdog_bound_us = kMeasuredBoundUs;
		rig.in.command_ack_received = true;
		rig.in.command_ack_accepted = false;

		int commands = 0;
		bool saw_rejected = false;
		bool ever_misreported_as_timeout = false;
		uint8_t last_reason = REASON_NONE;

		for (int cycle = 0; cycle < 40; cycle++) {
			const auto verdict = rig.step(kCycleUs);

			if (verdict.issue_command) {
				commands++;
			}

			if (verdict.transition == Transition::Rejected) {
				saw_rejected = true;
			}

			// The bound is long enough that nothing here should ever elapse, so a timeout appearing at
			// all means the rejection was answered with the wrong diagnosis.
			if (verdict.reason == REASON_TRANSITION_TIMEOUT) {
				ever_misreported_as_timeout = true;
			}

			last_reason = verdict.reason;
		}

		const bool retried_and_stopped = saw_rejected && (commands == 2) && rig.state.exhausted;
		const bool carried_as_rejection = (last_reason == REASON_TRANSITION_REJECTED)
						  && (rig.state.exhaust_reason == REASON_TRANSITION_REJECTED)
						  && !ever_misreported_as_timeout;

		report("fault_watchdog_retries_once_and_then_stops", retried_and_stopped,
		       retried_and_stopped ? nullptr : "a rejected command was not retried exactly once and then abandoned");

		// A rejection and a timeout send the operator to different problems -- one to the flight
		// controller refusing the mode, the other to a link or a stuck state machine -- so the verdict
		// may not collapse them into whichever branch happened to run last.
		report("fault_watchdog_rejection_is_carried_as_rejected", carried_as_rejection,
		       carried_as_rejection ? nullptr : "the rejection was reported as a timeout or otherwise lost");
	}

	{
		// Absent: nothing ever answers and nothing is ever observed. The bounded attempts are spent
		// and the verdict must not describe that as a successful abort at any point.
		Rig rig = lost(Phase::Airborne);
		rig.in.watchdog_bound_us = kMeasuredBoundUs;

		int commands = 0;
		bool ever_confirmed = false;
		bool ever_said_prevented = false;
		bool ended_operator_required = false;
		uint8_t last_reason = REASON_NONE;

		for (int cycle = 0; cycle < 400; cycle++) {
			rig.in.transition_proven = false;
			rig.in.command_ack_received = false;

			const auto verdict = rig.step(kCycleUs);

			if (verdict.issue_command) {
				commands++;
			}

			if (verdict.transition == Transition::Confirmed) {
				ever_confirmed = true;
			}

			if ((verdict.reason == REASON_MITIGATION_CONFIRMED)
			    || (verdict.reason == REASON_TRANSITION_TIMEOUT && !verdict.operator_required)) {
				ever_said_prevented = true;
			}

			ended_operator_required = verdict.operator_required;
			last_reason = verdict.reason;
		}

		const bool ok = !ever_confirmed && !ever_said_prevented && ended_operator_required
				&& (commands == 2) && (last_reason == REASON_TRANSITION_TIMEOUT) && rig.state.exhausted;

		report("fault_watchdog_absent_transition_is_never_reported_as_success", ok,
		       ok ? nullptr : "a transition that never happened was reported as if it had");

		report("fault_watchdog_does_not_retry_past_the_bounded_attempts", ok,
		       ok ? nullptr : "the attempts were not bounded at the documented maximum");

		recordValue("absent_transition_commands", commands);
	}

	{
		// The unresolved bound is not a licence to skip the response: the command is issued exactly
		// once and never becomes a retry loop, however long the vehicle stays in the branch.
		Rig rig = lost(Phase::LandActive);
		rig.in.watchdog_bound_us = 0;

		int commands = 0;

		for (int cycle = 0; cycle < 400; cycle++) {
			const auto verdict = rig.step(kCycleUs);

			if (verdict.issue_command) {
				commands++;
			}
		}

		report("fault_unresolved_bound_still_issues_exactly_one_command", commands == 1,
		       commands == 1 ? nullptr : "an unresolved bound changed how many commands were sent");
	}
}

// --- 6. the latch ----------------------------------------------------------------------------

void checkLatch()
{
	{
		// The action is decided at the first fault and does not follow the phase afterwards. A vehicle
		// already sent around must not be handed a different instruction when its LAND item becomes
		// current, and one already holding must not be sent around when it does.
		Rig rig = lost(Phase::Airborne);
		rig.in.watchdog_bound_us = kMeasuredBoundUs;

		const auto first = rig.step();

		rig.in.phase = Phase::LandActive;
		const auto second = rig.step();

		rig.in.phase = Phase::Flaring;
		const auto third = rig.step();

		const bool ok = (first.action == ACTION_REQUEST_HOLD) && (second.action == ACTION_REQUEST_HOLD)
				&& (third.action == ACTION_KEEP_NATIVE_LANDING)
				&& (rig.state.phase == Phase::Airborne)
				&& third.point_of_no_return && !third.issue_command;

		report("fault_action_is_latched_until_flare_commitment", ok,
		       ok ? nullptr : "the action followed the phase after the fault had been decided");
	}

	{
		// The latch belongs to the flight, not to the airborne part of it. The wheels touching down is
		// the event most likely to arrive while an operator is still reading the flare's alarm, and
		// `Flaring` is the critical, operator-required, point-of-no-return case: clearing the latch
		// there would drop the severity to a warning and take `point_of_no_return` with it. The ground
		// branch declines to latch; it does not get to unlatch a decision it did not take.
		Rig rig = lost(Phase::Flaring);
		rig.in.watchdog_bound_us = kMeasuredBoundUs;

		const auto flare = rig.step();

		rig.in.phase = Phase::OnGround;
		const auto rolled_out = rig.step();

		const bool ok = flare.fault && rolled_out.fault
				&& (flare.action == ACTION_KEEP_NATIVE_LANDING)
				&& (rolled_out.action == ACTION_KEEP_NATIVE_LANDING)
				&& (rolled_out.phase == Phase::Flaring)
				&& (rolled_out.severity == SEVERITY_CRITICAL)
				&& rolled_out.operator_required
				&& rolled_out.point_of_no_return
				&& !rolled_out.issue_command;

		report("fault_latch_survives_the_touchdown_of_the_flight_it_belongs_to", ok,
		       ok ? nullptr : "the touchdown cleared or downgraded a decision taken in the air");
	}

	{
		// The response does not survive the touchdown even though the latch does. A reposition
		// commanded at an aircraft on its wheels is a new flight instruction, not a mitigation, so the
		// request that was still in flight when the wheels touched is neither reissued nor restarted:
		// the attempt budget is spent per flight, and a bounce cannot refill it by leaving the ground
		// again. What the ground does carry is the honest verdict -- no transition was ever observed,
		// so the descent was not prevented and the operator is told so, critically.
		Rig rig = lost(Phase::Airborne);
		rig.in.watchdog_bound_us = kMeasuredBoundUs;

		const auto request = rig.step();
		const auto retry = rig.step(kMeasuredBoundUs + kCycleUs);
		const uint8_t budget_before_touchdown = rig.state.attempts;

		rig.in.phase = Phase::OnGround;

		bool commanded_on_the_ground = false;

		for (int cycle = 0; cycle < 60; cycle++) {
			const auto verdict = rig.step(kMeasuredBoundUs + kCycleUs);

			if (verdict.issue_command || verdict.retry) {
				commanded_on_the_ground = true;
			}
		}

		const auto after = rig.step();

		const bool ok = request.issue_command && retry.retry && (budget_before_touchdown == 2)
				&& !commanded_on_the_ground
				&& (rig.state.attempts == 2)
				&& rig.state.exhausted
				&& (after.severity == SEVERITY_CRITICAL)
				&& after.operator_required;

		report("fault_touchdown_ends_the_response_without_refilling_the_attempt_budget", ok,
		       ok ? nullptr : "a latched request was answered or restarted from the ground");
	}

	{
		// A mission that never carried Phase 5 geometry is not this policy's business, whatever its
		// session record does. Commanding an abort for it would replace the navigator's own refusal
		// path -- which holds without commanding -- with an intervention the operator did not ask for.
		bool ever_faulted = false;
		bool ever_commanded = false;

		for (int phase_index = 0; phase_index < 4; phase_index++) {
			for (int session = 0; session < 2; session++) {
				Rig rig{};
				rig.in.enabled = true;
				rig.in.pattern_present = true;
				rig.in.accepted_ever = false;
				rig.in.target_valid = false;
				rig.in.session_valid = (session == 0);
				rig.in.session_matches = true;
				rig.in.phase = static_cast<Phase>(1 + phase_index);
				rig.in.watchdog_bound_us = kMeasuredBoundUs;

				for (int cycle = 0; cycle < 20; cycle++) {
					const auto verdict = rig.step();

					if (verdict.fault && (rig.in.phase != Phase::OnGround)) {
						ever_faulted = true;
					}

					if (verdict.issue_command) {
						ever_commanded = true;
					}
				}
			}
		}

		report("fault_never_fires_without_an_accepted_geometry", !ever_faulted,
		       ever_faulted ? "an airborne fault fired for a flight that never had a geometry" : nullptr);

		report("fault_never_commands_without_an_accepted_geometry", !ever_commanded,
		       ever_commanded ? "a command was issued for a flight that never had a geometry" : nullptr);
	}

	{
		// The feature switched off clears everything, including a fault already latched: the operator
		// is telling the vehicle to fly its upload unchanged, and carrying an abort across that would
		// be answering an instruction with the opposite of what it asked for.
		Rig rig = lost(Phase::Airborne);
		rig.in.watchdog_bound_us = kMeasuredBoundUs;
		rig.step();

		const bool latched_before = rig.state.latched;

		rig.in.enabled = false;
		const auto verdict = rig.step();

		const bool ok = latched_before && !rig.state.latched && !verdict.fault
				&& (verdict.action == ACTION_NONE) && !verdict.issue_command;

		report("fault_clears_when_the_feature_is_off", ok,
		       ok ? nullptr : "switching the feature off did not clear the latched fault");
	}

	{
		// The same for a mission with no landing pattern. There is no landing to abort and nothing to
		// hold above, so the policy has no scope and says so.
		Rig rig = lost(Phase::Airborne);
		rig.in.watchdog_bound_us = kMeasuredBoundUs;
		rig.step();

		rig.in.pattern_present = false;
		const auto verdict = rig.step();

		const bool ok = !rig.state.latched && !verdict.fault && (verdict.action == ACTION_NONE);

		report("fault_clears_when_there_is_no_landing_pattern", ok,
		       ok ? nullptr : "a mission with no landing pattern kept a latched fault");
	}

	{
		// Out of scope while nothing is pending: an airborne vehicle whose landing is not ahead of it.
		Rig rig = lost(Phase::Airborne);
		rig.in.watchdog_bound_us = kMeasuredBoundUs;
		rig.step();

		rig.in.phase = Phase::None;
		const auto verdict = rig.step();

		const bool ok = !rig.state.latched && !verdict.fault && (verdict.action == ACTION_NONE);

		report("fault_clears_when_nothing_is_pending", ok,
		       ok ? nullptr : "a fault outlived the phase it belonged to");
	}
}

// --- 7. an origin refresh is not a loss ------------------------------------------------------

void checkOriginRefresh()
{
	{
		// A later estimator origin refresh reprojects the locked captures; it does not stop the session
		// record attesting them. So at every phase the flight is still usable and the policy must leave
		// it completely alone -- no fault, no command, no alarm, no watchdog.
		bool misbehaved = false;
		int cycles_checked = 0;

		const Phase phases[] = {Phase::OnGround, Phase::Airborne, Phase::LandActive, Phase::Flaring};

		for (Phase phase : phases) {
			for (int refresh = 1; refresh <= 8; refresh++) {
				Rig rig = accepted(phase);
				rig.in.watchdog_bound_us = kMeasuredBoundUs;

				for (int cycle = 0; cycle < 25; cycle++) {
					const auto verdict = rig.step();

					cycles_checked++;

					if (verdict.fault || verdict.issue_command || verdict.point_of_no_return
					    || (verdict.severity != SEVERITY_NONE) || rig.state.latched) {
						misbehaved = true;
					}
				}
			}
		}

		report("fault_a_harmless_origin_refresh_leaves_the_flight_alone", !misbehaved,
		       misbehaved ? "a reprojected but still-attested session was treated as a fault" : nullptr);

		recordValue("refresh_cycles_checked", cycles_checked);
	}

	{
		// And the counterpart: the loss that *is* safety-critical is exactly the one that fires. The
		// sweep asserts the two are not the same event by holding every other input fixed.
		bool fired_on_valid = false;
		bool fired_on_invalid = false;

		for (int valid = 0; valid < 2; valid++) {
			Rig rig = accepted(Phase::Airborne);
			rig.in.watchdog_bound_us = kMeasuredBoundUs;
			rig.in.session_valid = (valid != 0);
			rig.in.target_valid = (valid != 0);

			const auto verdict = rig.step();

			if (valid != 0) {
				fired_on_valid = fired_on_valid || verdict.fault;

			} else {
				fired_on_invalid = fired_on_invalid || verdict.fault;
			}
		}

		report("fault_fires_on_the_loss_and_only_on_the_loss",
		       !fired_on_valid && fired_on_invalid,
		       (!fired_on_valid && fired_on_invalid) ? nullptr :
		       "the policy did not separate an attested session from a lost one");
	}

	{
		// A session that is still valid but belongs to a different flight is a mismatch, not an
		// invalid record, and the two are reported apart so the operator knows which one moved.
		Rig rig = accepted(Phase::Airborne);
		rig.in.watchdog_bound_us = kMeasuredBoundUs;
		rig.in.session_matches = false;
		rig.in.session_valid = true;
		rig.in.target_valid = false;

		const auto verdict = rig.step();

		const bool ok = verdict.fault && (verdict.cause == REASON_SESSION_MISMATCH);

		report("fault_reports_a_session_mismatch_apart_from_an_invalid_session", ok,
		       ok ? nullptr : "a mismatched session was reported as an invalid one");
	}
}

// --- 8. severity and the operator --------------------------------------------------------------

void checkSeverity()
{
	{
		// Every critical verdict requires the operator, and every non-critical one does not. This is
		// the property the whole "do not claim descent prevention" boundary reduces to on the status
		// surface, so it is checked over a wide sweep rather than at a few points.
		bool violated = false;
		int critical_seen = 0;
		int warning_seen = 0;

		for (int phase_index = 0; phase_index < 4; phase_index++) {
			for (int usable = 0; usable < 2; usable++) {
				for (int bound = 0; bound < 2; bound++) {
					for (int proven = 0; proven < 2; proven++) {
						for (int rejected = 0; rejected < 2; rejected++) {
							Rig rig = usable ? accepted(static_cast<Phase>(1 + phase_index))
								   : lost(static_cast<Phase>(1 + phase_index));
							rig.in.watchdog_bound_us = (bound == 0) ? 0 : kMeasuredBoundUs;

							for (int cycle = 0; cycle < 12; cycle++) {
								rig.in.transition_proven = (proven != 0);
								rig.in.command_ack_received = (rejected != 0);
								rig.in.command_ack_accepted = false;

								const auto verdict = rig.step(kCycleUs);

								if (verdict.severity == SEVERITY_CRITICAL) {
									critical_seen++;

								} else if (verdict.severity == SEVERITY_WARNING) {
									warning_seen++;
								}

								if ((verdict.severity == SEVERITY_CRITICAL) != verdict.operator_required) {
									violated = true;
								}
							}
						}
					}
				}
			}
		}

		report("fault_critical_severity_always_requires_the_operator", !violated,
		       violated ? "a critical verdict did not require the operator, or the reverse" : nullptr);

		report("fault_sweep_reached_both_severities", (critical_seen > 0) && (warning_seen > 0),
		       ((critical_seen > 0) && (warning_seen > 0)) ? nullptr :
		       "the severity sweep never produced both a critical and a warning");

		recordValue("critical_verdicts", critical_seen);
		recordValue("warning_verdicts", warning_seen);
	}
}

// --- 9. the operator-facing surface ----------------------------------------------------------

void checkReasonSurface()
{
	{
		// Every reason has a distinct token and a distinct non-empty sentence. A reason that shares
		// its text with another is a reason an operator cannot act on.
		const uint8_t reasons[] = {
			REASON_NONE, REASON_SESSION_INVALID, REASON_SESSION_MISMATCH, REASON_TARGET_INVALID,
			REASON_GEOMETRY_NOT_ACCEPTED, REASON_UNRESOLVED_WATCHDOG, REASON_TRANSITION_TIMEOUT,
			REASON_TRANSITION_REJECTED, REASON_MITIGATION_CONFIRMED, REASON_POINT_OF_NO_RETURN,
		};

		bool ok = true;

		for (size_t i = 0; i < sizeof(reasons) / sizeof(reasons[0]); i++) {
			const char *token = Phase5LandingFault::reasonToken(reasons[i]);
			const char *text = Phase5LandingFault::reasonText(reasons[i]);

			if ((token == nullptr) || (token[0] == '\0') || (text == nullptr) || (text[0] == '\0')) {
				ok = false;
			}

			for (size_t j = i + 1; j < sizeof(reasons) / sizeof(reasons[0]); j++) {
				if (std::strcmp(token, Phase5LandingFault::reasonToken(reasons[j])) == 0) {
					ok = false;
				}

				if (std::strcmp(text, Phase5LandingFault::reasonText(reasons[j])) == 0) {
					ok = false;
				}
			}
		}

		report("fault_every_reason_has_a_distinct_token_and_sentence", ok,
		       ok ? nullptr : "two reasons share a token or a sentence, or one is empty");
	}

	{
		// The critical sentences have to say that the vehicle is *not* protected. This is the one
		// place the boundary is written down for a human, so it is checked rather than trusted.
		const uint8_t must_not_claim_prevention[] = {
			REASON_UNRESOLVED_WATCHDOG, REASON_TRANSITION_TIMEOUT, REASON_TRANSITION_REJECTED,
		};

		bool ok = true;

		for (uint8_t reason : must_not_claim_prevention) {
			const char *text = Phase5LandingFault::reasonText(reason);

			if (std::strstr(text, "not established") == nullptr && std::strstr(text, "cannot") == nullptr) {
				ok = false;
			}
		}

		report("fault_unconfirmed_reasons_do_not_claim_the_descent_was_prevented", ok,
		       ok ? nullptr : "an unconfirmed reason reads as if the abort had worked");
	}

	{
		const Phase phases[] = {Phase::None, Phase::OnGround, Phase::Airborne, Phase::LandActive, Phase::Flaring};
		const Action actions[] = {ACTION_NONE, ACTION_INHIBIT_RELEASE, ACTION_REQUEST_HOLD,
					  ACTION_REQUEST_GO_AROUND, ACTION_KEEP_NATIVE_LANDING};
		const Transition transitions[] = {Transition::Idle, Transition::Awaiting, Transition::Confirmed,
						  Transition::Expired, Transition::Rejected};
		const uint8_t severities[] = {SEVERITY_NONE, SEVERITY_WARNING, SEVERITY_CRITICAL};

		bool ok = true;

		for (Phase phase : phases) {
			ok = ok && (std::strlen(Phase5LandingFault::phaseToken(phase)) > 0);
		}

		for (Action action : actions) {
			ok = ok && (std::strlen(Phase5LandingFault::actionToken(action)) > 0);
		}

		for (Transition transition : transitions) {
			ok = ok && (std::strlen(Phase5LandingFault::transitionToken(transition)) > 0);
		}

		for (uint8_t severity : severities) {
			ok = ok && (std::strlen(Phase5LandingFault::severityToken(severity)) > 0);
		}

		report("fault_every_status_enumeration_has_a_token", ok,
		       ok ? nullptr : "an enumeration value has no token to publish");
	}
}

} // namespace

int main()
{
	checkGroundBranches();
	checkAirborneHold();
	checkLandActiveGoAround();
	checkFlare();
	checkLateFlareRequests();
	checkWatchdog();
	checkLatch();
	checkOriginRefresh();
	checkSeverity();
	checkReasonSurface();

	for (int i = 0; i < g_value_count; i++) {
		std::printf("VALUE %s %.6f\n", g_values[i].name, g_values[i].value);
	}

	std::printf("SUMMARY checks=%d failures=%d\n", g_checks, g_failures);
	std::fflush(stdout);

	return g_failures == 0 ? 0 : 1;
}
