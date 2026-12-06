/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

#include "Phase5LandingFault.h"

namespace runwaytakeoff
{

bool
Phase5LandingFault::usable(const Inputs &inputs)
{
	return inputs.target_valid && inputs.session_valid && inputs.session_matches;
}

uint8_t
Phase5LandingFault::causeOf(const Inputs &inputs)
{
	// Most upstream first. A session that no longer attests the captures is the cause of the target
	// being unusable, not a second symptom of it, and naming the downstream one would send the
	// operator to the geometry when the thing that moved was the session.
	if (!inputs.accepted_ever) {
		return REASON_GEOMETRY_NOT_ACCEPTED;
	}

	if (!inputs.session_valid) {
		return REASON_SESSION_INVALID;
	}

	if (!inputs.session_matches) {
		return REASON_SESSION_MISMATCH;
	}

	return REASON_TARGET_INVALID;
}

Phase5LandingFault::Action
Phase5LandingFault::actionForPhase(Phase phase)
{
	switch (phase) {
	case Phase::OnGround:
		return ACTION_INHIBIT_RELEASE;

	case Phase::Airborne:
		return ACTION_REQUEST_HOLD;

	case Phase::LandActive:
		return ACTION_REQUEST_GO_AROUND;

	case Phase::Flaring:
		return ACTION_KEEP_NATIVE_LANDING;

	case Phase::None:
	default:
		return ACTION_NONE;
	}
}

bool
Phase5LandingFault::commanded(Action action)
{
	return (action == ACTION_REQUEST_HOLD) || (action == ACTION_REQUEST_GO_AROUND);
}

Phase5LandingFault::Verdict
Phase5LandingFault::evaluate(const Inputs &inputs, uint64_t now_us, State &state)
{
	Verdict verdict{};

	// Feature off, a mission with no landing pattern, or nothing pending at all. None of the three is
	// a fault and none of them has anything for this policy to answer, so the latch is dropped: an
	// opt-in that is switched off and on again, or a mission flown to its end, starts clean rather
	// than inheriting the previous flight's decision.
	if (!inputs.enabled || !inputs.pattern_present || (inputs.phase == Phase::None)) {
		state = State{};
		verdict.phase = inputs.phase;
		return verdict;
	}

	// On the ground the answer is the release gate's condition, not a fault branch: no command is
	// issued and no watchdog runs, because the thing that has to happen -- nothing -- is the caller
	// holding the roll. It is reported here as well so the operator has one surface that names the
	// landing geometry rather than only the gate's own alarm, and it is deliberately *not* latched:
	// "no geometry accepted yet" is a normal state to pass through on the way to the handoff, and
	// latching it would make the whole pre-flight sequence look like a failure.
	//
	// That is this branch's own choice about latching, and it is not a licence to end a decision that
	// was taken in the air. A latch belongs to the flight -- `phase5_landing_fault` says so, and it is
	// the caller, not this function, that ends a flight -- and clearing it on touchdown would do two
	// things the contract forbids: downgrade a `Flaring` latch's critical point-of-no-return alarm to a
	// warning at the instant the wheels touch, with no acknowledgement and nothing left saying the
	// geometry was lost; and hand a bounce or a touch-and-go a fresh budget of `kMaxAttempts`, so the
	// bound on attempts would be per-touchdown rather than per-flight. A latched state therefore falls
	// through to the reporting below, where the response is suppressed instead (see `airborne`).
	if ((inputs.phase == Phase::OnGround) && !state.latched) {
		state = State{};
		verdict.phase = Phase::OnGround;

		if (!usable(inputs)) {
			verdict.action = ACTION_INHIBIT_RELEASE;
			verdict.cause = causeOf(inputs);
			verdict.reason = verdict.cause;
			verdict.severity = SEVERITY_WARNING;
			// A degradation only if there was something to degrade from. Without this the alarm for a
			// geometry that was never accepted is indistinguishable from the alarm for one that was
			// accepted and then lost, and only the second means the declaration changed under us.
			verdict.fault = inputs.accepted_ever;
		}

		return verdict;
	}

	if (!state.latched) {
		if (!(inputs.accepted_ever && !usable(inputs))) {
			// Nothing was lost. Either the geometry is still usable, or there was never one to lose --
			// and the second case is the caller's own default behaviour, which this policy does not
			// restate. Answering a mission that never carried Phase 5 geometry with a Phase 5 abort
			// would replace a hold the operator understands with one they do not.
			verdict.phase = inputs.phase;
			return verdict;
		}

		state.latched = true;
		state.action = actionForPhase(inputs.phase);
		state.phase = inputs.phase;
		state.cause = causeOf(inputs);
	}

	verdict.fault = true;
	verdict.phase = state.phase;
	verdict.action = state.action;
	verdict.cause = state.cause;
	verdict.watchdog_unresolved = (inputs.watchdog_bound_us == 0);

	// Flare commitment dominates an earlier hold/go-around decision. Navigator maps our go-around
	// to the operator-abort criterion, so PX4's automatic-abort flare lockout cannot protect a late
	// retry. Latch this boundary before ACK/timeout processing; phase regression, touchdown and
	// delayed ACKs may never reopen automated climb authority within the same flight.
	if (inputs.phase == Phase::Flaring) {
		state.flare_committed = true;
	}

	if (state.flare_committed) {
		verdict.phase = Phase::Flaring;
		verdict.action = ACTION_KEEP_NATIVE_LANDING;
		verdict.point_of_no_return = true;
		verdict.severity = SEVERITY_CRITICAL;
		verdict.operator_required = true;
		verdict.reason = REASON_POINT_OF_NO_RETURN;
		verdict.transition = state.transition;
		verdict.attempts = state.attempts;
		verdict.elapsed_us = state.attempts > 0 && now_us >= state.attempt_started_us
				     ? now_us - state.attempt_started_us : 0;
		return verdict;
	}

	// The latch survives the touchdown; the *response* does not. A reposition or a go-around commanded
	// at an aircraft whose wheels are down is not a mitigation of an in-flight loss, it is a new flight
	// instruction, and the roll-out is not the moment to issue one. Nothing is therefore issued from
	// the ground -- first attempt or retry -- but nothing is retracted either: a mitigation that was
	// already observed stays reported as confirmed, and a request that was never observed still ages
	// into the takeover alarm rather than being quietly retired with the roll-out.
	const bool airborne = (inputs.phase != Phase::OnGround);

	if (!commanded(state.action)) {
		// Past the flare, or a phase with no action. No go-around is invented here, and the reason is
		// policy, not a platform lockout -- the two are easy to confuse and only one of them is true.
		// `FixedWingModeManager::updateLandingAbortStatus()` does refuse every *automatic* abort
		// criterion once `flaring` is set, but it exempts `ABORTED_BY_OPERATOR`, and
		// `vehicle_command_poll()` maps `VEHICLE_CMD_DO_GO_AROUND` to exactly that criterion: the
		// command this policy could send is the one PX4 would still honour, because PX4 keeps that
		// exemption precisely so a human can still abort a landing that has begun. The approved
		// post-flare behaviour is to keep the native landing, so the command is withheld on that
		// authority; withholding it is not evidence that the vehicle would have ignored it. What is
		// left is to say so: the landing is committed, the limitation is recorded, and the alarm is
		// critical because the operator's own go-around is the layer that can still act.
		verdict.point_of_no_return = (state.action == ACTION_KEEP_NATIVE_LANDING);
		verdict.severity = verdict.point_of_no_return ? SEVERITY_CRITICAL : SEVERITY_WARNING;
		verdict.operator_required = (verdict.severity == SEVERITY_CRITICAL);
		verdict.reason = verdict.point_of_no_return ? static_cast<uint8_t>(REASON_POINT_OF_NO_RETURN) :
				 verdict.cause;
		return verdict;
	}

	if (state.exhausted) {
		// Both bounded attempts are spent and no transition was ever observed. This is the state the
		// policy must not describe as a successful abort: the command was sent, PX4 did not do what
		// was asked, and reporting the request as the outcome would be exactly the claim the safety
		// boundary forbids. No further command is issued -- a third attempt is a different
		// intervention, and retrying against a refusal indefinitely is how a response becomes a fight.
		verdict.severity = SEVERITY_CRITICAL;
		verdict.operator_required = true;
		verdict.reason = state.exhaust_reason;
		verdict.transition = state.transition;
		verdict.attempts = state.attempts;
		verdict.elapsed_us = (now_us >= state.attempt_started_us) ? (now_us - state.attempt_started_us) : 0;
		return verdict;
	}

	if (state.transition == Transition::Idle) {
		state.attempts = 1;
		state.attempt_started_us = now_us;
		state.transition = Transition::Awaiting;
		verdict.issue_command = airborne;

	} else if (state.transition == Transition::Awaiting) {
		if (inputs.transition_proven) {
			state.transition = Transition::Confirmed;

		} else if (inputs.command_ack_received && !inputs.command_ack_accepted) {
			state.transition = Transition::Rejected;

		} else if ((inputs.watchdog_bound_us != 0)
			   && (now_us >= state.attempt_started_us)
			   && ((now_us - state.attempt_started_us) >= inputs.watchdog_bound_us)) {
			state.transition = Transition::Expired;
		}
	}

	// The outcome is read before the retry restarts the wait, so the reason the attempts were spent
	// is the one that actually ended them rather than the state the retry left behind.
	const Transition outcome = state.transition;

	if ((outcome == Transition::Rejected) || (outcome == Transition::Expired)) {
		// On the ground there is no retry to make: the request was for a flight that has ended, and
		// spending the second attempt on a command that is not sent would report an intervention that
		// did not happen. An unobserved request goes straight to the exhausted verdict instead, which
		// is the one that says the descent was not prevented.
		if (airborne && (state.attempts < kMaxAttempts)) {
			state.attempts++;
			state.attempt_started_us = now_us;
			state.transition = Transition::Awaiting;
			verdict.issue_command = true;
			verdict.retry = true;

		} else {
			state.exhausted = true;
			state.exhaust_reason = (outcome == Transition::Rejected) ? REASON_TRANSITION_REJECTED :
					       REASON_TRANSITION_TIMEOUT;
		}
	}

	verdict.transition = state.transition;
	verdict.attempts = state.attempts;
	verdict.elapsed_us = (now_us >= state.attempt_started_us) ? (now_us - state.attempt_started_us) : 0;

	if (state.exhausted) {
		verdict.severity = SEVERITY_CRITICAL;
		verdict.operator_required = true;
		verdict.reason = state.exhaust_reason;

	} else if (state.transition == Transition::Confirmed) {
		// Observed, not assumed: the transition was seen on the vehicle's own state. Reported as a
		// warning rather than cleared, because the geometry that was accepted for this flight is still
		// gone and the rest of the flight is now flying on the caller's default behaviour.
		verdict.severity = SEVERITY_WARNING;
		verdict.reason = REASON_MITIGATION_CONFIRMED;

	} else if (verdict.watchdog_unresolved) {
		// `P5G_ABRT_WDOG` is 0. No developmental SITL run has measured PX4's landing-abort transition
		// latency on this airframe, so there is no honest bound to certify the request against and
		// none is invented. The response is not weakened -- the command was issued -- but an
		// unobserved transition stays reported as unobserved instead of being aged into an assumed
		// one, and it stays operator-required for as long as it lasts.
		verdict.severity = SEVERITY_CRITICAL;
		verdict.operator_required = true;
		verdict.reason = REASON_UNRESOLVED_WATCHDOG;

	} else {
		verdict.severity = SEVERITY_WARNING;
		verdict.reason = state.cause;
	}

	return verdict;
}

const char *
Phase5LandingFault::phaseToken(Phase phase)
{
	switch (phase) {
	case Phase::OnGround:
		return "on_ground";

	case Phase::Airborne:
		return "airborne";

	case Phase::LandActive:
		return "land_active";

	case Phase::Flaring:
		return "flaring";

	case Phase::None:
	default:
		return "none";
	}
}

const char *
Phase5LandingFault::actionToken(Action action)
{
	switch (action) {
	case ACTION_INHIBIT_RELEASE:
		return "inhibit_release";

	case ACTION_REQUEST_HOLD:
		return "request_hold";

	case ACTION_REQUEST_GO_AROUND:
		return "request_go_around";

	case ACTION_KEEP_NATIVE_LANDING:
		return "keep_native_landing";

	case ACTION_NONE:
	default:
		return "none";
	}
}

const char *
Phase5LandingFault::severityToken(uint8_t severity)
{
	switch (severity) {
	case SEVERITY_WARNING:
		return "warning";

	case SEVERITY_CRITICAL:
		return "critical";

	case SEVERITY_NONE:
	default:
		return "none";
	}
}

const char *
Phase5LandingFault::transitionToken(Transition transition)
{
	switch (transition) {
	case Transition::Awaiting:
		return "awaiting";

	case Transition::Confirmed:
		return "confirmed";

	case Transition::Expired:
		return "expired";

	case Transition::Rejected:
		return "rejected";

	case Transition::Idle:
	default:
		return "idle";
	}
}

const char *
Phase5LandingFault::reasonToken(uint8_t reason)
{
	switch (reason) {
	case REASON_SESSION_INVALID:
		return "session_invalid";

	case REASON_SESSION_MISMATCH:
		return "session_mismatch";

	case REASON_TARGET_INVALID:
		return "target_invalid";

	case REASON_GEOMETRY_NOT_ACCEPTED:
		return "geometry_not_accepted";

	case REASON_UNRESOLVED_WATCHDOG:
		return "unresolved_watchdog";

	case REASON_TRANSITION_TIMEOUT:
		return "transition_timeout";

	case REASON_TRANSITION_REJECTED:
		return "transition_rejected";

	case REASON_MITIGATION_CONFIRMED:
		return "mitigation_confirmed";

	case REASON_POINT_OF_NO_RETURN:
		return "point_of_no_return";

	case REASON_NONE:
	default:
		return "none";
	}
}

const char *
Phase5LandingFault::reasonText(uint8_t reason)
{
	switch (reason) {
	case REASON_SESSION_INVALID:
		return "The landing session record no longer attests the captured reference positions.";

	case REASON_SESSION_MISMATCH:
		return "The live landing session is not the one the accepted landing geometry was derived for.";

	case REASON_TARGET_INVALID:
		return "The accepted Phase 5 landing geometry is no longer valid.";

	case REASON_GEOMETRY_NOT_ACCEPTED:
		return "No Phase 5 landing geometry has been accepted for this flight.";

	case REASON_UNRESOLVED_WATCHDOG:
		return "The landing-abort transition has not been observed and P5G_ABRT_WDOG is 0 (unresolved): "
		       "no measured PX4 transition latency is available to bound the wait, so the response cannot "
		       "be certified and the operator is required.";

	case REASON_TRANSITION_TIMEOUT:
		return "PX4 did not perform the requested landing-abort transition within P5G_ABRT_WDOG. Descent "
		       "prevention is not established and the operator is required.";

	case REASON_TRANSITION_REJECTED:
		return "PX4 rejected the requested landing-abort command. Descent prevention is not established and "
		       "the operator is required.";

	case REASON_MITIGATION_CONFIRMED:
		return "The requested landing-abort transition was observed on the vehicle.";

	case REASON_POINT_OF_NO_RETURN:
		return "The landing flare has started: native landing is retained, automated climb requests are withheld, and this "
		       "limitation is recorded.";

	case REASON_NONE:
	default:
		return "No Phase 5 landing fault.";
	}
}

} // namespace runwaytakeoff
