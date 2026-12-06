/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
#include "Phase5Evidence.h"

namespace runwaytakeoff
{

void Phase5Evidence::retire(State &state)
{
	// Every field that can carry a heading into the wheel controller, cleared together. The replay
	// bookkeeping (`accepted_sender_session_id`, `accepted_sequence`) and the airborne latch are
	// deliberately *not* touched: they are facts about the flight, not about the lease, and clearing
	// them would let a refused message reset the sequence floor it is being refused against.
	state.latched = false;
	state.valid = false;
	state.session_matches = false;
	state.heading_rad = NAN;
	state.lease_start_us = 0;
	state.lease_expires_us = 0;
}

bool Phase5Evidence::landedEstimateIsLive(const Inputs &inputs, const uint64_t now_us)
{
	// Absent, stamped in the future (a different clock, so no age is inferable), or older than the
	// bound: all three are the same answer, because none of them establishes what the land detector
	// is saying *now*. The age is taken against the cycle being evaluated, not the cycle the sample
	// arrived on, so a value the manager is still holding goes stale by itself.
	return inputs.landed_timestamp != 0
	       && inputs.landed_timestamp <= now_us
	       && now_us - inputs.landed_timestamp <= kMaxLandedSampleAgeUs;
}

bool Phase5Evidence::landedSampleNamesThisFlight(const Inputs &inputs, const State &state)
{
	// The sample and this flight's first cycle are read from the same clock, so the comparison places
	// the sample in the flight rather than merely near it. It is gated on the reading having been
	// taken and not on its value, because the comparison alone is satisfied by everything: the two
	// stamps are unsigned, so `landed_timestamp >= session_start_us` holds for every sample there
	// could ever be once `session_start_us` is zero, and reading that zero as "this flight began at
	// the clock's origin" would admit exactly the carried-over sample this test exists to refuse.
	// `State` belongs to the caller, and a session key set without the session change having been
	// seen is a `State` this question cannot be answered for; it is answered "no" rather than guessed
	// at, so an unrecorded start refuses the latch instead of arming it.
	return state.session_start_recorded && inputs.landed_timestamp >= state.session_start_us;
}

bool Phase5Evidence::flightEligible(const Inputs &inputs, const uint64_t now_us, const State &state,
				    uint8_t &reason)
{
	// Ordered by what an operator would fix first: the feature, then the flight, then the phase of
	// flight. Each of these is a reason not to steer on *anything*, so the message itself is not
	// examined until all of them hold.
	if (!inputs.enabled) {
		reason = REASON_DISABLED;
		return false;
	}

	if (!inputs.armed) {
		reason = REASON_NOT_ARMED;
		return false;
	}

	// The record attesting a flight, and an armed-session identity to bind to. A session key of zero
	// is not a flight: it is what the record reports before it has seen an arming edge, so accepting
	// it would bind evidence to nothing and let one flight's evidence outlive it.
	if (!inputs.session_valid || inputs.session_key == 0) {
		reason = REASON_SESSION_INVALID;
		return false;
	}

	// The reason this type exists. `landed` is forced true by the land detector through the early
	// takeoff phase, so a flight that has never been airborne would otherwise offer its whole takeoff
	// ground roll -- Phase 3's window, steering to a heading it is about to leave -- as a post-landed
	// rollout window. A flight that never took off cannot have landed.
	if (!state.airborne_seen) {
		reason = REASON_NOT_AIRBORNE_YET;
		return false;
	}

	if (!inputs.landed) {
		reason = REASON_NOT_LANDED;
		return false;
	}

	// `landed` is a claim about a measurement, and a claim nobody is still making is not one this
	// gate may act on. The manager reads it from `vehicle_land_detected` and keeps the last sample it
	// was given, so without this the flag would survive the land detector going quiet and keep
	// admitting fresh evidence for the rest of the flight -- the "receive a fresh landed=true"
	// requirement satisfied by a value that is no longer being produced.
	if (!landedEstimateIsLive(inputs, now_us)) {
		reason = REASON_LANDED_STALE;
		return false;
	}

	reason = REASON_NONE;
	return true;
}

Phase5Evidence::Verdict Phase5Evidence::evaluate(const Inputs &inputs, const uint64_t now_us, State &state)
{
	// A latch belongs to the flight that produced it, and so does the evidence that has not arrived
	// yet: the next flight starts with no airborne phase and no accepted sequence, because its takeoff
	// is still ahead of it. Detected here rather than demanded of the caller, so a session change
	// cannot be handled correctly at one call site and forgotten at another. The refusal count is a
	// diagnostic of the *gate*, not of the flight, so it survives the reset.
	if (inputs.session_key != state.session_key) {
		const uint32_t refusals = state.refusal_count;
		state = State{};
		state.session_key = inputs.session_key;
		state.refusal_count = refusals;
		// This flight's first cycle. A landed sample stamped before it was produced for the flight
		// before -- the manager holds the last `vehicle_land_detected` it read straight across the
		// disarm, and `landed=false` off such a sample would otherwise latch an airborne phase for an
		// aircraft that has not moved since it was armed. Taken as this cycle's clock, which can only
		// be later than the true arming instant and so can only make the rule stricter. Marked as
		// taken here, beside the instant, so a `State` carrying a session key but no reading of when
		// its flight began cannot be mistaken for one that began at the clock's origin.
		state.session_start_us = now_us;
		state.session_start_recorded = true;
	}

	// Observed before anything is judged, so that a flight which takes off and lands between two
	// evidence messages is eligible on the cycle it lands rather than one message later.
	//
	// A sample is what carries the claim, so the latch asks the same "is the land detector still
	// saying this" question the eligibility test below asks of `landed=true`, and adds the question
	// that one does not have to ask: whose flight is it saying it about. `!landed` off a sample
	// nobody is producing any more is not an observation of flight -- the manager holds the last
	// `vehicle_land_detected` it was given -- and neither is one produced while the flight before was
	// still in the air, however recently. Either would latch a takeoff that never happened, after
	// which the first fresh `landed=true`, the landing of a flight the gate never saw leave the
	// ground, reads as eligible. That is the takeoff ground roll the airborne requirement exists to
	// exclude, arriving by the back door.
	if (inputs.armed && inputs.session_valid && inputs.session_key != 0
	    && !inputs.landed && landedEstimateIsLive(inputs, now_us)
	    && landedSampleNamesThisFlight(inputs, state)) {
		state.airborne_seen = true;
	}

	Verdict verdict{};

	uint8_t flight_reason = REASON_NONE;
	verdict.landing_eligible = flightEligible(inputs, now_us, state, flight_reason);
	verdict.state = !inputs.enabled ? STATE_DISABLED
			: (verdict.landing_eligible ? STATE_ACTIVE : STATE_WAIT);

	// The window opens here, on the cycle the flight *first* becomes eligible, and the stamp is this
	// cycle's clock -- the same clock `receive_time_us` is read from the receiver on, which is what
	// makes the two comparable at all. `eligible_since_us == 0` is the only "no window open" marker
	// and it cannot collide with a real one: eligibility requires a live landed estimate, and a
	// `landed_timestamp` of zero is not live, so no eligible cycle can have `now_us == 0`.
	//
	// It is the *flight's* window and not each landing's, which is the one thing about this floor
	// worth arguing. A rollout that is interrupted -- a bounce, a go-around that returns -- makes the
	// flight ineligible for as long as it is off the ground, and re-opening the floor on the way back
	// down would put it at the second touchdown. The full-chain scenario
	// (`phase5_landing_full_chain_test.py`, `full_chain_usable_evidence_does_not_skip_the_owed_neutral`)
	// is built on the other reading: the message the bridge sent from the *last eligible* status is
	// still on the wire when the vehicle bounces and settles again, and it is expected to be admitted
	// there so the owed neutral -- and not a refusal -- is what wins that cycle. Under a per-landing
	// floor it is refused as pre-window, `evidence_usable` goes false, and the rollout reports
	// `evidence_invalid` instead of `cleanup_owed`. The plan's own framing agrees: native owns the
	// approach "until first PX4 `landed=true`", and vision is authorized when PX4 reports `landed`
	// again after *this flight's* takeoff -- one window per flight, not one per touchdown.
	if (verdict.landing_eligible && state.eligible_since_us == 0) {
		state.eligible_since_us = now_us;
	}

	// Leaving the eligible phase retires the latch, unconditionally and on the same cycle. Without
	// this, a heading latched during the rollout would survive a go-around, a disarm or the end of
	// the session and be waiting -- still `latched`, still unexpired if the gap was short -- for the
	// next time the vehicle happened to be on the ground. The lease bounds how long a heading may be
	// *used*; this bounds which flight may ever use it.
	//
	// The window's own floor deliberately outlives this: what it measures is when *this flight* first
	// became eligible, and a bounce does not undo that. It is cleared with the rest of the state when
	// the session changes or the vehicle reboots, which is what makes the next flight a new window.
	if (!verdict.landing_eligible) {
		retire(state);
	}

	// A re-read of the message this gate has already processed. `uORB::Subscription::update()` yields
	// one sample per publication, so this should not occur; it is guarded rather than assumed because
	// the lease is renewed from the receive time, and a duplicate carries the *same* receive time.
	// Renewing on it would extend a lease on the strength of a message that granted it once, which is
	// the one thing "a duplicate read must not renew the lease" forbids.
	const bool duplicate = inputs.receive_time_us != 0
			       && inputs.receive_time_us == state.last_receive_time_us;

	if (inputs.evidence_received) {
		verdict.evidence_received = true;

		if (!duplicate) {
			state.last_receive_time_us = inputs.receive_time_us;

			uint8_t refusal = REASON_NONE;

			if (!verdict.landing_eligible) {
				refusal = flight_reason;

			} else if (inputs.receive_time_us != 0
				   && inputs.receive_time_us < state.eligible_since_us) {
				// The message was on the wire before this flight's rollout window opened. Every
				// identity check below would pass it: it names this boot, this flight and this
				// sender, and a bridge that restarted its numbering can present a sequence the
				// flight has not seen. Its arrival time is the one thing that places it, and it
				// places it before the flight was ever eligible -- a frame queued during the takeoff
				// roll, or left in a socket from the flight before, waiting to be the first thing
				// this rollout hears. Admitting it would anchor the lease -- `lease_start_us` *is*
				// the receive stamp -- to an instant before PX4 granted the rollout at all.
				//
				// A zero receive stamp is not this case: it is an absent one, and the timestamp
				// rule below refuses it as such.
				refusal = REASON_PRE_ELIGIBILITY;

			} else if (inputs.protocol_version != kProtocolVersion) {
				refusal = REASON_PROTOCOL_VERSION;

			} else if (inputs.message_boot_nonce == 0 || inputs.message_boot_nonce != inputs.px4_boot_nonce) {
				refusal = REASON_BOOT_NONCE;

			} else if (inputs.flight_session_id == 0 || inputs.flight_session_id != inputs.session_key) {
				refusal = REASON_FLIGHT_SESSION;

			} else if (inputs.sender_session_id == 0) {
				refusal = REASON_SENDER_SESSION;

			} else if (inputs.receive_time_us == 0
				   || inputs.vehicle_heading_timestamp == 0
				   || inputs.vehicle_heading_timestamp > inputs.receive_time_us
				   || inputs.receive_time_us - inputs.vehicle_heading_timestamp > kMaxHeadingSampleAgeUs) {
				// The heading sample is absent, in the future, or older than the bound. Two of those
				// are the same statement: a timestamp ahead of the receive time means the sender's
				// clock and this one are not the same clock, so no age can be inferred from it and
				// freshness cannot be established at all.
				refusal = REASON_HEADING_TIMESTAMP;

			} else if (!std::isfinite(inputs.target_heading_rad_ned)
				   || inputs.target_heading_rad_ned <= -kHeadingLimit_rad
				   || inputs.target_heading_rad_ned > kHeadingLimit_rad) {
				refusal = REASON_HEADING_RANGE;

			} else if (inputs.relative_ttl_us < kMinLeaseTtlUs || inputs.relative_ttl_us > kMaxLeaseTtlUs) {
				// Refused, not clamped. A lease PX4 lengthened to its own preference would be a lease
				// the bridge never declared, and the bridge would have no way to learn that the one it
				// declared is not the one in force.
				refusal = REASON_TTL_RANGE;

			} else if (state.accepted_sender_session_id != 0
				   && inputs.sender_session_id != state.accepted_sender_session_id) {
				// A sender session may change once per flight, and only before anything has been
				// accepted from one. Honouring a change afterwards would reset the sequence floor to
				// whatever the new session's numbering starts at, which is exactly the state a replayed
				// old message needs in order to look new. A bridge that restarts mid-rollout is
				// therefore not re-admitted within that flight; native steering, which the arbiter
				// reports as an ordinary fallback, is the outcome.
				refusal = REASON_SENDER_SESSION;

			} else if (state.accepted_sender_session_id != 0 && inputs.sequence <= state.accepted_sequence) {
				// Strictly increasing, and flight-wide rather than per sender session, so a repeat and a
				// reorder are both refused by the same comparison.
				refusal = REASON_SEQUENCE;
			}

			if (refusal != REASON_NONE) {
				retire(state);
				state.last_reason = refusal;
				state.refusal_count++;
				verdict.acknowledgment = ACK_REFUSED;
				verdict.reason = refusal;

			} else {
				// The lease starts here, on PX4's receive clock, and runs for the duration the sender
				// declared. Never from a time the sender chose: a sender-chosen instant would let a
				// bridge with a wrong clock -- or a hostile one -- hold a heading indefinitely.
				state.latched = true;
				state.valid = true;
				state.session_matches = true;
				state.heading_rad = inputs.target_heading_rad_ned;
				state.lease_start_us = inputs.receive_time_us;
				state.lease_expires_us = inputs.receive_time_us + static_cast<uint64_t>(inputs.relative_ttl_us);
				state.accepted_sender_session_id = inputs.sender_session_id;
				state.accepted_sequence = inputs.sequence;
				state.last_reason = REASON_NONE;
				verdict.acknowledgment = ACK_ACCEPTED;
				verdict.reason = REASON_NONE;
			}

		} else {
			verdict.acknowledgment = ACK_NONE;
			verdict.reason = state.last_reason;
		}

	} else {
		// Nothing arrived. The last decision is still what an operator needs to see, so the reason is
		// reported rather than blanked: "refused for a stale heading sample, and nothing since" is a
		// different operational situation from "nothing has ever arrived".
		verdict.acknowledgment = ACK_NONE;
		verdict.reason = state.last_reason;
	}

	verdict.accepted_sender_session_id = state.accepted_sender_session_id;
	verdict.accepted_sequence = state.accepted_sequence;

	// The lease, evaluated on the same clock it was started on. `now_us < lease_start_us` is a clock
	// that went backwards; it is treated as "not fresh" rather than as a negative age, because an
	// unmeasurable lease is not a live one.
	const bool lease_live = state.latched && state.lease_start_us != 0
				&& now_us >= state.lease_start_us && now_us <= state.lease_expires_us;

	verdict.evidence_fresh = lease_live;
	verdict.evidence_valid = lease_live && state.valid;
	verdict.evidence_session_matches = lease_live && state.session_matches;
	verdict.evidence_heading_rad_ned = lease_live ? state.heading_rad : NAN;

	// The sample the four booleans above are about, and how good it is, as one code.
	//
	// The booleans are the arbiter's contract and they stay exactly as they are; this is the same
	// state reduced to the single question an operator asks first -- is the vision I am steering on
	// live, gone, or was it never taken. It is derived here rather than in the publisher because the
	// distinction between "the bridge never spoke" and "the bridge spoke and was refused" is a
	// property of this latch, not of the message, and a publisher that guessed at it from the four
	// booleans would read a refused message as a silent one.
	//
	// `lease_granted` is deliberately not `lease_live`: a lease that has expired is still the sample
	// the rollout was steering on a moment ago, and reporting it as "no evidence" would erase the
	// expiry from the one place that is supposed to show it.
	const bool lease_granted = state.latched && state.lease_start_us != 0;
	verdict.vision_sample_us = lease_granted ? state.lease_start_us : 0;
	verdict.vision_expires_us = lease_granted ? state.lease_expires_us : 0;
	verdict.vision_quality = lease_live ? QUALITY_LIVE
			       : (lease_granted ? QUALITY_EXPIRED
				  : (state.last_receive_time_us != 0 ? QUALITY_REFUSED : QUALITY_NONE));

	return verdict;
}

} // namespace runwaytakeoff
