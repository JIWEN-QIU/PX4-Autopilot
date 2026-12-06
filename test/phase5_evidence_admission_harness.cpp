/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Host harness for `runwaytakeoff::Phase5Evidence`, the post-landed evidence admission gate.
 *
 * This is the only place the gate's policy is *executed* rather than read. The type is free of PX4
 * headers so that this file can compile it directly against `Phase5Evidence.cpp`, with no uORB, no
 * parameters and no mode manager. Everything the manager does around it -- adapting one topic into
 * `Inputs`, owning a `State`, copying a `Verdict` -- is plumbing this file deliberately does not
 * model, because modelling it here would let the harness pass while that plumbing was wrong.
 * `phase5_evidence_validity_state_test.py` pins the plumbing by source text instead.
 *
 * Output protocol, shared with the other Phase 5 harnesses:
 *   CHECK <name> PASS|FAIL <detail>
 *   VALUE <name> <number>
 *   SUMMARY checks=<n> failures=<n>
 *
 * The scenarios are whole flights rather than isolated inputs wherever the property is about time: a
 * lease is a statement about a window, a sequence floor is a statement about history, and an
 * airborne latch is a statement about a flight. Testing those one input at a time would test the
 * branches and miss the thing the branches are for.
 *
 ****************************************************************************/

#include "Phase5Evidence.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

using runwaytakeoff::Phase5Evidence;

namespace
{

int g_checks = 0;
int g_failures = 0;

// `detail` explains a *failure* and is printed only then, so a passing line never carries a sentence
// describing the thing it just disproved.
void check(const char *name, const bool passed, const std::string &detail = "")
{
	++g_checks;
	std::printf("CHECK %s %s", name, passed ? "PASS" : "FAIL");

	if (!passed) {
		++g_failures;
		std::printf(" %s", detail.c_str());
	}

	std::printf("\n");
}

void value(const char *name, const double number)
{
	std::printf("VALUE %s %.6f\n", name, number);
}

// ---------------------------------------------------------------------------------------------
// A flight, its clock, and the identity every message in it has to carry.
// ---------------------------------------------------------------------------------------------

constexpr uint64_t kBootNonce = 0x0000B00700000000ULL;
constexpr uint64_t kSessionKey = 0x00005E5500000001ULL;
constexpr uint64_t kSenderSession = 0x00005E4D00000001ULL;
constexpr uint32_t kNominalTtlUs = 200'000;

// "Leave this field alone". A plain zero cannot be the sentinel for `sequence`, because zero is a
// sequence number a replay test has to be able to send on purpose.
constexpr uint64_t kAuto = ~static_cast<uint64_t>(0);

struct Flight {
	Phase5Evidence::State state{};
	uint64_t now_us{1'000'000};
	uint64_t boot_nonce{kBootNonce};
	uint64_t session_key{kSessionKey};
	uint64_t next_sequence{1};

	void advance(const uint64_t dt_us)
	{
		now_us += dt_us;
	}
};

struct Evidence {
	bool present{true};
	uint64_t receive_time_us{0};        // 0 means "stamped on arrival, this cycle"
	uint8_t protocol_version{Phase5Evidence::kProtocolVersion};
	uint64_t boot_nonce{kBootNonce};
	uint64_t flight_session{kSessionKey};
	uint64_t sender_session{kSenderSession};
	uint64_t sequence{kAuto};
	uint64_t heading_timestamp{0};      // 0 means "as old as the arrival"
	float heading_rad_ned{0.05f};
	uint32_t ttl_us{kNominalTtlUs};
};

// The flight's own view, with the message left out. `landed` defaults to what the land detector
// reports through the takeoff roll -- true -- because that is the input this type exists to correct
// for, and a harness that started from `landed = false` would never exercise the hazard.
Phase5Evidence::Inputs flightInputs(const Flight &flight, const bool armed = true,
				    const bool landed = true, const bool enabled = true,
				    const bool session_valid = true)
{
	Phase5Evidence::Inputs inputs{};
	inputs.enabled = enabled;
	inputs.armed = armed;
	inputs.landed = landed;
	// The manager refreshes the flag and its stamp together from a land detector that keeps
	// publishing, so on every cycle it evaluates, the stamp is the one that just arrived. Modelling
	// that here keeps a scenario about, say, the lease boundary from silently becoming a scenario
	// about the republish rate. The scenarios that mean to make the estimate stale set it back
	// deliberately.
	inputs.landed_timestamp = flight.now_us;
	inputs.session_valid = session_valid;
	inputs.session_key = flight.session_key;
	inputs.px4_boot_nonce = flight.boot_nonce;
	inputs.evidence_received = false;
	return inputs;
}

// A message arriving now, with everything the caller did not override left valid. Defaults are the
// permissive ones on purpose: a scenario that means to test one rule must not accidentally be
// testing another, and a defaulted field is one the scenario author has not thought about.
// By value: the caller's `Evidence` is a description of what to send, and the resolved sequence and
// stamps belong to this delivery rather than to the description. Every scenario that needs an
// explicit value sets it before the call, so nothing is lost by not writing the fill-in back.
void deliver(Phase5Evidence::Inputs &inputs, Flight &flight, Evidence evidence)
{
	if (evidence.sequence == kAuto) {
		evidence.sequence = flight.next_sequence;
	}

	if (evidence.receive_time_us == 0) {
		evidence.receive_time_us = flight.now_us;
	}

	if (evidence.heading_timestamp == 0) {
		evidence.heading_timestamp = flight.now_us;
	}

	flight.next_sequence = evidence.sequence + 1;

	inputs.evidence_received = evidence.present;
	inputs.receive_time_us = evidence.receive_time_us;
	inputs.protocol_version = evidence.protocol_version;
	inputs.message_boot_nonce = evidence.boot_nonce;
	inputs.flight_session_id = evidence.flight_session;
	inputs.sender_session_id = evidence.sender_session;
	inputs.sequence = evidence.sequence;
	inputs.vehicle_heading_timestamp = evidence.heading_timestamp;
	inputs.target_heading_rad_ned = evidence.heading_rad_ned;
	inputs.relative_ttl_us = evidence.ttl_us;
}

Phase5Evidence::Verdict step(Flight &flight, Evidence evidence)
{
	Phase5Evidence::Inputs inputs = flightInputs(flight);
	deliver(inputs, flight, evidence);
	return Phase5Evidence::evaluate(inputs, flight.now_us, flight.state);
}

// Fly an armed flight through a takeoff and back onto the ground, so the gate is eligible. Leaves
// `flight` landed with an empty state -- the position every rollout scenario starts from.
void flyAndLand(Flight &flight, const uint64_t grounded_us = 600'000)
{
	for (int i = 0; i < 10; ++i) {
		Phase5Evidence::Inputs inputs = flightInputs(flight, true, false);
		inputs.evidence_received = false;
		Phase5Evidence::evaluate(inputs, flight.now_us, flight.state);
		flight.advance(100'000);
	}

	flight.advance(grounded_us);

	Phase5Evidence::Inputs inputs = flightInputs(flight, true, true);
	inputs.evidence_received = false;
	Phase5Evidence::evaluate(inputs, flight.now_us, flight.state);
}

// ---------------------------------------------------------------------------------------------
// The set of reasons the gate actually produced, for the reachability check.
// ---------------------------------------------------------------------------------------------

constexpr int kReasonSlots = 32;

// The number of refusal codes `Phase5LandingEvidenceStatus.msg` declares, excluding `REASON_NONE`.
// The Python suite asserts that message declares exactly this many, so neither side can drift without
// the other noticing.
constexpr int kDeclaredReasons = 15;

bool g_reason_seen[kReasonSlots] = {};

void note(const Phase5Evidence::Verdict &verdict)
{
	if (verdict.reason < kReasonSlots) {
		g_reason_seen[verdict.reason] = true;
	}
}

std::string prefixed(const char *prefix, const char *middle, const char *suffix)
{
	return std::string(prefix) + middle + suffix;
}

// ---------------------------------------------------------------------------------------------

void scenarioTheTakeoffRollIsNeverARolloutWindow()
{
	// The hazard this type exists for. `FixedwingLandDetector` reports `landed` true through the
	// early takeoff phase, so an armed flight that has not left the ground yet looks, to any gate
	// written on `landed`, exactly like one that has come back. Vision evidence is offered on every
	// cycle of that roll and must be refused on every one of them: this is Phase 3's window, and
	// steering to a visual heading here is steering the aircraft toward a heading it is about to
	// leave.
	Flight flight{};
	flight.now_us = 2'000'000;

	int eligible_cycles = 0;
	int usable_cycles = 0;
	int not_airborne_reasons = 0;
	const int cycles = 400;

	for (int i = 0; i < cycles; ++i) {
		const Phase5Evidence::Verdict verdict = step(flight, Evidence{});
		note(verdict);

		if (verdict.landing_eligible) {
			++eligible_cycles;
		}

		if (verdict.evidence_fresh || verdict.evidence_valid || verdict.evidence_session_matches) {
			++usable_cycles;
		}

		if (verdict.reason == Phase5Evidence::REASON_NOT_AIRBORNE_YET) {
			++not_airborne_reasons;
		}

		flight.advance(20'000);
	}

	value("takeoff_roll_cycles", cycles);
	value("takeoff_roll_eligible_cycles", eligible_cycles);
	value("takeoff_roll_usable_cycles", usable_cycles);
	value("takeoff_roll_refusals", flight.state.refusal_count);

	check("takeoff_roll_is_never_eligible", eligible_cycles == 0,
	      "a flight that has not been airborne was offered as a post-landed window");
	check("takeoff_roll_never_yields_usable_evidence", usable_cycles == 0,
	      "evidence reached the arbiter during the takeoff ground roll");
	check("takeoff_roll_is_refused_as_not_airborne_yet", not_airborne_reasons == cycles,
	      "the roll was refused for some reason other than the missing airborne phase");
	check("takeoff_roll_does_not_latch", !flight.state.latched,
	      "the gate latched a heading during the takeoff roll");
	check("every_takeoff_roll_message_is_acknowledged",
	      flight.state.refusal_count == static_cast<uint32_t>(cycles),
	      "a message was neither accepted nor counted as refused");
}

void scenarioLandedAloneIsNotEligible()
{
	// The same statement made without a message: eligibility itself must be false, not merely
	// unusable. If the gate were eligible here, the published handshake would tell the bridge to
	// send, and the bridge's own gate would let it.
	//
	// `reason` is deliberately not consulted here. It reports why the *last arriving message* was
	// refused; with no message it stays `REASON_NONE`, which is the honest answer to "was something
	// refused" and keeps "refused" distinguishable from "nothing has arrived". The condition itself
	// is reported by `state`, and the refusal that names it is checked in the second half below,
	// where a message actually arrives.
	Flight flight{};
	flight.now_us = 3'000'000;

	Phase5Evidence::Inputs quiet = flightInputs(flight, true, true);
	quiet.evidence_received = false;
	const Phase5Evidence::Verdict silent =
		Phase5Evidence::evaluate(quiet, flight.now_us, flight.state);
	note(silent);

	check("landed_before_airborne_is_not_eligible", !silent.landing_eligible);
	check("landed_before_airborne_is_in_the_wait_state",
	      silent.state == Phase5Evidence::STATE_WAIT && silent.acknowledgment == Phase5Evidence::ACK_NONE);
	check("an_empty_gate_reports_no_refusal", silent.reason == Phase5Evidence::REASON_NONE,
	      "a gate nothing has arrived at claimed to have refused something");

	// With a message, the same condition is named: it is the flight, not the message, that is
	// refused, and the operator has to be able to tell those apart.
	{
		Flight offered{};
		offered.now_us = 3'500'000;
		const Phase5Evidence::Verdict verdict = step(offered, Evidence{});
		check("landed_before_airborne_refuses_a_message_by_phase",
		      verdict.reason == Phase5Evidence::REASON_NOT_AIRBORNE_YET
		      && verdict.acknowledgment == Phase5Evidence::ACK_REFUSED,
		      "an offered message was refused for some reason other than the missing airborne phase");
	}
}

void scenarioEligibilityRequiresEveryFlightInput()
{
	// One input at a time, so a gate that dropped any single conjunct is caught by its own check
	// rather than by an aggregate that could be satisfied by four of five.
	struct Case {
		const char *name;
		uint8_t expected_reason;
		bool enabled;
		bool armed;
		bool session_valid;
		uint64_t session_key;
	};

	Flight baseline{};
	baseline.now_us = 4'000'000;
	flyAndLand(baseline);

	const Case cases[] = {
		{"disabled", Phase5Evidence::REASON_DISABLED, false, true, true, kSessionKey},
		{"not_armed", Phase5Evidence::REASON_NOT_ARMED, true, false, true, kSessionKey},
		{"session_invalid", Phase5Evidence::REASON_SESSION_INVALID, true, true, false, kSessionKey},
		{"session_key_zero", Phase5Evidence::REASON_SESSION_INVALID, true, true, true, 0},
	};

	for (const Case &item : cases) {
		Flight flight = baseline;
		Phase5Evidence::Inputs inputs =
			flightInputs(flight, item.armed, true, item.enabled, item.session_valid);
		inputs.session_key = item.session_key;
		deliver(inputs, flight, Evidence{});

		const Phase5Evidence::Verdict verdict =
			Phase5Evidence::evaluate(inputs, flight.now_us, flight.state);
		note(verdict);

		check(prefixed("flight_input_", item.name, "_refuses").c_str(),
		      !verdict.landing_eligible && verdict.reason == item.expected_reason,
		      "the flight gate did not refuse on the expected input");
		check(prefixed("flight_input_", item.name, "_yields_no_evidence").c_str(),
		      !verdict.evidence_fresh && !verdict.evidence_valid,
		      "evidence was usable while the flight gate refused");
	}

	// Not landed, on an otherwise fully eligible flight: the airborne phase has been seen, so this is
	// the go-around case rather than the takeoff case, and it has its own reason.
	{
		Flight flight = baseline;
		Phase5Evidence::Inputs inputs = flightInputs(flight, true, false);
		deliver(inputs, flight, Evidence{});

		const Phase5Evidence::Verdict verdict =
			Phase5Evidence::evaluate(inputs, flight.now_us, flight.state);
		note(verdict);

		check("airborne_again_reports_not_landed",
		      !verdict.landing_eligible && verdict.reason == Phase5Evidence::REASON_NOT_LANDED,
		      "a go-around was refused for a reason other than the aircraft being airborne");
		check("airborne_again_yields_no_evidence", !verdict.evidence_fresh && !verdict.evidence_valid);
	}
}

void scenarioALandedEstimateNobodyIsStillProducingIsNotEligible()
{
	// `landed` is a claim about a *measurement*, and the manager keeps the last sample the land
	// detector handed it. Without that sample's own stamp, a detector that went quiet while the
	// vehicle was down would go on admitting fresh evidence for the rest of the flight: the plan's
	// "receive a fresh landed=true before vision may steer" satisfied by a flag nothing is still
	// producing. The flag is not the fact; the flag plus the age of the sample behind it is.
	Flight flight{};
	flight.now_us = 8'000'000;
	flyAndLand(flight);
	step(flight, Evidence{});
	check("precondition_the_flight_has_been_airborne_and_is_down",
	      flight.state.airborne_seen && flight.state.latched && flight.state.valid,
	      "the scenario did not reach the eligible phase, so it would be testing another rule");

	// The detector stops publishing. The flag the manager last read stays true and its stamp stays
	// where the last real sample left it.
	const uint64_t last_sample_us = flight.now_us;

	{
		Flight stale = flight;
		stale.now_us = last_sample_us + Phase5Evidence::kMaxLandedSampleAgeUs + 1;
		Phase5Evidence::Inputs inputs = flightInputs(stale, true, true);
		inputs.landed_timestamp = last_sample_us;
		inputs.evidence_received = false;
		const Phase5Evidence::Verdict quiet = Phase5Evidence::evaluate(inputs, stale.now_us, stale.state);
		note(quiet);

		check("a_stale_landed_flag_is_not_eligible", !quiet.landing_eligible,
		      "a flag whose sample stopped arriving still opened a post-landed window");
		check("a_stale_landed_flag_retires_the_latch",
		      !quiet.evidence_fresh && !quiet.evidence_valid && !quiet.evidence_session_matches,
		      "the lease survived the loss of the estimate it was admitted against");

		deliver(inputs, stale, Evidence{});
		const Phase5Evidence::Verdict offered = Phase5Evidence::evaluate(inputs, stale.now_us, stale.state);
		note(offered);

		check("a_stale_landed_flag_refuses_a_message_by_name",
		      offered.reason == Phase5Evidence::REASON_LANDED_STALE
		      && offered.acknowledgment == Phase5Evidence::ACK_REFUSED,
		      "the refusal was reported as something other than the missing live estimate");
		check("a_stale_landed_flag_yields_no_usable_evidence",
		      !offered.evidence_fresh && !offered.evidence_valid,
		      "a message was admitted against an estimate that is no longer being produced");
	}

	// The boundary, asserted rather than sampled around: an off-by-one here is a window held open one
	// cycle longer than the estimate can justify. Exactly at the bound the sample is still live.
	{
		Flight edge = flight;
		edge.now_us = last_sample_us + Phase5Evidence::kMaxLandedSampleAgeUs;
		Phase5Evidence::Inputs inputs = flightInputs(edge, true, true);
		inputs.landed_timestamp = last_sample_us;
		inputs.evidence_received = false;
		const Phase5Evidence::Verdict verdict = Phase5Evidence::evaluate(inputs, edge.now_us, edge.state);
		check("a_landed_sample_exactly_at_the_bound_is_still_live", verdict.landing_eligible);
	}

	// A sample with no stamp at all is not a measurement either, and neither is one stamped ahead of
	// the clock reading it: a future stamp means the two clocks are not the same clock, so no age can
	// be inferred from it and the liveness of the estimate cannot be established.
	{
		Flight absent = flight;
		Phase5Evidence::Inputs inputs = flightInputs(absent, true, true);
		inputs.landed_timestamp = 0;
		inputs.evidence_received = false;
		const Phase5Evidence::Verdict verdict = Phase5Evidence::evaluate(inputs, absent.now_us, absent.state);
		note(verdict);
		check("a_landed_flag_with_no_sample_stamp_is_not_eligible", !verdict.landing_eligible);
	}

	{
		Flight ahead = flight;
		Phase5Evidence::Inputs inputs = flightInputs(ahead, true, true);
		inputs.landed_timestamp = ahead.now_us + 1;
		inputs.evidence_received = false;
		const Phase5Evidence::Verdict verdict = Phase5Evidence::evaluate(inputs, ahead.now_us, ahead.state);
		note(verdict);
		check("a_landed_sample_stamped_ahead_of_the_clock_is_not_eligible", !verdict.landing_eligible,
		      "a stamp from an unknown clock was read as a fresh estimate");
	}
}

void scenarioAStaleFalseSampleCannotLatchTheTakeoff()
{
	// The same rule on the other value of the flag, and the one that is easy to miss: the airborne
	// latch is set from `landed=false`, so a `false` sample that is not an observation of *this*
	// flight's departure manufactures the takeoff the rest of the gate then trusts. The manager holds
	// the last `vehicle_land_detected` it was given and carries it across a disarm, so there are two
	// ways for such a sample to arrive -- too old to be a reading of anything, and recent enough to
	// pass the age bound but produced while the flight before was still in the air. Either one turns
	// the first genuine landing, of a flight that was never seen to leave the ground, into an eligible
	// rollout. The value of the flag cannot decide which samples count, and neither can recency alone.
	//
	// Where a rule is shared with the landed=true path, this scenario does not restate it: the helper
	// is one function, so the absent and future stamps are already pinned by
	// `a_landed_flag_with_no_sample_stamp_is_not_eligible` and
	// `a_landed_sample_stamped_ahead_of_the_clock_is_not_eligible` above. What is checked here is what
	// the *latch* adds -- the age of the sample, and whose flight it belongs to.
	//
	// Too old to be a reading of anything. The detector publishes `false` on this flight's own first
	// cycle and then goes quiet, so the flag the manager holds stays false with its stamp frozen where
	// that last real sample left it.
	{
		Flight flight{};
		flight.now_us = 2'000'000;
		Phase5Evidence::Inputs grounded = flightInputs(flight, true, true);
		grounded.evidence_received = false;
		note(Phase5Evidence::evaluate(grounded, flight.now_us, flight.state));

		const uint64_t last_sample_us = flight.now_us;
		flight.advance(Phase5Evidence::kMaxLandedSampleAgeUs + 1);

		Phase5Evidence::Inputs stale = flightInputs(flight, true, false);
		stale.landed_timestamp = last_sample_us;
		stale.evidence_received = false;
		note(Phase5Evidence::evaluate(stale, flight.now_us, flight.state));

		check("a_stale_false_sample_does_not_latch_the_takeoff", !flight.state.airborne_seen,
		      "a `landed=false` sample nobody is still producing latched an airborne phase");

		// What follows is a real landing -- fresh, current, and genuinely reported -- and it is still
		// not this flight's rollout, because nothing ever watched this flight take off. Before the
		// latch was aged this was the whole exploit: one unaged `false` sample made every later
		// landing eligible.
		flight.advance(200'000);
		Phase5Evidence::Inputs down = flightInputs(flight, true, true);
		deliver(down, flight, Evidence{});
		const Phase5Evidence::Verdict offered =
			Phase5Evidence::evaluate(down, flight.now_us, flight.state);
		note(offered);

		check("a_fresh_landed_true_after_a_stale_false_is_not_eligible", !offered.landing_eligible,
		      "a landing opened a rollout for a flight whose takeoff was never observed");
		check("a_fresh_landed_true_after_a_stale_false_refuses_by_phase",
		      offered.reason == Phase5Evidence::REASON_NOT_AIRBORNE_YET
		      && offered.acknowledgment == Phase5Evidence::ACK_REFUSED,
		      "the refusal was reported as something other than the missing airborne phase");
		check("a_fresh_landed_true_after_a_stale_false_yields_no_usable_evidence",
		      !offered.evidence_fresh && !offered.evidence_valid && !offered.evidence_session_matches,
		      "evidence reached the arbiter for a flight that was never seen airborne");
	}

	// Recent, but not this flight's. A fresh stamp says the detector is publishing; it does not say
	// which flight it is publishing for, and the two guards around the latch cannot cover this
	// between them: the session is live, the vehicle is armed, and the sample is well inside the age
	// bound. Only the flight's own start places it.
	{
		Flight flight{};
		flight.now_us = 2'000'000;
		Phase5Evidence::Inputs grounded = flightInputs(flight, true, true);
		grounded.evidence_received = false;
		Phase5Evidence::evaluate(grounded, flight.now_us, flight.state);
		const uint64_t session_start_us = flight.state.session_start_us;

		flight.advance(200'000);
		Phase5Evidence::Inputs inherited = flightInputs(flight, true, false);
		inherited.landed_timestamp = session_start_us - 300'000;  // the flight before, still recent
		inherited.evidence_received = false;
		note(Phase5Evidence::evaluate(inherited, flight.now_us, flight.state));

		check("a_false_sample_from_the_flight_before_does_not_latch_the_takeoff",
		      !flight.state.airborne_seen,
		      "a sample produced before this flight began latched its airborne phase");

		// The boundary is inclusive, asserted at the edge: a sample produced on this flight's own
		// first cycle is this flight's, and an exclusive comparison would refuse the one sample the
		// gate is certain about.
		Flight own{};
		own.now_us = 2'000'000;
		Phase5Evidence::Inputs opening = flightInputs(own, true, true);
		opening.evidence_received = false;
		Phase5Evidence::evaluate(opening, own.now_us, own.state);
		own.advance(200'000);
		Phase5Evidence::Inputs mine = flightInputs(own, true, false);
		mine.landed_timestamp = own.state.session_start_us;
		mine.evidence_received = false;
		Phase5Evidence::evaluate(mine, own.now_us, own.state);
		check("a_false_sample_stamped_at_this_flights_first_instant_still_latches_the_takeoff",
		      own.state.airborne_seen,
		      "the flight's own first sample was treated as belonging to the flight before");
	}

	// A flight start that was never recorded, and the reading it is easy to confuse with: the clock's
	// origin. `session_start_us` is set only beside the session change, so the two cases have to be
	// told apart by whether the reading was *taken* and not by its value -- and the value is the one
	// thing that cannot tell them apart, because both stamps are unsigned and a start of zero makes
	// `landed_timestamp >= session_start_us` true of every sample there could ever be. `State` belongs
	// to the caller, so a session key set without the change ever being observed is a state this type
	// cannot answer the question for; it answers "no" rather than arming the latch on the sample the
	// manager carried in from the flight before.
	{
		Flight unrecorded{};
		unrecorded.now_us = 2'000'000;
		unrecorded.state.session_key = kSessionKey;  // set without the session change being seen
		Phase5Evidence::Inputs carried = flightInputs(unrecorded, true, false);
		carried.evidence_received = false;
		note(Phase5Evidence::evaluate(carried, unrecorded.now_us, unrecorded.state));

		check("a_false_sample_cannot_latch_a_flight_whose_start_was_never_recorded",
		      !unrecorded.state.airborne_seen,
		      "an unrecorded flight start made every sample read as this flight's");

		// The control, and the reason the guard is not simply `session_start_us != 0`: the same zero,
		// this time as a reading that was actually taken. A flight whose session change was observed at
		// the clock's origin still latches on its own live sample, and refusing it would be the blunt
		// rule this pair exists to rule out.
		Flight at_origin{};
		at_origin.now_us = 0;
		Phase5Evidence::Inputs opening = flightInputs(at_origin, true, true);
		opening.evidence_received = false;
		Phase5Evidence::evaluate(opening, at_origin.now_us, at_origin.state);

		at_origin.advance(2'000'000);
		Phase5Evidence::Inputs live = flightInputs(at_origin, true, false);
		live.evidence_received = false;
		note(Phase5Evidence::evaluate(live, at_origin.now_us, at_origin.state));

		check("a_false_sample_still_latches_a_flight_that_began_at_the_clocks_origin",
		      at_origin.state.airborne_seen,
		      "a flight start recorded as the clock's origin was mistaken for no start at all");
	}

	// Asserted at the edge rather than sampled around it: the two readers of the land estimate have to
	// agree on where the sample stops being live, or the gate could latch a takeoff on a sample it
	// would refuse to treat as a landing. The flight is opened a full bound before the sample so that
	// both stamps are inside *this* flight, leaving the age as the only thing under test.
	{
		Flight at_bound{};
		at_bound.now_us = 1'000'000;
		Phase5Evidence::Inputs opening = flightInputs(at_bound, true, true);
		opening.evidence_received = false;
		Phase5Evidence::evaluate(opening, at_bound.now_us, at_bound.state);
		at_bound.advance(2'000'000);

		Phase5Evidence::Inputs inputs = flightInputs(at_bound, true, false);
		inputs.landed_timestamp = at_bound.now_us - Phase5Evidence::kMaxLandedSampleAgeUs;
		inputs.evidence_received = false;
		Phase5Evidence::evaluate(inputs, at_bound.now_us, at_bound.state);
		check("a_false_sample_exactly_at_the_age_bound_still_latches_the_takeoff",
		      at_bound.state.airborne_seen,
		      "the latch refused a sample the landed=true path accepts at the same age");

		Flight past_bound{};
		past_bound.now_us = 1'000'000;
		Phase5Evidence::Inputs opened = flightInputs(past_bound, true, true);
		opened.evidence_received = false;
		Phase5Evidence::evaluate(opened, past_bound.now_us, past_bound.state);
		past_bound.advance(2'000'000);

		Phase5Evidence::Inputs expired = flightInputs(past_bound, true, false);
		expired.landed_timestamp = past_bound.now_us - Phase5Evidence::kMaxLandedSampleAgeUs - 1;
		expired.evidence_received = false;
		Phase5Evidence::evaluate(expired, past_bound.now_us, past_bound.state);
		check("a_false_sample_one_microsecond_past_the_bound_does_not_latch_the_takeoff",
		      !past_bound.state.airborne_seen);
	}

	// The two clauses of "is the land detector still saying this" that no sample above reaches, each
	// pinned in the one window where it is the only thing refusing the sample. Every other sample in
	// this scenario is a real reading of a real clock, so neither clause is exercised by them: the
	// suite would report its full count of passing checks with either one deleted, and the latch would
	// be trusting something that was never measured.
	//
	// The flight is opened at the clock's origin, which is where the ownership rule is at its most
	// permissive -- the start is a *recorded* reading of zero, so every unsigned stamp clears it, and
	// `landedSampleNamesThisFlight` can refuse nothing here. Two hundred microseconds later the age
	// bound is a full second wide and satisfied by both samples. What is left refusing them is the
	// clause under test and nothing else.
	{
		Flight at_origin{};
		at_origin.now_us = 0;
		Phase5Evidence::Inputs opening = flightInputs(at_origin, true, true);
		opening.evidence_received = false;
		Phase5Evidence::evaluate(opening, at_origin.now_us, at_origin.state);
		at_origin.now_us = 500;

		// A stamp of zero is not a reading. `landed_timestamp != 0` is the only clause that refuses
		// it: the age it implies is well inside the bound and the ownership comparison admits it.
		Phase5Evidence::Inputs unreadable = flightInputs(at_origin, true, false);
		unreadable.landed_timestamp = 0;
		unreadable.evidence_received = false;
		note(Phase5Evidence::evaluate(unreadable, at_origin.now_us, at_origin.state));
		check("a_false_sample_with_no_stamp_cannot_latch_the_takeoff",
		      !at_origin.state.airborne_seen,
		      "a `landed=false` carrying no measurement latched an airborne phase");

		// And a stamp past the end of the clock is not one either. `landed_timestamp <= now_us` is
		// the only clause that refuses it: the subtraction below wraps, and the wrapped age lands
		// *inside* the bound, so a reader that had dropped this comparison would find the sample both
		// fresh and this flight's. Unreachable from a real land detector -- `hrt_absolute_time()`
		// cannot approach `UINT64_MAX` -- which is exactly why it is asserted here rather than left
		// for the freshness rule to cover by accident.
		Phase5Evidence::Inputs beyond = flightInputs(at_origin, true, false);
		beyond.landed_timestamp = UINT64_MAX;
		beyond.evidence_received = false;
		note(Phase5Evidence::evaluate(beyond, at_origin.now_us, at_origin.state));
		check("a_false_sample_stamped_beyond_the_clock_cannot_latch_the_takeoff",
		      !at_origin.state.airborne_seen,
		      "a stamp from ahead of the clock was read as a fresh estimate");
	}

	// The positive control. The rules refuse an unreadable or foreign sample, not the value `false`: a
	// flight whose takeoff is observed through its own live sample is still seen to take off, and its
	// landing admitted. Without this the gate could satisfy every check above by never latching at all.
	{
		Flight live{};
		live.now_us = 2'000'000;
		Phase5Evidence::Inputs inputs = flightInputs(live, true, false);  // stamped this cycle
		inputs.evidence_received = false;
		note(Phase5Evidence::evaluate(inputs, live.now_us, live.state));
		check("a_fresh_false_sample_still_latches_the_takeoff", live.state.airborne_seen,
		      "a live `landed=false` sample was refused, so no flight could ever be seen to leave");

		live.advance(600'000);
		const Phase5Evidence::Verdict landed = step(live, Evidence{});
		note(landed);
		check("a_takeoff_seen_through_a_live_sample_is_still_admitted", landed.landing_eligible,
		      "the liveness requirement was widened into a refusal of every takeoff");
	}
}

void scenarioAnHonestRolloutIsAdmitted()
{
	// The positive case, so that a gate which refuses everything fails here.
	Flight flight{};
	flight.now_us = 5'000'000;
	flyAndLand(flight);

	const Phase5Evidence::Verdict first = step(flight, Evidence{});

	check("a_real_landing_is_eligible", first.landing_eligible);
	check("a_real_landing_is_active", first.state == Phase5Evidence::STATE_ACTIVE);
	check("an_honest_message_is_accepted", first.acknowledgment == Phase5Evidence::ACK_ACCEPTED,
	      "a message with every field valid was refused");
	check("an_accepted_heading_reaches_the_arbiter",
	      first.evidence_valid && first.evidence_fresh && first.evidence_session_matches);
	check("the_accepted_heading_is_the_one_that_was_sent",
	      std::fabs(first.evidence_heading_rad_ned - 0.05f) < 1e-6f);
	check("the_accepted_session_is_reported",
	      first.accepted_sender_session_id == kSenderSession && first.accepted_sequence == 1);

	// And it stays usable across the lease, on the clock PX4 stamped, with no further messages.
	int usable_cycles = 0;

	for (int i = 0; i < 10; ++i) {
		flight.advance(kNominalTtlUs / 10);
		Phase5Evidence::Inputs inputs = flightInputs(flight);
		inputs.evidence_received = false;
		const Phase5Evidence::Verdict verdict =
			Phase5Evidence::evaluate(inputs, flight.now_us, flight.state);

		if (verdict.evidence_fresh && verdict.evidence_valid) {
			++usable_cycles;
		}
	}

	value("usable_cycles_inside_the_lease", usable_cycles);
	check("the_lease_stays_live_without_further_messages", usable_cycles == 10,
	      "the lease did not survive the cycles it declared");
}

void scenarioTheLeaseExpiresOnPx4sClock()
{
	Flight flight{};
	flight.now_us = 6'000'000;
	flyAndLand(flight);
	step(flight, Evidence{});

	// Exactly at the declared expiry the lease is still live; one microsecond later it is not. The
	// boundary is asserted rather than sampled around, because an off-by-one here is a heading held
	// for one cycle longer than the bridge declared.
	{
		Flight probe = flight;
		probe.now_us = flight.now_us + kNominalTtlUs;
		Phase5Evidence::Inputs inputs = flightInputs(probe);
		inputs.evidence_received = false;
		const Phase5Evidence::Verdict verdict =
			Phase5Evidence::evaluate(inputs, probe.now_us, probe.state);
		check("the_lease_is_live_on_its_last_microsecond",
		      verdict.evidence_fresh && verdict.evidence_valid);
	}

	{
		Flight probe = flight;
		probe.now_us = flight.now_us + kNominalTtlUs + 1;
		Phase5Evidence::Inputs inputs = flightInputs(probe);
		inputs.evidence_received = false;
		const Phase5Evidence::Verdict verdict =
			Phase5Evidence::evaluate(inputs, probe.now_us, probe.state);
		check("the_lease_is_dead_one_microsecond_later",
		      !verdict.evidence_fresh && !verdict.evidence_valid && !verdict.evidence_session_matches);
		check("an_expired_heading_is_not_reported", std::isnan(verdict.evidence_heading_rad_ned),
		      "an expired lease still reported a heading");
	}

	// A clock that goes backwards is not a live lease. `now_us < lease_start_us` would otherwise be
	// read as an enormous negative age, which a comparison against a bound can treat as fresh.
	{
		Flight probe = flight;
		probe.now_us = flight.state.lease_start_us - 1;
		Phase5Evidence::Inputs inputs = flightInputs(probe);
		inputs.evidence_received = false;
		const Phase5Evidence::Verdict verdict =
			Phase5Evidence::evaluate(inputs, probe.now_us, probe.state);
		check("a_clock_that_went_backwards_is_not_fresh", !verdict.evidence_fresh,
		      "a time before the lease start was treated as a live lease");
	}
}

void scenarioTheLeaseIsAnchoredToTheReceiveStamp()
{
	// The lease is measured from the instant PX4 received the message, never from an instant the
	// sender chose. A sender-chosen anchor would let a bridge with a wrong clock -- or a hostile one
	// -- hold a heading indefinitely. The mode manager fills `receive_time_us` from the receiver's
	// own `hrt_absolute_time()`; this checks the policy that makes that field load-bearing.
	Flight flight{};
	flight.now_us = 7'000'000;
	flyAndLand(flight);

	// A heading sample stamped *after* the message arrived is not a sample this clock can measure.
	// The two clocks are then not the same clock, so no age can be inferred and freshness cannot be
	// established at all.
	{
		Flight probe = flight;
		Evidence forged{};
		forged.receive_time_us = probe.now_us;
		forged.heading_timestamp = probe.now_us + 1;
		const Phase5Evidence::Verdict verdict = step(probe, forged);
		note(verdict);
		check("a_heading_sample_from_the_future_is_refused",
		      verdict.reason == Phase5Evidence::REASON_HEADING_TIMESTAMP
		      && verdict.acknowledgment == Phase5Evidence::ACK_REFUSED,
		      "a heading sample stamped after its own arrival was admitted");
	}

	// And the lease start is the receive stamp, not the caller's `now`: a message that took 30 ms to
	// reach the gate grants a lease that began 30 ms ago, which is the truth about that message.
	//
	// The 30 ms of transit is *inside* the window, which is where a message that reached PX4 can be:
	// the cycle that reads it is later than the instant the receiver stamped it, and both are later
	// than the landing that opened the window. A stamp from before the window is not a slow message,
	// it is a message from another window, and the scenario above refuses it.
	{
		Flight honest{};
		honest.now_us = 8'000'000;
		flyAndLand(honest);
		honest.advance(100'000);  // the window opens at the landing; this cycle reads the message
		Evidence late{};
		late.receive_time_us = honest.now_us - 30'000;
		late.heading_timestamp = late.receive_time_us;
		step(honest, late);

		check("the_lease_starts_at_the_receive_stamp",
		      honest.state.lease_start_us == late.receive_time_us,
		      "the lease was anchored to something other than the message's arrival time");
		check("the_lease_is_not_anchored_to_the_callers_clock",
		      honest.state.lease_start_us != honest.now_us,
		      "the lease start ignored the receive stamp and used the caller's `now`");
		value("lease_start_equals_receive_time",
		      honest.state.lease_start_us == late.receive_time_us ? 1 : 0);
	}
}

void scenarioADuplicateReadDoesNotRenewTheLease()
{
	// `uORB::Subscription::update()` yields one sample per publication, so this should not occur --
	// and it is guarded rather than assumed. The lease is renewed from the receive time, and a
	// duplicate carries the *same* receive time, so a re-read would extend a lease on the strength of
	// a message that granted it once. The harness reproduces the re-read explicitly, because a gate
	// that merely happens never to see one passes every other check here.
	Flight flight{};
	flight.now_us = 9'000'000;
	flyAndLand(flight);
	const uint64_t first_receive = flight.now_us;
	step(flight, Evidence{});

	const uint64_t granted_expiry = flight.state.lease_expires_us;

	// Re-read the same sample, long after the lease it granted has run out.
	Flight later = flight;
	later.now_us = granted_expiry + 500'000;
	Phase5Evidence::Inputs inputs = flightInputs(later);
	Evidence reread{};
	reread.receive_time_us = first_receive;
	reread.heading_timestamp = first_receive;
	reread.sequence = 1;  // the same message, so the same sequence
	deliver(inputs, later, reread);

	const Phase5Evidence::Verdict verdict =
		Phase5Evidence::evaluate(inputs, later.now_us, later.state);

	check("a_duplicate_read_does_not_renew_the_lease",
	      !verdict.evidence_fresh && !verdict.evidence_valid,
	      "re-reading the granting message restarted its lease");
	check("a_duplicate_read_leaves_the_expiry_unchanged", later.state.lease_expires_us == granted_expiry);
	check("a_duplicate_read_is_reported_as_nothing_new",
	      verdict.acknowledgment == Phase5Evidence::ACK_NONE,
	      "a re-read was acknowledged as if it were a fresh decision");
	value("duplicate_read_lease_extension_us",
	      static_cast<double>(later.state.lease_expires_us) - static_cast<double>(granted_expiry));
}

void scenarioReplayAndReorderAreRefused()
{
	Flight flight{};
	flight.now_us = 10'000'000;
	flyAndLand(flight);

	Flight after = flight;
	step(after, Evidence{});  // sequence 1 accepted

	struct Case {
		const char *name;
		uint64_t sequence;
		bool expect_refusal;
	};

	const Case cases[] = {
		{"replayed_sequence_1", 1, true},
		{"reordered_sequence_0", 0, true},
		{"sequence_2_forward", 2, false},
	};

	for (const Case &item : cases) {
		Flight probe = after;
		probe.now_us += 50'000;
		Evidence evidence{};
		evidence.sequence = item.sequence;
		const Phase5Evidence::Verdict verdict = step(probe, evidence);
		note(verdict);

		const bool refused = verdict.acknowledgment == Phase5Evidence::ACK_REFUSED;

		if (item.expect_refusal) {
			check(prefixed("sequence_", item.name, "_is_refused").c_str(), refused,
			      "a replay or reorder was admitted, so the sequence floor is not monotone");
			check(prefixed("sequence_", item.name, "_names_the_sequence").c_str(),
			      verdict.reason == Phase5Evidence::REASON_SEQUENCE,
			      "a replay was refused for a reason that is not the sequence");
		} else {
			check(prefixed("sequence_", item.name, "_is_admitted").c_str(), !refused,
			      "a strictly increasing sequence was refused, so the rollout could never resume");
		}
	}

	// A sender session may change only before anything has been accepted. After an acceptance,
	// honouring a change would reset the sequence floor to whatever the new session's numbering
	// starts at -- exactly the state a replayed old message needs in order to look new.
	{
		Flight probe = after;
		probe.now_us += 50'000;
		Evidence evidence{};
		evidence.sender_session = kSenderSession + 1;
		evidence.sequence = 1;
		const Phase5Evidence::Verdict verdict = step(probe, evidence);
		note(verdict);
		check("a_sender_session_change_after_acceptance_is_refused",
		      verdict.reason == Phase5Evidence::REASON_SENDER_SESSION,
		      "switching sender session re-opened the replay window the sequence floor closes");
	}

	// Before any acceptance, a change of sender session is ordinary: a bridge that restarted before
	// PX4 ever heard from it.
	{
		Flight probe{};
		probe.now_us = 11'000'000;
		flyAndLand(probe);
		Evidence evidence{};
		evidence.sender_session = kSenderSession + 7;
		const Phase5Evidence::Verdict verdict = step(probe, evidence);
		check("a_sender_session_change_before_acceptance_is_admitted",
		      verdict.acknowledgment == Phase5Evidence::ACK_ACCEPTED,
		      "a bridge that restarted before being heard from was locked out of the rollout");
	}
}

void scenarioEveryMessageRuleIsRefused()
{
	// Each field of the message, one at a time, from a flight that is otherwise fully eligible.
	Flight baseline{};
	baseline.now_us = 12'000'000;
	flyAndLand(baseline);

	struct Case {
		const char *name;
		uint8_t expected_reason;
		Evidence evidence;
	};

	std::vector<Case> cases;

	{
		Evidence e{};
		e.protocol_version = static_cast<uint8_t>(Phase5Evidence::kProtocolVersion + 1);
		cases.push_back({"protocol_version", Phase5Evidence::REASON_PROTOCOL_VERSION, e});
	}
	{
		Evidence e{};
		e.boot_nonce = 0;
		cases.push_back({"absent_boot_nonce", Phase5Evidence::REASON_BOOT_NONCE, e});
	}
	{
		Evidence e{};
		e.boot_nonce = kBootNonce + 1;
		cases.push_back({"foreign_boot_nonce", Phase5Evidence::REASON_BOOT_NONCE, e});
	}
	{
		Evidence e{};
		e.flight_session = 0;
		cases.push_back({"absent_flight_session", Phase5Evidence::REASON_FLIGHT_SESSION, e});
	}
	{
		Evidence e{};
		e.flight_session = kSessionKey + 1;
		cases.push_back({"foreign_flight_session", Phase5Evidence::REASON_FLIGHT_SESSION, e});
	}
	{
		Evidence e{};
		e.sender_session = 0;
		cases.push_back({"absent_sender_session", Phase5Evidence::REASON_SENDER_SESSION, e});
	}
	{
		Evidence e{};
		e.heading_timestamp = 1;
		cases.push_back({"heading_sample_too_old", Phase5Evidence::REASON_HEADING_TIMESTAMP, e});
	}
	{
		Evidence e{};
		e.heading_rad_ned = NAN;
		cases.push_back({"nan_heading", Phase5Evidence::REASON_HEADING_RANGE, e});
	}
	{
		Evidence e{};
		e.heading_rad_ned = static_cast<float>(M_PI) + 0.01f;
		cases.push_back({"heading_above_pi", Phase5Evidence::REASON_HEADING_RANGE, e});
	}
	{
		Evidence e{};
		e.heading_rad_ned = -static_cast<float>(M_PI) - 0.01f;
		cases.push_back({"heading_below_minus_pi", Phase5Evidence::REASON_HEADING_RANGE, e});
	}
	{
		Evidence e{};
		e.ttl_us = Phase5Evidence::kMinLeaseTtlUs - 1;
		cases.push_back({"ttl_below_minimum", Phase5Evidence::REASON_TTL_RANGE, e});
	}
	{
		Evidence e{};
		e.ttl_us = Phase5Evidence::kMaxLeaseTtlUs + 1;
		cases.push_back({"ttl_above_maximum", Phase5Evidence::REASON_TTL_RANGE, e});
	}
	{
		Evidence e{};
		e.ttl_us = 0;
		cases.push_back({"ttl_zero", Phase5Evidence::REASON_TTL_RANGE, e});
	}
	{
		// The arrival time is a field of the message like any other, so it gets a row like any other.
		// Both stamps move together: an arrival before the window that claimed a heading sample after
		// it would be refused for the timestamp rule instead, and the row would stop testing the
		// boundary it is here for.
		Evidence e{};
		e.receive_time_us = baseline.now_us - 1'000;
		e.heading_timestamp = e.receive_time_us;
		cases.push_back({"pre_eligibility_arrival", Phase5Evidence::REASON_PRE_ELIGIBILITY, e});
	}

	for (const Case &item : cases) {
		Flight flight = baseline;
		const Phase5Evidence::Verdict verdict = step(flight, item.evidence);
		note(verdict);

		const std::string prefix = prefixed("message_rule_", item.name, "");

		check((prefix + "_is_refused").c_str(),
		      verdict.acknowledgment == Phase5Evidence::ACK_REFUSED
		      && verdict.reason == item.expected_reason,
		      "the message field was not refused for the rule it breaks");
		check((prefix + "_yields_no_heading").c_str(),
		      !verdict.evidence_fresh && !verdict.evidence_valid
		      && std::isnan(verdict.evidence_heading_rad_ned),
		      "a refused message left a heading usable");
	}

	// A refusal must retire the latch rather than leave the previous heading standing: the message
	// that *was* accepted is now known to have come from a sender that is no longer trustworthy.
	{
		Flight flight = baseline;
		step(flight, Evidence{});  // accepted
		check("a_refusal_retires_an_earlier_accepted_heading",
		      flight.state.latched && flight.state.valid && !std::isnan(flight.state.heading_rad));

		flight.now_us += 50'000;
		Evidence bad{};
		bad.heading_rad_ned = static_cast<float>(M_PI) + 1.0f;
		const Phase5Evidence::Verdict verdict = step(flight, bad);
		check("a_refusal_clears_the_latch_entirely",
		      !flight.state.latched && !flight.state.valid && !flight.state.session_matches
		      && std::isnan(flight.state.heading_rad) && flight.state.lease_start_us == 0
		      && flight.state.lease_expires_us == 0,
		      "a refusal left part of the lease standing");
		check("a_refusal_reports_no_evidence", !verdict.evidence_fresh && !verdict.evidence_valid);
	}

	// The refusal must not cost the flight its own history: the airborne latch and the accepted
	// sequence are facts about the flight, and clearing them would let a refused message reset the
	// sequence floor it is being refused against.
	{
		Flight flight = baseline;
		step(flight, Evidence{});
		const uint64_t floor = flight.state.accepted_sequence;
		flight.now_us += 50'000;
		Evidence bad{};
		bad.ttl_us = Phase5Evidence::kMaxLeaseTtlUs + 1;
		step(flight, bad);
		check("a_refusal_does_not_clear_the_airborne_latch", flight.state.airborne_seen,
		      "a refused message cost the flight its eligibility");
		check("a_refusal_does_not_lower_the_sequence_floor", flight.state.accepted_sequence == floor,
		      "a refused message reset the sequence floor it was refused against");
	}
}

void scenarioTheBoundaryValuesAreAdmitted()
{
	// The refusals above are only meaningful if the values on the boundary are admitted: a gate that
	// refused a range by refusing everything would pass every one of them.
	Flight baseline{};
	baseline.now_us = 13'000'000;
	flyAndLand(baseline);

	struct Case {
		const char *name;
		Evidence evidence;
	};

	std::vector<Case> cases;

	{
		Evidence e{};
		e.ttl_us = Phase5Evidence::kMinLeaseTtlUs;
		cases.push_back({"ttl_at_minimum", e});
	}
	{
		Evidence e{};
		e.ttl_us = Phase5Evidence::kMaxLeaseTtlUs;
		cases.push_back({"ttl_at_maximum", e});
	}
	{
		Evidence e{};
		e.heading_rad_ned = Phase5Evidence::kHeadingLimit_rad;
		cases.push_back({"heading_at_plus_pi", e});
	}
	{
		Evidence e{};
		e.heading_rad_ned = -Phase5Evidence::kHeadingLimit_rad + 1e-6f;
		cases.push_back({"heading_near_minus_pi", e});
	}

	for (const Case &item : cases) {
		Flight flight = baseline;
		const Phase5Evidence::Verdict verdict = step(flight, item.evidence);
		check(prefixed("boundary_", item.name, "_is_admitted").c_str(),
		      verdict.acknowledgment == Phase5Evidence::ACK_ACCEPTED && verdict.evidence_valid,
		      "a value on the admitted boundary was refused");
	}

	// The heading *age* boundary: a sample exactly at the bound is admitted, one microsecond older is
	// not. The second is the one that matters -- a target is a function of that sample.
	{
		Flight flight = baseline;
		Evidence e{};
		e.receive_time_us = flight.now_us;
		e.heading_timestamp = flight.now_us - Phase5Evidence::kMaxHeadingSampleAgeUs;
		const Phase5Evidence::Verdict verdict = step(flight, e);
		check("heading_age_at_the_bound_is_admitted",
		      verdict.acknowledgment == Phase5Evidence::ACK_ACCEPTED);

		Flight older = baseline;
		Evidence e2{};
		e2.receive_time_us = older.now_us;
		e2.heading_timestamp = older.now_us - Phase5Evidence::kMaxHeadingSampleAgeUs - 1;
		const Phase5Evidence::Verdict verdict2 = step(older, e2);
		note(verdict2);
		check("heading_age_past_the_bound_is_refused",
		      verdict2.reason == Phase5Evidence::REASON_HEADING_TIMESTAMP);
	}
}

void scenarioLeavingTheWindowRetiresEverything()
{
	// The two ways the eligible window ends without the aircraft leaving the ground again. Both must
	// retire the lease; a session change must also reset the flight history, because the history
	// belongs to the flight that produced it.
	{
		Flight flight{};
		flight.now_us = 14'000'000;
		flyAndLand(flight);
		step(flight, Evidence{});
		check("precondition_a_go_around_has_a_live_lease",
		      flight.state.latched && flight.state.valid);

		flight.advance(50'000);
		Phase5Evidence::Inputs inputs = flightInputs(flight, true, false);  // airborne again
		inputs.evidence_received = false;
		const Phase5Evidence::Verdict verdict =
			Phase5Evidence::evaluate(inputs, flight.now_us, flight.state);
		note(verdict);

		check("a_go_around_retires_the_lease",
		      !flight.state.latched && !flight.state.valid && std::isnan(flight.state.heading_rad),
		      "a heading latched on the ground survived a go-around");
		check("a_go_around_reports_no_evidence", !verdict.evidence_fresh && !verdict.evidence_valid);
		check("a_go_around_keeps_the_airborne_latch", flight.state.airborne_seen,
		      "the flight forgot it had been airborne, so its next landing would not be eligible");
	}

	{
		Flight flight{};
		flight.now_us = 15'000'000;
		flyAndLand(flight);
		step(flight, Evidence{});  // accepted

		// One refusal, so the diagnostic the reset must preserve has something to preserve.
		flight.advance(50'000);
		Evidence bad{};
		bad.ttl_us = Phase5Evidence::kMaxLeaseTtlUs + 1;
		step(flight, bad);

		flight.advance(50'000);
		step(flight, Evidence{});  // accepted again, so the lease is live at the boundary

		check("precondition_a_disarm_has_a_live_lease",
		      flight.state.latched && flight.state.session_key == kSessionKey);
		const uint32_t refusals_before = flight.state.refusal_count;
		check("precondition_the_refusal_count_is_nonzero", refusals_before > 0);

		// Disarm and rearm: a new armed session. Everything about the previous flight must go,
		// including the airborne latch and the sequence floor.
		flight.advance(50'000);
		flight.session_key = kSessionKey + 1;
		Phase5Evidence::Inputs inputs = flightInputs(flight, true, true);
		inputs.evidence_received = false;
		const Phase5Evidence::Verdict verdict =
			Phase5Evidence::evaluate(inputs, flight.now_us, flight.state);
		note(verdict);

		check("a_new_session_retires_the_lease", !flight.state.latched && !flight.state.valid);
		check("a_new_session_clears_the_airborne_latch", !flight.state.airborne_seen,
		      "a new flight inherited the previous flight's airborne phase, so its takeoff roll "
		      "would have been offered as a rollout window");
		check("a_new_session_clears_the_sequence_floor",
		      flight.state.accepted_sender_session_id == 0 && flight.state.accepted_sequence == 0,
		      "a new flight inherited the previous flight's sequence floor");
		check("a_new_session_is_not_eligible",
		      !verdict.landing_eligible && verdict.state == Phase5Evidence::STATE_WAIT,
		      "the new flight was eligible before it had taken off");
		check("a_new_session_keeps_the_refusal_diagnostic",
		      flight.state.refusal_count == refusals_before,
		      "the refusal count is a diagnostic of the gate, not of the flight, and should survive");
	}
}

void scenarioEvidenceQueuedBeforeTheWindowIsRefused()
{
	// A message that was already on the wire when the rollout window opened.
	//
	// Identity does not place a message. A frame sent by a bridge acting on a status from before the
	// landing -- or left in a socket across a go-around -- names this boot, this flight and this
	// sender, carries a sequence the flight has not seen and is well formed in every field the gate
	// reads. What it cannot do is arrive after the window opened, so the window keeps the cycle it
	// opened on and every arrival is measured against it.
	//
	// The lease is the reason this matters rather than being a nicety: `lease_start_us` *is* the
	// receive stamp, so admitting a pre-window message anchors the rollout's steering authority to an
	// instant before PX4 granted the rollout.
	{
		Flight flight{};
		flight.now_us = 18'000'000;
		flyAndLand(flight);

		// The landed sample that opened the window, as the stamp the gate saw it on.
		const uint64_t boundary = flight.now_us;
		check("precondition_the_window_records_when_it_opened",
		      flight.state.eligible_since_us == boundary,
		      "the window did not record the cycle it opened on");

		// The review's reproduction, as a scenario: the landed sample is stamped 1100000 and the
		// message arrived 10 ms before it.
		Evidence queued{};
		queued.receive_time_us = boundary - 10'000;
		queued.heading_timestamp = queued.receive_time_us;
		const Phase5Evidence::Verdict verdict = step(flight, queued);
		note(verdict);

		check("evidence_queued_before_the_window_is_refused",
		      verdict.acknowledgment == Phase5Evidence::ACK_REFUSED
		      && verdict.reason == Phase5Evidence::REASON_PRE_ELIGIBILITY,
		      "a message received before the flight was eligible was admitted");
		check("evidence_queued_before_the_window_yields_no_evidence",
		      !verdict.evidence_fresh && !verdict.evidence_valid
		      && !flight.state.latched && flight.state.lease_start_us == 0
		      && std::isnan(flight.state.heading_rad),
		      "a message from before the window left a heading usable");
		check("evidence_queued_before_the_window_does_not_set_the_sequence_floor",
		      flight.state.accepted_sequence == 0 && flight.state.accepted_sender_session_id == 0,
		      "a refused message advanced the sequence floor");

		// The same message one arrival later is admitted, so what refused it above was its place in
		// time and not anything about the message itself.
		flight.advance(10'000);
		const Phase5Evidence::Verdict honest = step(flight, Evidence{});
		note(honest);
		check("the_same_message_inside_the_window_is_admitted",
		      honest.acknowledgment == Phase5Evidence::ACK_ACCEPTED
		      && honest.evidence_fresh && honest.evidence_valid,
		      "the window refused a message it should have admitted");
	}

	// One window per *flight*, not per touchdown. A rollout that is interrupted -- a bounce, a
	// go-around that returns -- makes the flight ineligible while it is off the ground, and the
	// boundary it opened is not moved by that. This is the reading the end-to-end chain is built on:
	// `full_chain_usable_evidence_does_not_skip_the_owed_neutral` has the bridge's answer to the
	// *last eligible status* still on the wire when the vehicle bounces and settles, and requires it
	// to be admitted there. A per-landing floor refuses it as pre-window, and the cycle then reports
	// `evidence_invalid` where the chain requires `cleanup_owed`.
	//
	// What the floor still refuses is what it was added for: a message that predates the flight's
	// rollout entirely. A bounce is bounded on the other side by the lease -- an interrupted rollout
	// resumes within at most a bounce, and the arbiter's own expiry is what ends it, not this gate.
	{
		Flight flight{};
		flight.now_us = 19'000'000;
		flyAndLand(flight);

		const uint64_t flight_window = flight.now_us;
		step(flight, Evidence{});  // accepted: the sequence floor is now 1
		check("precondition_the_first_window_accepted_a_message",
		      flight.state.latched && flight.state.accepted_sequence == 1);

		flight.advance(100'000);
		Phase5Evidence::Inputs airborne = flightInputs(flight, true, false);  // the bounce
		airborne.evidence_received = false;
		note(Phase5Evidence::evaluate(airborne, flight.now_us, flight.state));
		check("a_bounce_does_not_re_open_the_window",
		      flight.state.eligible_since_us == flight_window,
		      "the bounce moved the window's floor, so the second touchdown became a boundary the "
		      "flight did not open");

		// Down again, still inside the lease's own maximum, so the lease and not this floor is what
		// bounds the message below.
		flight.advance(600'000);
		Phase5Evidence::Inputs down = flightInputs(flight, true, true);
		down.evidence_received = false;
		note(Phase5Evidence::evaluate(down, flight.now_us, flight.state));
		check("the_second_landing_keeps_the_flights_window",
		      flight.state.eligible_since_us == flight_window,
		      "the second touchdown recorded a boundary of its own");

		// Received while the aircraft was off the ground, after this flight's window opened: the
		// case the end-to-end chain requires admitted, and the reason the floor is per flight.
		Evidence queued{};
		queued.receive_time_us = flight_window + 50'000;
		queued.heading_timestamp = queued.receive_time_us;
		queued.sequence = 2;
		queued.ttl_us = Phase5Evidence::kMaxLeaseTtlUs;
		const Phase5Evidence::Verdict verdict = step(flight, queued);
		note(verdict);

		check("a_message_from_this_flights_window_survives_a_bounce",
		      verdict.acknowledgment == Phase5Evidence::ACK_ACCEPTED
		      && verdict.evidence_fresh && verdict.evidence_valid,
		      "a message formed inside this flight's rollout was refused after a bounce");

		// ...and the flight that *ends* is what ends the window. A disarm followed by the next
		// arming is a new flight, and a new flight's rollout is authorized from its own takeoff.
		flight.session_key = kSessionKey + 1;
		flight.advance(1'000'000);
		flyAndLand(flight);
		check("a_new_flight_opens_a_new_window",
		      flight.state.eligible_since_us == flight.now_us
		      && flight.state.eligible_since_us != flight_window,
		      "a flight that began after the previous one ended inherited its window");
	}
}

void scenarioNothingArrivedIsNotSilence()
{
	// A gate that has never heard from the bridge and one that has just refused a message both
	// produce no evidence and both acknowledge nothing; the *reason* is the only field that tells
	// them apart, and an operator needs the difference between a link that is quiet and a link that
	// is talking and being rejected.
	Flight never{};
	never.now_us = 16'000'000;

	Phase5Evidence::Inputs inputs = flightInputs(never, true, false);
	inputs.evidence_received = false;
	const Phase5Evidence::Verdict untouched =
		Phase5Evidence::evaluate(inputs, never.now_us, never.state);
	note(untouched);

	check("a_gate_nothing_has_arrived_at_reports_no_refusal",
	      untouched.acknowledgment == Phase5Evidence::ACK_NONE
	      && untouched.reason == Phase5Evidence::REASON_NONE,
	      "a gate that has never received a message claimed to have refused one");

	Flight flown{};
	flown.now_us = 17'000'000;
	flyAndLand(flown);
	Evidence bad{};
	bad.ttl_us = Phase5Evidence::kMaxLeaseTtlUs + 1;
	step(flown, bad);  // refused; the refusal is recorded as the last reason

	flown.advance(50'000);
	Phase5Evidence::Inputs quiet = flightInputs(flown);
	quiet.evidence_received = false;
	const Phase5Evidence::Verdict after = Phase5Evidence::evaluate(quiet, flown.now_us, flown.state);

	check("a_refusal_is_remembered_while_the_link_is_quiet",
	      after.acknowledgment == Phase5Evidence::ACK_NONE
	      && after.reason == Phase5Evidence::REASON_TTL_RANGE,
	      "\"refused, and nothing since\" became indistinguishable from \"nothing has ever arrived\"");
}

void scenarioEveryDeclaredReasonIsReachable()
{
	// The reason codes are mirrored value-for-value into `Phase5LandingEvidenceStatus.msg`, so a code
	// nothing can produce is a condition the operator is told to look for and can never see. This
	// publishes the set every scenario above actually produced; the Python suite compares it against
	// the codes that message declares, which is the side that knows their names.
	//
	// Bit 0 is `REASON_NONE`, which every accepted or quiet cycle reports and which is not a refusal,
	// so the comparison starts at bit 1. Bits above the highest declared code must never be set: a
	// code outside the declared range is one no operator-facing name exists for.
	int reachable = 0;
	uint32_t observed = 0;

	for (int reason = 1; reason < kReasonSlots; ++reason) {
		if (g_reason_seen[reason]) {
			observed |= (1u << reason);
			++reachable;
		}
	}

	value("reasons_observed_bitmask", static_cast<double>(observed));
	value("declared_reasons", kDeclaredReasons);
	value("reachable_reasons", reachable);

	check("no_reason_outside_the_declared_set_was_produced",
	      (observed >> (kDeclaredReasons + 1)) == 0,
	      "the gate produced a refusal code the status message declares no name for");
	check("some_refusal_code_was_produced", reachable > 0,
	      "no scenario drove the gate to a refusal, so the reachability comparison proves nothing");
}

void scenarioTheConstantsAreSelfConsistent()
{
	value("protocol_version", Phase5Evidence::kProtocolVersion);
	value("min_lease_ttl_us", Phase5Evidence::kMinLeaseTtlUs);
	value("max_lease_ttl_us", Phase5Evidence::kMaxLeaseTtlUs);
	value("max_heading_sample_age_us", Phase5Evidence::kMaxHeadingSampleAgeUs);
	value("max_landed_sample_age_us", Phase5Evidence::kMaxLandedSampleAgeUs);
	value("heading_limit_rad", Phase5Evidence::kHeadingLimit_rad);

	check("the_lease_bounds_are_ordered",
	      Phase5Evidence::kMinLeaseTtlUs < Phase5Evidence::kMaxLeaseTtlUs);
	// A shortest admissible lease granted from a sample already past the age bound would let the
	// lease outlive the evidence it was granted on, which is the staleness the bound exists to catch.
	check("the_heading_age_bound_covers_the_shortest_lease",
	      Phase5Evidence::kMaxHeadingSampleAgeUs >= Phase5Evidence::kMinLeaseTtlUs,
	      "the shortest admissible lease is granted from a heading sample older than the age bound");
	check("the_heading_limit_is_half_turn",
	      std::fabs(Phase5Evidence::kHeadingLimit_rad - static_cast<float>(M_PI)) < 1e-6f,
	      "the closed heading interval is not (-pi, pi]");
	check("the_protocol_version_is_positive", Phase5Evidence::kProtocolVersion != 0);
	// The landed-estimate bound has to cover at least the shortest admissible lease for the same
	// reason the heading bound does: an estimate that ages out mid-lease would retire a heading the
	// bridge was still, by its own declaration, entitled to have in force.
	check("the_landed_age_bound_covers_the_shortest_lease",
	      Phase5Evidence::kMaxLandedSampleAgeUs >= Phase5Evidence::kMinLeaseTtlUs,
	      "the shortest admissible lease outlives the landed estimate it was admitted against");
}

}  // namespace

int main()
{
	scenarioTheTakeoffRollIsNeverARolloutWindow();
	scenarioLandedAloneIsNotEligible();
	scenarioEligibilityRequiresEveryFlightInput();
	scenarioALandedEstimateNobodyIsStillProducingIsNotEligible();
	scenarioAStaleFalseSampleCannotLatchTheTakeoff();
	scenarioAnHonestRolloutIsAdmitted();
	scenarioTheLeaseExpiresOnPx4sClock();
	scenarioTheLeaseIsAnchoredToTheReceiveStamp();
	scenarioADuplicateReadDoesNotRenewTheLease();
	scenarioReplayAndReorderAreRefused();
	scenarioEveryMessageRuleIsRefused();
	scenarioTheBoundaryValuesAreAdmitted();
	scenarioLeavingTheWindowRetiresEverything();
	scenarioEvidenceQueuedBeforeTheWindowIsRefused();
	scenarioNothingArrivedIsNotSilence();
	scenarioEveryDeclaredReasonIsReachable();
	scenarioTheConstantsAreSelfConsistent();

	std::printf("SUMMARY checks=%d failures=%d\n", g_checks, g_failures);
	return g_failures == 0 ? 0 : 1;
}
