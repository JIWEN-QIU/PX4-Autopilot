/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
#pragma once

// Phase 5 post-landed rollout evidence: may PX4 steer on the heading the vision bridge is offering
// for the flight that is on the ground right now?
//
// This is the admission gate that sits in front of the rollout arbiter. The arbiter (`Phase5Rollout`)
// decides *who owns the nose wheel* once evidence is usable; this decides whether any evidence is
// usable at all. They are separate types because they answer separate questions and fail in separate
// ways, and because a single type that did both would have to be read as a whole to answer either.
//
// Three properties are load-bearing, and each is a place where a plausible simplification is unsafe:
//
//   * **The evidence is bound to a flight, not to a boot.** A boot nonce alone says "this is the same
//     power cycle", which is true of the takeoff, the mission and the rollout alike. The binding that
//     matters here is the armed session (`flight_session_id` == the record's `armed_session_id`), so
//     evidence formed for one flight cannot steer the next one's rollout.
//
//   * **Eligibility needs an airborne phase, not just `landed`.** `FixedwingLandDetector` forces
//     `landed` true through the early takeoff phase, so a gate written on `landed` alone would offer
//     the whole takeoff ground roll -- the phase in which Phase 3 owns the wheel and steers it to a
//     heading the aircraft is about to leave -- as a post-landed rollout window. This type therefore
//     requires that the armed session has been observed airborne at least once before `landed` counts
//     for anything. A flight that never took off cannot have landed.
//
//   * **The lease is measured on PX4's clock from PX4's receive time.** The declared TTL is a
//     duration, never an instant, and the instant it is measured from is the receiver's own
//     `hrt_absolute_time()` stamp. A sender-supplied timestamp would let a bridge with a wrong clock
//     -- or a hostile one -- hold a heading indefinitely or expire it instantly. A heading sample
//     whose own timestamp is in the future is likewise refused: a future timestamp means the two
//     clocks are not the same clock and no age can be inferred from it.
//
// Refusals are not clamped into acceptance. An out-of-range TTL, an out-of-range heading and a
// non-monotone sequence all retire the latch rather than being repaired into something usable: a
// lease that PX4 silently lengthened to its own preference would be a lease the bridge did not
// declare, and the bridge would have no way to learn that its declared one was not in force.
//
// The type is deliberately free of PX4 headers, like its neighbours: every rule above is executed on
// the host by `test/phase5_evidence_admission_test.py` rather than only read out of the mode manager
// that drives it. `FixedWingModeManager` adapts one uORB topic to `Inputs`, owns a `State`, and
// publishes the fields of the returned `Verdict`; nothing else decides any of it.

#include <cmath>
#include <cstdint>

namespace runwaytakeoff
{

class Phase5Evidence
{
public:
	// Mirrors `Phase5LandingEvidence.msg`'s `PROTOCOL_VERSION`; the snapshot suite asserts the two are
	// equal, because a mismatch would silently refuse every message a matching bridge sends.
	static constexpr uint8_t kProtocolVersion = 1;

	// The declared lease, bounded on both sides. Below the minimum the heading expires before the
	// next cycle can use it, so the feature would appear dead while the bridge believed it was
	// working; above the maximum a heading from before touchdown could survive the whole rollout.
	//
	// These bounds are this type's own, and deliberately not `GroundAlignment`'s. Phase 3 admits a
	// *queued* pre-takeoff authorization consumed once, so it can afford a 10 ms floor and a 2 s
	// ceiling; a rollout lease is held continuously over a ground roll of a few seconds, where a 2 s
	// ceiling would let one message hold steering authority across most of the window without
	// renewal. The names are spelled differently for the same reason: a grep for one bound must not
	// return two different answers.
	static constexpr uint32_t kMinLeaseTtlUs = 50'000;
	static constexpr uint32_t kMaxLeaseTtlUs = 1'000'000;

	// How far the heading sample the target was derived from may lag the receive time. This is the
	// bridge-side equivalent of the arbiter's own freshness rule: the target is a function of that
	// sample, so a target built on an old heading is a stale command no matter how recently it was
	// sent.
	static constexpr uint64_t kMaxHeadingSampleAgeUs = 1'000'000;

	// How old PX4's own landed estimate may be before the gate stops believing it. `landed` is read
	// from `vehicle_land_detected`, and a subscriber that keeps the last sample it was handed cannot
	// tell "the vehicle is down" from "the land detector stopped talking while the vehicle was down".
	// The two are not the same statement: the whole gate is built on `landed` being a live estimate
	// of this flight, so a frozen one must not keep authorising new evidence. The land detector
	// republishes far faster than this bound; it is set to match the heading-sample bound so one
	// second is the single "this measurement is still being made" threshold in this file.
	static constexpr uint64_t kMaxLandedSampleAgeUs = 1'000'000;

	// The closed heading interval the target has to land in, matching the Phase 3 wire rule. Spelled
	// out rather than taken from `M_PI`, because this file is compiled by the host suites as well as
	// by the firmware and must not depend on a platform's math header exposing the macro.
	static constexpr float kHeadingLimit_rad = 3.14159265358979323846f;

	// Why the gate is where it is. The first block is about the flight, the second about the message
	// that arrived. The code itself is published in `phase5_landing_evidence_status`, so an operator
	// can tell a bridge that is being refused from one that has gone quiet. `REASON_PRE_ELIGIBILITY`
	// sits outside both blocks and is numbered last because it was added last: it is about the
	// *window* a message belongs to, and its value is mirrored into the published message, so
	// renumbering the codes above it to make the grouping tidy would change the wire.
	//
	// Every member below is reachable from `evaluate`, and that is asserted rather than assumed:
	// these codes are mirrored value-for-value into `Phase5LandingEvidenceStatus.msg`, and a member
	// nothing can produce is a condition the operator is told to look for and can never see.
	// `test/phase5_evidence_admission_test.py` drives every scenario and compares the codes it
	// observed against the ones that message declares.
	//
	// There is deliberately no "wrong boot" code here. The record's boot identity is checked by the
	// caller (`Phase5Rollout::Inputs::session_matches`, which the arbiter gates the session on) and
	// the *message's* boot identity is `REASON_BOOT_NONCE`. A third code for the same comparison
	// would be a second answer to a question already answered.
	enum Reason : uint8_t {
		REASON_NONE = 0,
		REASON_DISABLED = 1,             // P5R_EN off
		REASON_NOT_ARMED = 2,
		REASON_SESSION_INVALID = 3,      // the session record does not attest a flight
		REASON_NOT_AIRBORNE_YET = 4,     // armed, but this flight has not been airborne
		REASON_NOT_LANDED = 5,           // airborne or rolling; native steering owns the wheel
		REASON_PROTOCOL_VERSION = 6,
		REASON_BOOT_NONCE = 7,           // the message's own boot identity is absent or foreign
		REASON_FLIGHT_SESSION = 8,       // the message names a different flight
		REASON_SENDER_SESSION = 9,       // absent, or changed after something was accepted
		REASON_SEQUENCE = 10,            // replay or reorder within an accepted sender session
		REASON_HEADING_TIMESTAMP = 11,   // absent, future, or older than the age bound
		REASON_HEADING_RANGE = 12,
		REASON_TTL_RANGE = 13,
		REASON_LANDED_STALE = 14,        // PX4 reports landed, but the estimate it reports is not live
		REASON_PRE_ELIGIBILITY = 15,     // received before this rollout window began
	};

	enum Acknowledgment : uint8_t {
		ACK_NONE = 0,
		ACK_ACCEPTED = 1,
		ACK_REFUSED = 2,
	};

	enum StateId : uint8_t {
		STATE_DISABLED = 0,  // the gate is not running
		STATE_WAIT = 1,      // running, no flight eligible for post-landed evidence
		STATE_ACTIVE = 2,    // this flight has taken off and is down again
	};

	// Admission quality of the visual sample, as one code, for the operator-facing status.
	//
	// The four `evidence_*` booleans on the verdict are what the arbiter consumes and they stay the
	// contract. This is the same latch reduced to the single question an operator asks first, and it
	// is not a restatement of them: `QUALITY_REFUSED` and `QUALITY_NONE` are the same four booleans
	// (all false) and are different operational situations, and only this type can tell them apart.
	//
	// `QUALITY_EXPIRED` is a granted lease that has since run out, and is deliberately not
	// `QUALITY_NONE`: the sample is still the one the rollout was steering on a moment ago, and a
	// reader that saw it collapse to "no evidence" would lose the expiry from the one place that is
	// supposed to show it.
	enum Quality : uint8_t {
		QUALITY_NONE = 0,     // no evidence has been received for this flight at all
		QUALITY_LIVE = 1,     // a lease is granted and still inside its TTL
		QUALITY_EXPIRED = 2,  // a lease was granted and has since expired
		QUALITY_REFUSED = 3,  // evidence arrived and was refused; `reason` names why
	};

	struct Inputs {
		bool enabled{false};       // P5R_EN

		// PX4's own view of the flight. `session_valid` is the record attesting a flight at all;
		// `session_key` is the armed-session identity the evidence has to name; `px4_boot_nonce` is
		// the boot identity the record was captured under.
		bool armed{false};
		bool landed{false};

		// When that `landed` was measured. A bare bool cannot say whether the estimate is still being
		// produced, so the sample's own hrt stamp is carried and checked against `now_us`: a flag that
		// outlives its publisher would otherwise keep admitting evidence for a flight whose land
		// detector has gone quiet. A zero stamp means no sample has ever been read, which is not a
		// landed vehicle either.
		uint64_t landed_timestamp{0};

		bool session_valid{false};
		uint64_t session_key{0};
		uint64_t px4_boot_nonce{0};

		// The message, as the receiver published it. `receive_time_us` is the receiver's own hrt
		// stamp and is the only clock any of this is measured against; `evidence_received` is "a new
		// sample was read this cycle", which is what separates a bridge that stopped from one that is
		// sending and being refused.
		bool evidence_received{false};
		uint64_t receive_time_us{0};
		uint8_t protocol_version{0};
		uint64_t message_boot_nonce{0};
		uint64_t flight_session_id{0};
		uint64_t sender_session_id{0};
		uint64_t sequence{0};
		uint64_t vehicle_heading_timestamp{0};
		float target_heading_rad_ned{NAN};
		uint32_t relative_ttl_us{0};
	};

	// The caller-owned latch, carried across cycles and cleared by whoever wants the rollout
	// forgotten. A session change is detected from `Inputs::session_key` and clears it here, so the
	// caller cannot forget.
	struct State {
		uint64_t session_key{0};

		// The cycle clock reading on the first cycle this flight's session was seen. Set where the
		// session change is detected, so it is the earliest instant this flight can be held
		// responsible for: a landed sample stamped before it was produced for the flight before, and
		// is that flight's statement even when it is still recent enough to pass the age bound. The
		// manager keeps the last `vehicle_land_detected` it read across a disarm, so recency alone
		// cannot separate the two flights.
		uint64_t session_start_us{0};

		// Whether `session_start_us` is a reading that was taken. The two are separate fields because
		// zero is a legal clock reading: a flight whose session change happened to be observed at the
		// clock's origin would otherwise be indistinguishable from a `State` whose session key was set
		// without the change ever being seen, and the reader of `session_start_us` would have to guess
		// which of the two it was holding. Recorded beside the instant, at the one place the change is
		// detected, so it cannot attest a reading that was not made.
		bool session_start_recorded{false};

		// This armed session has been observed airborne. The whole reason the type exists: `landed`
		// is forced true through the takeoff roll, so it is only meaningful once this is set.
		bool airborne_seen{false};

		// When *this flight's* rollout window began, on the cycle clock: the first cycle on which the
		// flight was eligible. It is the floor an arriving message's receive stamp has to clear.
		//
		// A receive stamp is the receiver's own reading of the wire, and a message can be on the wire
		// before the flight is eligible -- sent by a bridge acting on a status from before the
		// landing, or left in a socket buffer from the flight before. Admission on identity alone
		// cannot tell that message from one formed for this rollout: it names the same boot, the same
		// flight and the same sender, and its sequence is new. Only its arrival time places it, so the
		// window's start is kept and compared.
		//
		// One window per flight, not per touchdown: an interrupted rollout is the same rollout, and
		// the full-chain contract admits the message the bridge sent from the last eligible status
		// across a bounce. Cleared with the rest of the state on a session change or a reboot.
		uint64_t eligible_since_us{0};

		// The accepted sender session and the highest sequence accepted within it. A change of
		// sender session restarts the sequence; a repeat or a reorder within one is refused.
		uint64_t accepted_sender_session_id{0};
		uint64_t accepted_sequence{0};

		// The lease. `lease_start_us` is the receive time of the message that granted it, which is
		// why a duplicate read cannot renew it: renewing would need a new receive time, and a
		// re-read is by definition the same one.
		bool latched{false};
		bool valid{false};
		bool session_matches{false};
		float heading_rad{NAN};
		uint64_t lease_start_us{0};
		uint64_t lease_expires_us{0};
		uint64_t last_receive_time_us{0};

		uint8_t last_reason{REASON_NONE};
		// Diagnostic only: how many refusals this session has produced, so a status reader can tell a
		// bridge that is being refused from one that never sent.
		uint32_t refusal_count{0};
	};

	struct Verdict {
		// May post-landed evidence be formed for this flight at all. The handshake published to the
		// bridge carries this, and it is the field the bridge gates on.
		bool landing_eligible{false};

		uint8_t state{STATE_DISABLED};
		uint8_t acknowledgment{ACK_NONE};
		uint8_t reason{REASON_NONE};
		uint64_t accepted_sender_session_id{0};
		uint64_t accepted_sequence{0};

		// What the rollout arbiter consumes. Exactly the four booleans `Phase5Rollout::Inputs`
		// declares, so the arbiter keeps owning the "what does freshness mean" question and this type
		// owns the "is this message admissible" one.
		bool evidence_received{false};
		bool evidence_fresh{false};
		bool evidence_valid{false};
		bool evidence_session_matches{false};
		float evidence_heading_rad_ned{NAN};

		// The visual sample the booleans above are about, reported so the operator-facing status can
		// carry the evidence rather than only a verdict on it.
		//
		// `vision_sample_us` is the receive stamp of the message that granted the lease -- the
		// sample's own instant on the cycle clock, not the cycle it is reported on -- and it survives
		// the lease's expiry, so an operator can tell a rollout that lost its evidence from one that
		// never had any. `vision_expires_us` is the TTL that lease was granted with, so the two
		// together say when the evidence was good until rather than only that it is gone. Both are
		// zero when no lease was ever granted.
		uint8_t vision_quality{QUALITY_NONE};
		uint64_t vision_sample_us{0};
		uint64_t vision_expires_us{0};
	};

	// Evaluate one cycle. `state` carries the latch across cycles and is updated in place.
	static Verdict evaluate(const Inputs &inputs, uint64_t now_us, State &state);

private:
	// The refusal path, so that every branch that retires the latch retires all of it. A refusal that
	// left the heading standing would steer on evidence PX4 had just declined.
	static void retire(State &state);

	// Answers "may post-landed evidence exist for this flight", and the reason when the answer is no.
	// `now_us` is the same clock `evaluate` was handed, so the landed estimate is aged against the
	// cycle it is being used on rather than against the cycle it arrived on.
	static bool flightEligible(const Inputs &inputs, uint64_t now_us, const State &state, uint8_t &reason);

	// Answers "is the land detector still making this claim". `landed` alone is a bit with no
	// authorship; the sample that carries it is what says whether anyone is still producing it.
	// Both readers of the land estimate -- the latch of the airborne phase and the eligibility test
	// that follows it -- ask this one question, so the answer cannot differ between them and let a
	// flight be declared airborne on a sample neither of them would accept as a landing.
	static bool landedEstimateIsLive(const Inputs &inputs, uint64_t now_us);

	// Answers "was this sample produced for the flight being evaluated". Liveness says the detector is
	// still publishing; it does not say *whose* flight it is publishing for, and the manager carries
	// the last sample across a disarm. A sample older than this flight's first observed cycle names
	// the flight before -- and a flight start that was never recorded names no flight at all, so it
	// answers "no" rather than treating an unread instant as the clock's origin.
	static bool landedSampleNamesThisFlight(const Inputs &inputs, const State &state);
};

} // namespace runwaytakeoff
