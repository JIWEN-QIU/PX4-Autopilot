/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
//
// Composition harness for the Phase 5 evidence gate and the Phase 5 rollout arbiter.
//
// `phase5_evidence_admission_harness.cpp` drives the gate alone; `phase5_rollout_snapshot_harness.cpp`
// drives the arbiter alone, with hand-written `Phase5Rollout::Inputs`. Neither exercises the thing that
// decides whether a vision heading ever reaches the wheel: the *seam* between them, where the manager
// copies a gate verdict into the arbiter's evidence fields. The properties that live only on that seam
// are the ones this harness exists for:
//
//   * a release is a state rather than a pulse -- one `wheel_steering_neutral` publish held on the
//     topic until the wheel controller is seen to have read it -- and it costs exactly one reset
//     however many cycles it is held for, when the release is *caused by the gate* rather than by
//     inputs a scenario set false by hand;
//   * a controller that misses the release cycle does not get the cached heading back: the neutral is
//     still on the topic, so the heading cannot be actuating while the hold lasts;
//   * a heading that was never admitted costs no reset at all -- in particular through the takeoff
//     ground roll, where a fully well-formed message arrives every cycle and the gate refuses every
//     one of them;
//   * "the bridge went quiet" and "the bridge is sending and being refused" produce the same wheel
//     behaviour but different operator reasons, which holds only because `evidence_received` crosses
//     the seam separately from `evidence_valid`;
//   * the wheel fields are published on exactly the cycles the arbiter says it owns, and on no others.
//
// The harness mirrors `FixedWingModeManager::update_phase5_rollout`'s field mapping rather than
// inventing its own, and it uses that function's own left-hand-side names (`evidence`, `admission`,
// `verdict`, `rollout_inputs`) so the transcription can be compared against the call site statement by
// statement. `phase5_evidence_validity_state_test.py` holds the manager to that list; a companion test
// there holds this model to the same list, so the two cannot drift apart silently and leave these
// composition tests proving things about a mapping production does not use.
//
// Everything here is a decision about the future of an aircraft on the ground, so the harness reports
// every check it makes (`CHECK <name> PASS|FAIL`) and every quantity a reader would want in order to
// re-derive the conclusion (`VALUE <name> <number>`), and exits nonzero if any check fails.

#include "Phase5Evidence.h"
#include "Phase5Rollout.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <string>
#include <vector>

using namespace runwaytakeoff;

namespace
{

constexpr uint64_t kCycleUs = 20'000;          // the mode manager's nominal cycle

// How far behind the mode manager's own clock the wheel controller is when it is running. The
// controller is a separate thread on its own schedule -- `ScheduleDelayed(20_ms)` at the shortest --
// so its newest heartbeat is always stamped before the instant the caller is deciding at. A lag of
// zero would model a consumer that reads the topic in the same instant it is written, which is the
// assumption a one-cycle reset silently made and the reason the release is now held instead.
constexpr uint64_t kConsumerLagUs = 5'000;

constexpr uint64_t kSessionKey = 0x00005E5500000001ULL;
constexpr uint64_t kOtherSessionKey = 0x00005E5500000002ULL;
constexpr uint64_t kBootNonce = 0x0000B00700000000ULL;
constexpr uint64_t kSenderSession = 0x00005E4D00000001ULL;

constexpr uint32_t kNominalTtlUs = 200'000;    // 200 ms: inside the gate's [50 ms, 1 s]
constexpr uint32_t kOutOfRangeTtlUs = 2'000'000;

constexpr float kHeadingA_rad = 0.35f;
constexpr float kHeadingB_rad = -1.20f;

// The heading the completed alignment handed the takeoff controller before this phase began. It is
// what `fixed_wing_runway_control` carries for the whole ground roll, and it is the value a status
// topic must not offer as the arbiter's.
constexpr float kHandoffHeading_rad = 0.62f;

constexpr uint64_t kAuto = ~static_cast<uint64_t>(0);   // sequence sentinel: assign in order

// How long a nominal lease keeps steering after the message that granted it. The lease is live on
// `now <= lease_expires`, so a 200 ms lease sampled every 20 ms covers the granting cycle plus ten.
constexpr int kCyclesPerLease = static_cast<int>(kNominalTtlUs / kCycleUs);

int g_checks = 0;
int g_failures = 0;

// Every verdict the arbiter produced, so the publish-permission and telemetry-coherence properties can
// be checked over the whole corpus rather than over the cycles each scenario remembered to look at.
std::vector<Phase5Rollout::Verdict> g_verdicts;

void check(const char *name, const bool passed, const std::string &detail = "")
{
	g_checks++;

	if (!passed) {
		g_failures++;
		std::printf("CHECK %s FAIL %s\n", name, detail.c_str());
		std::fflush(stdout);
	}
}

void value(const char *name, const double number)
{
	std::printf("VALUE %s %.6f\n", name, number);
	std::fflush(stdout);
}

bool headingIsNaN(const float heading)
{
	return std::isnan(heading);
}

bool isNeutralReset(const Phase5Rollout::Verdict &verdict)
{
	return verdict.neutral_reset_issued && verdict.wheel_neutral && headingIsNaN(verdict.wheel_heading_rad)
	       && verdict.owner == Phase5Rollout::OWNER_NEUTRAL_RESET;
}

bool isNativeWithNaNAndNoReset(const Phase5Rollout::Verdict &verdict)
{
	return verdict.owner == Phase5Rollout::OWNER_NATIVE && !verdict.vision_authority
	       && !verdict.neutral_reset_issued && headingIsNaN(verdict.wheel_heading_rad);
}

// ---------------------------------------------------------------------------------------------
// The flight, the message, and one composed cycle.

struct Flight {
	uint64_t now_us{1'000'000};
	uint64_t next_sequence{1};

	bool enabled{true};
	bool armed{true};
	bool auto_enabled{true};
	bool landed{true};
	// The stamp the land detector published alongside that flag. The flight is advanced by `advance`,
	// and each advance is also a detector update -- a detector that has gone quiet is a scenario of
	// its own, modelled by back-dating this field rather than by letting the clock run on without it.
	uint64_t landed_timestamp{now_us};
	bool session_valid{true};
	uint64_t session_key{kSessionKey};
	uint64_t boot_nonce{kBootNonce};
	// The boot the landing-session record was captured under. Equal to `boot_nonce` for this boot; a
	// record left over from the previous one is modelled by making them differ.
	uint64_t record_boot_nonce{kBootNonce};

	bool manual_override{false};
	bool speed_valid{true};
	float ground_speed_m_s{0.10f};
	float stop_speed_m_s{Phase5Rollout::kStopSpeedM_s};
	uint64_t stop_dwell_us{Phase5Rollout::kDefaultStopDwellUs};

	// The wheel controller's heartbeat: the stamp of the newest `landing_gear_wheel` publication this
	// flight has seen, which is the manager's evidence that the controller read the topic the reset was
	// published on. `wheel_controller_running` is false for a controller that has stopped -- the
	// scenario the one-cycle reset could not survive, because a stopped consumer cannot read the pulse
	// and the cached heading it should have cleared stays in force.
	bool wheel_controller_running{true};
	uint64_t wheel_heartbeat_us{0};

	Phase5Evidence::State evidence_state{};
	Phase5Rollout::State rollout_state{};

	uint32_t resets_seen{0};   // resets the composed pipeline produced, counted by `step`

	void advance(const uint64_t dt_us)
	{
		now_us += dt_us;
		landed_timestamp = now_us;
	}
};

// What the bridge sends, with the uORB field names the receiver publishes. `sequence == kAuto` is
// assigned in order, and `receive_time_us == 0` is stamped by the receiver, so a caller only sets the
// fields whose value the scenario is actually about.
struct Message {
	bool present{true};
	uint64_t receive_time_us{0};
	uint8_t protocol_version{Phase5Evidence::kProtocolVersion};
	uint64_t px4_boot_nonce{kBootNonce};
	uint64_t flight_session_id{kSessionKey};
	uint64_t sender_session_id{kSenderSession};
	uint64_t sequence{kAuto};
	uint64_t vehicle_heading_timestamp{0};
	float target_ground_heading_rad_ned{kHeadingA_rad};
	uint32_t relative_ttl_us{kNominalTtlUs};
};

Message silence()
{
	Message message{};
	message.present = false;
	return message;
}

// A well-formed message for this instant. The heading sample is as old as the message, so freshness is
// never the accidental subject of a scenario that is about something else.
Message currentMessage(const Flight &flight, const float heading_rad = kHeadingA_rad)
{
	Message message{};
	message.flight_session_id = flight.session_key;
	message.vehicle_heading_timestamp = flight.now_us;
	message.target_ground_heading_rad_ned = heading_rad;
	return message;
}

struct Cycle {
	Phase5Evidence::Verdict evidence;
	Phase5Rollout::Verdict rollout;
};

// One mode-manager cycle, with the gate's verdict copied into the arbiter exactly as
// `update_phase5_rollout` copies it. The names are the call site's names on purpose; see the header.
Cycle step(Flight &flight, const Message &message)
{
	// The arbiter's inputs come first because the gate is given the same flight state from them rather
	// than reading it a second time -- the manager's order, and the reason the two cannot disagree.
	Phase5Rollout::Inputs rollout_inputs{};
	rollout_inputs.enabled = flight.enabled;
	rollout_inputs.armed = flight.armed;
	rollout_inputs.auto_enabled = flight.auto_enabled;
	rollout_inputs.landed = flight.landed;
	rollout_inputs.session_valid = flight.session_valid;
	rollout_inputs.session_matches = flight.session_valid && flight.record_boot_nonce != 0
					 && flight.record_boot_nonce == flight.boot_nonce;
	rollout_inputs.session_key = flight.session_key;
	rollout_inputs.manual_override = flight.manual_override;
	rollout_inputs.speed_valid = flight.speed_valid;
	rollout_inputs.ground_speed_m_s = flight.ground_speed_m_s;
	rollout_inputs.stop_speed_m_s = flight.stop_speed_m_s;
	rollout_inputs.stop_dwell_us = flight.stop_dwell_us;
	// The controller publishes its heartbeat on its own thread; the manager reads the topic, so what
	// crosses the seam is the newest stamp the caller has seen and not a value the flight invents.
	// Stamped from the flight's own clock so that it is always behind the cycle being decided.
	if (flight.wheel_controller_running) {
		flight.wheel_heartbeat_us = flight.now_us - kConsumerLagUs;
	}

	rollout_inputs.wheel_consumer_heartbeat_us = flight.wheel_heartbeat_us;

	Message evidence = message;   // the uORB sample, as the receiver published it
	const bool evidence_arrived = evidence.present;

	Phase5Evidence::Inputs admission{};
	admission.enabled = rollout_inputs.enabled;
	admission.armed = rollout_inputs.armed;
	admission.landed = rollout_inputs.landed;
	admission.landed_timestamp = flight.landed_timestamp;
	admission.session_valid = rollout_inputs.session_valid;
	admission.session_key = rollout_inputs.session_key;
	admission.px4_boot_nonce = flight.boot_nonce;
	admission.evidence_received = evidence.present;

	if (evidence.present) {
		if (evidence.receive_time_us == 0) {
			evidence.receive_time_us = flight.now_us;
		}

		if (evidence.sequence == kAuto) {
			evidence.sequence = flight.next_sequence++;
		}

		admission.receive_time_us = evidence.receive_time_us;
		admission.protocol_version = evidence.protocol_version;
		admission.message_boot_nonce = evidence.px4_boot_nonce;
		admission.flight_session_id = evidence.flight_session_id;
		admission.sender_session_id = evidence.sender_session_id;
		admission.sequence = evidence.sequence;
		admission.vehicle_heading_timestamp = evidence.vehicle_heading_timestamp;
		admission.target_heading_rad_ned = evidence.target_ground_heading_rad_ned;
		admission.relative_ttl_us = evidence.relative_ttl_us;
	}

	const Phase5Evidence::Verdict verdict = Phase5Evidence::evaluate(admission, flight.now_us,
			flight.evidence_state);

	rollout_inputs.evidence_received = evidence_arrived;
	rollout_inputs.evidence_fresh = verdict.evidence_fresh;
	rollout_inputs.evidence_valid = verdict.evidence_valid;
	rollout_inputs.evidence_session_matches = verdict.evidence_session_matches;
	rollout_inputs.evidence_heading_rad_ned = verdict.evidence_heading_rad_ned;

	const Phase5Rollout::Verdict rollout_verdict = Phase5Rollout::evaluate(rollout_inputs, flight.now_us,
			flight.rollout_state);

	if (rollout_verdict.neutral_reset_issued) {
		flight.resets_seen++;
	}

	g_verdicts.push_back(rollout_verdict);

	return Cycle{verdict, rollout_verdict};
}

// The first cycle that is no longer carrying a release's hold.
//
// A release is a state, not a pulse: it is published every cycle until the wheel controller is seen to
// have read it, so a scenario whose subject is what happens *after* the wheel is free has to say so
// rather than assume the next cycle is the one. The message is kept live across the hold -- a
// scenario testing "and then a fresh valid message takes the wheel back" must not accidentally be
// testing the lease instead -- and a silent sample stays silent.
Cycle stepPastTheHold(Flight &flight, const Message &message, const int limit = 16)
{
	Message sample = message;
	Cycle cycle = step(flight, sample);

	for (int i = 0; i < limit && cycle.rollout.reset_pending; ++i) {
		flight.advance(kCycleUs);

		if (sample.present) {
			sample.vehicle_heading_timestamp = flight.now_us;
		}

		cycle = step(flight, sample);
	}

	return cycle;
}

// What `fixed_wing_runway_control` carried on one cycle, and who wrote it.
//
// The topic has exactly one publisher per cycle, and the four publishers differ in whether the
// arbiter's verdict is what they write: the takeoff controllers publish wheel fields of their own and
// never read the verdict, the landing controllers apply it into their own frame, and the rollout
// publisher writes it only when its gate allows. Modelled here because the host suite has no mode
// manager to dispatch through, and the whole point of the model is the difference the four make to
// what the topic says.
struct WheelTopic {
	bool published{false};
	bool from_arbiter{false};   // the frame on the topic is the verdict's content
	float heading_rad{NAN};     // the heading a reader of the topic would find in force
	const char *writer{"none"};
};

WheelTopic publishWheelTopic(const Phase5Rollout::Verdict &verdict, const Phase5Rollout::WheelPublisher publisher)
{
	WheelTopic topic{};

	switch (publisher) {
	case Phase5Rollout::PUBLISHER_NONE:
		// The rollout publisher: it writes iff its gate allows, and what it writes is the verdict.
		topic.published = Phase5Rollout::wheelPublishAllowed(verdict, publisher);
		topic.from_arbiter = topic.published;
		topic.heading_rad = topic.published ? verdict.wheel_heading_rad : NAN;
		topic.writer = "rollout";
		break;

	case Phase5Rollout::PUBLISHER_TAKEOFF:
		// The takeoff controller, holding the heading the completed alignment handed it. It never
		// consults the verdict, so this stays true for the whole ground roll -- including while the
		// land detector is *forcing* `landed` true and the verdict is willing to steer.
		topic.published = true;
		topic.from_arbiter = false;
		topic.heading_rad = kHandoffHeading_rad;
		topic.writer = "takeoff";
		break;

	case Phase5Rollout::PUBLISHER_LANDING:
		// The stock landing publish, with the verdict applied on top of it when the verdict is
		// authoritative. This is the one cycle the arbiter owns without being allowed to publish:
		// adding its own frame here would be a second writer.
		topic.published = true;
		topic.from_arbiter = Phase5Rollout::arbiterOwnsWheelContent(verdict, publisher);
		topic.heading_rad = topic.from_arbiter ? verdict.wheel_heading_rad : NAN;
		topic.writer = "landing";
		break;

	case Phase5Rollout::PUBLISHER_ELSEWHERE:
		// A mode with no publisher: no frame reaches the controller on this cycle at all.
		break;
	}

	return topic;
}

// The ownership fields of `phase5_rollout_status`, exactly as `publish_phase5_rollout_status` computes
// them: the arbiter's content as qualified by the cycle's publisher, with the three wheel fields
// cleared when the arbiter published nothing.
struct RolloutStatus {
	bool authoritative{false};
	bool wheel_enabled{false};
	bool wheel_neutral{false};
	float wheel_heading_rad{NAN};
};

RolloutStatus statusOf(const Phase5Rollout::Verdict &verdict, const Phase5Rollout::WheelPublisher publisher)
{
	RolloutStatus status{};
	status.authoritative = Phase5Rollout::arbiterOwnsWheelContent(verdict, publisher);
	status.wheel_enabled = verdict.wheel_enabled;
	status.wheel_neutral = verdict.wheel_neutral;
	status.wheel_heading_rad = verdict.wheel_heading_rad;

	if (!status.authoritative) {
		status.wheel_enabled = false;
		status.wheel_neutral = false;
		status.wheel_heading_rad = NAN;
	}

	return status;
}

// A takeoff and a landing under the arbiter's own session, so that a scenario about the post-landed
// window starts from a flight that is actually allowed to have one. The ground roll accelerates past
// the stop speed, which is what makes the takeoff roll a roll rather than a stop.
void flyAndLand(Flight &flight)
{
	flight.landed = true;

	for (int i = 0; i < 50; ++i) {
		flight.ground_speed_m_s = 0.05f * static_cast<float>(i + 1);
		step(flight, currentMessage(flight));
		flight.advance(kCycleUs);
	}

	flight.landed = false;

	for (int i = 0; i < 10; ++i) {
		step(flight, silence());
		flight.advance(kCycleUs);
	}

	flight.landed = true;
	flight.ground_speed_m_s = 1.0f;
}

// ---------------------------------------------------------------------------------------------
// Scenarios

// A well-formed message every cycle through the whole takeoff ground roll. `FixedwingLandDetector`
// forces `landed` true here, so this is the phase in which a gate written on `landed` alone would hand
// Phase 3's own window to Phase 5 -- and every cycle of it is fully valid at the wire level.
void scenarioTheTakeoffRollIsNeverARolloutWindow()
{
	Flight flight{};
	flight.landed = true;

	const int cycles = 400;
	int vision_cycles = 0;
	int resets = 0;
	int alarms = 0;
	int refusals = 0;
	int not_airborne_refusals = 0;
	int publish_allowed = 0;
	int native_cycles = 0;

	for (int i = 0; i < cycles; ++i) {
		flight.ground_speed_m_s = 0.02f * static_cast<float>(i);

		const Cycle cycle = step(flight, currentMessage(flight));

		vision_cycles += cycle.rollout.vision_authority ? 1 : 0;
		resets += cycle.rollout.neutral_reset_issued ? 1 : 0;
		alarms += cycle.rollout.alarm ? 1 : 0;
		native_cycles += isNativeWithNaNAndNoReset(cycle.rollout) ? 1 : 0;
		refusals += cycle.evidence.acknowledgment == Phase5Evidence::ACK_REFUSED ? 1 : 0;
		not_airborne_refusals += cycle.evidence.reason == Phase5Evidence::REASON_NOT_AIRBORNE_YET ? 1 : 0;
		publish_allowed += Phase5Rollout::wheelPublishAllowed(
					   cycle.rollout, Phase5Rollout::PUBLISHER_NONE) ? 1 : 0;

		flight.advance(kCycleUs);
	}

	value("takeoff_roll_cycles", cycles);
	value("takeoff_roll_messages_offered", cycles);
	value("takeoff_roll_refusals", refusals);
	value("takeoff_roll_not_airborne_refusals", not_airborne_refusals);
	value("takeoff_roll_vision_cycles", vision_cycles);
	value("takeoff_roll_resets", resets);
	value("takeoff_roll_alarms", alarms);
	value("takeoff_roll_publish_allowed_cycles", publish_allowed);

	check("takeoff_roll_is_not_a_rollout_window",
	      vision_cycles == 0 && native_cycles == cycles && alarms == 0,
	      "a message that is valid at the wire level must not reach the wheel before this flight has "
	      "been airborne");
	check("takeoff_roll_costs_no_reset", resets == 0 && flight.rollout_state.reset_cycles == 0,
	      "a heading that was never actuated has no cache to clear");
	check("takeoff_roll_refuses_every_message_by_name",
	      refusals == cycles && not_airborne_refusals == cycles,
	      "the operator has to be able to tell this from a bridge that went quiet");
	check("takeoff_roll_is_publish_eligible_but_never_vision",
	      publish_allowed == cycles,
	      "the arbiter owns the post-landing window here; what keeps the takeoff roll safe is the "
	      "takeoff controller having published, which `wheelPublishAllowed` reports separately");
	check("takeoff_roll_leaves_the_airborne_latch_unset", !flight.evidence_state.airborne_seen);
}

// The same roll, seen from the two topics an operator reads: the wheel topic, which the takeoff
// controller is writing, and the status topic, which reports who wrote it. The verdict is willing to
// steer on every cycle of the roll -- the land detector forces `landed` true -- so a status that
// copied the verdict would report the arbiter as the owner of a frame it never wrote, and offer a
// heading the wheel controller was not handed. The ownership has to be derived from the cycle's
// publisher for these two to agree, which is the property this scenario measures cycle by cycle.
void scenarioTheTakeoffGroundRollsStatusMatchesItsTopic()
{
	Flight flight{};
	flight.landed = true;

	const int cycles = 400;
	int verdict_authoritative = 0;
	int topic_from_arbiter = 0;
	int status_claimed_ownership = 0;
	int status_offered_a_heading = 0;
	int status_and_topic_disagreed = 0;

	for (int i = 0; i < cycles; ++i) {
		flight.ground_speed_m_s = 0.02f * static_cast<float>(i);

		const Cycle cycle = step(flight, currentMessage(flight));
		const WheelTopic topic = publishWheelTopic(cycle.rollout, Phase5Rollout::PUBLISHER_TAKEOFF);
		const RolloutStatus status = statusOf(cycle.rollout, Phase5Rollout::PUBLISHER_TAKEOFF);

		verdict_authoritative += cycle.rollout.authoritative ? 1 : 0;
		topic_from_arbiter += topic.from_arbiter ? 1 : 0;
		status_claimed_ownership += status.authoritative ? 1 : 0;
		status_offered_a_heading += std::isfinite(status.wheel_heading_rad) ? 1 : 0;
		status_and_topic_disagreed += status.authoritative != topic.from_arbiter ? 1 : 0;

		flight.advance(kCycleUs);
	}

	value("takeoff_roll_verdict_authoritative_cycles", verdict_authoritative);
	value("takeoff_roll_topic_frames_written_by_the_takeoff_controller", cycles - topic_from_arbiter);
	value("takeoff_roll_status_claimed_ownership_cycles", status_claimed_ownership);

	check("takeoff_roll_verdict_is_authoritative_though_the_topic_is_not_its_own",
	      verdict_authoritative == cycles && topic_from_arbiter == 0,
	      "the roll is only interesting as a divergence if the verdict does claim the window while "
	      "another controller is writing the frame");
	check("takeoff_roll_status_does_not_claim_the_wheel",
	      status_claimed_ownership == 0 && status_and_topic_disagreed == 0,
	      "the status reported the takeoff controller's frame as the arbiter's, so the ownership an "
	      "operator reads is not the ownership the wheel was under");
	check("takeoff_roll_published_wheel_content_is_the_takeoff_controllers",
	      status_offered_a_heading == 0,
	      "no heading is in force from the arbiter on this roll, so none may be offered: the heading "
	      "on the topic is the completed alignment's, and the status must not present it as its own");
}

// The honest case: airborne, down again, and a bridge that keeps re-declaring a lease. Vision owns the
// wheel for as long as it does, and the rollout costs no reset cycle because nothing was released.
void scenarioAnHonestRolloutIsAdmitted()
{
	Flight flight{};
	flyAndLand(flight);

	int vision_cycles = 0;
	int resets = 0;
	int heading_matches = 0;

	for (int i = 0; i < kCyclesPerLease * 2; ++i) {
		const Cycle cycle = step(flight, currentMessage(flight, kHeadingA_rad));

		vision_cycles += cycle.rollout.vision_authority ? 1 : 0;
		resets += cycle.rollout.neutral_reset_issued ? 1 : 0;

		if (cycle.rollout.wheel_heading_rad == kHeadingA_rad && cycle.rollout.wheel_enabled
		    && !cycle.rollout.wheel_neutral) {
			heading_matches++;
		}

		flight.advance(kCycleUs);
	}

	value("admitted_rollout_cycles", kCyclesPerLease * 2);
	value("admitted_rollout_vision_cycles", vision_cycles);
	value("admitted_rollout_heading_cycles", heading_matches);
	value("admitted_rollout_resets", resets);

	check("an_honest_rollout_is_admitted",
	      vision_cycles == kCyclesPerLease * 2 && heading_matches == kCyclesPerLease * 2
	      && resets == 0 && flight.rollout_state.reset_cycles == 0,
	      "fresh valid post-landed evidence has to reach the wheel, and holding it must cost nothing");
	check("an_admitted_heading_is_the_one_the_bridge_sent",
	      flight.rollout_state.latched_vision && flight.evidence_state.valid);
}

// The lease is the whole reason a rollout can be steered without a message every cycle. It has to hold
// for exactly as long as it declared, and then cost exactly one reset -- not zero, which would leave
// the cached heading actuating, and not one per cycle, which would hold the wheel neutral forever.
void scenarioTheLeaseBoundsTheRelease()
{
	Flight flight{};
	flyAndLand(flight);

	const Cycle granting = step(flight, currentMessage(flight, kHeadingA_rad));
	check("the_granting_cycle_actuates_vision",
	      granting.rollout.vision_authority && !granting.rollout.neutral_reset_issued
	      && granting.rollout.wheel_heading_rad == kHeadingA_rad,
	      "the message that starts the lease is the cycle vision takes the wheel");

	int vision_after_last_message = 0;
	int resets = 0;
	int release_cycle = -1;
	int later_alarms = 0;
	int later_vision = 0;
	int later_resets = 0;
	bool later_reason_stable = true;
	// Cycles the release is held on the topic *after* the one it was published on. A release that is
	// not read on its own cycle is not read at all under the old one-cycle rule, which is the whole
	// reason the hold exists; the count is what pins that the hold is not vacuous here.
	int held_neutral_cycles = 0;
	int vision_during_the_hold = 0;

	const int cycles = 200;

	for (int i = 1; i <= cycles; ++i) {
		flight.advance(kCycleUs);
		const Cycle cycle = step(flight, silence());

		if (cycle.rollout.neutral_reset_issued) {
			resets++;
			release_cycle = i;
		} else if (cycle.rollout.reset_pending) {
			held_neutral_cycles++;
			vision_during_the_hold += cycle.rollout.vision_authority ? 1 : 0;
		}

		if (i <= kCyclesPerLease) {
			vision_after_last_message += cycle.rollout.vision_authority ? 1 : 0;
		}

		if (i > kCyclesPerLease + 1) {
			later_alarms += cycle.rollout.alarm ? 1 : 0;
			later_vision += cycle.rollout.vision_authority ? 1 : 0;
			later_resets += cycle.rollout.neutral_reset_issued ? 1 : 0;
			later_reason_stable = later_reason_stable
					      && cycle.rollout.reason == Phase5Rollout::REASON_EVIDENCE_EXPIRED;
		}
	}

	value("quiet_cycles_after_last_message", cycles);
	value("quiet_vision_cycles_inside_the_lease", vision_after_last_message);
	value("quiet_resets_total", resets);
	value("quiet_release_cycle", release_cycle);
	value("quiet_vision_cycles_after_the_release", later_vision);
	value("quiet_resets_after_the_release", later_resets);
	value("quiet_alarm_cycles_after_the_release", later_alarms);
	value("quiet_hold_cycles", held_neutral_cycles);
	value("quiet_vision_cycles_during_the_hold", vision_during_the_hold);

	check("the_lease_holds_steering_for_exactly_its_declared_duration",
	      vision_after_last_message == kCyclesPerLease,
	      "a lease that lapsed early would drop a heading the bridge still believes it holds");
	check("the_release_costs_exactly_one_reset",
	      resets == 1 && release_cycle == kCyclesPerLease + 1,
	      "zero resets leaves the cached heading actuating; more than one holds the wheel neutral");
	check("the_release_is_held_until_the_controller_is_seen_to_read_it",
	      held_neutral_cycles >= 1 && vision_during_the_hold == 0,
	      "a release published for a single cycle is a release the controller can miss: the cached "
	      "heading would then survive into the native NAN publish, which preserves it");
	check("the_released_wheel_is_native_and_never_neutral_again",
	      later_vision == 0 && later_resets == 0 && flight.rollout_state.reset_cycles == 1,
	      "re-arming the reset every cycle would hold the wheel neutral for the whole rollout");
	check("a_quiet_release_is_reported_as_an_expiry",
	      later_reason_stable && later_alarms == cycles - kCyclesPerLease - 1,
	      "the operator is told the evidence expired, for as long as the loss lasts");
}

// The read the release has to survive, stated as the failure rather than as the rule.
//
// `fixed_wing_runway_control` is a latest-value topic: the wheel controller reads whatever sample is
// current when its own thread next runs, which is not the cycle the mode manager published on. A
// release published for a single cycle is therefore a release the controller can miss entirely -- and
// missing it is not a harmless loss of one cycle, because the next cycle publishes
// `wheel_steering_heading_rad = NAN`, which *preserves* the cached setpoint instead of clearing it.
// The stale visual heading then keeps actuating, and the integrator that went with it is never reset.
//
// So this scenario stops the consumer before the lease lapses and leaves it stopped. The wheel has to
// stay neutral for as long as the hold lasts, and no heading may actuate on any cycle of it, because
// the neutral on the topic is the only thing standing between the cache and the wheel.
//
// "As long as the hold lasts" is a bounded claim, and deliberately so: the release is allowed
// `Phase5Rollout::kMaxNeutralFrames` actual neutral frames, and a consumer that never comes back
// spends all of them. The scenario therefore runs inside the bound, where the rule is that the wheel
// is never handed back; what happens at the bound is its own scenario, below, because it is a
// different outcome -- the arbiter stops sending and latches a fault -- and not more of this one.
void scenarioAControllerThatMissesTheReleaseNeverGetsTheHeadingBack()
{
	Flight flight{};
	flyAndLand(flight);

	step(flight, currentMessage(flight, kHeadingA_rad));

	// The controller's own thread stops before the lease lapses. It publishes no further heartbeat, so
	// nothing it did not read can end the hold -- this is the missed cycle, made permanent.
	flight.wheel_controller_running = false;

	int neutral_cycles = 0;
	int finite_heading_cycles = 0;
	int vision_cycles = 0;
	int resets = 0;
	int released_at = -1;
	const int cycles = static_cast<int>(Phase5Rollout::kMaxNeutralFrames) / 2;

	for (int i = 0; i < cycles; ++i) {
		flight.advance(kCycleUs);
		const Cycle cycle = step(flight, silence());

		if (cycle.rollout.neutral_reset_issued) {
			resets++;
			released_at = i;
		}

		// Counted from the release on, which is what the claim is about. The lease legitimately
		// actuated the heading for the cycles before it -- that is the lease doing its job.
		if (released_at >= 0) {
			neutral_cycles += cycle.rollout.wheel_neutral ? 1 : 0;
			finite_heading_cycles += std::isfinite(cycle.rollout.wheel_heading_rad) ? 1 : 0;
			vision_cycles += cycle.rollout.vision_authority ? 1 : 0;
		}
	}

	const int cycles_after_the_release = cycles - released_at;

	value("missed_read_cycles", cycles);
	value("missed_read_release_cycle", released_at);
	value("missed_read_cycles_after_the_release", cycles_after_the_release);
	value("missed_read_neutral_cycles", neutral_cycles);
	value("missed_read_finite_heading_cycles", finite_heading_cycles);
	value("missed_read_vision_cycles", vision_cycles);
	value("missed_read_resets", resets);

	check("a_controller_that_missed_the_release_is_never_handed_a_heading",
	      cycles_after_the_release > 0 && finite_heading_cycles == 0 && vision_cycles == 0,
	      "the heading the release was clearing is still cached in a controller that never read the "
	      "clear, so handing it anything but the neutral leaves the stale heading actuating");
	check("the_wheel_stays_neutral_while_the_controller_is_not_reading",
	      neutral_cycles == cycles_after_the_release,
	      "the old release published the neutral once and then went native; a controller that missed "
	      "that cycle kept the cached heading through the NAN publish that followed");
	check("a_controller_that_stopped_costs_one_reset_and_no_more",
	      resets == 1 && flight.rollout_state.reset_cycles == 1,
	      "holding the release must not re-arm it: the reset is spent once and the hold is what "
	      "lasts, not a reset per cycle");

	// The hold ends on evidence and on nothing else: not on a timer, and not on the fresh valid
	// message that arrives first. This cycle is the one the old rule spent on its NAN publish.
	flight.wheel_controller_running = true;
	const Cycle resumed = stepPastTheHold(flight, silence());

	value("missed_read_resumed_native", isNativeWithNaNAndNoReset(resumed.rollout) ? 1 : 0);

	check("the_hold_ends_when_the_controller_reads_again",
	      isNativeWithNaNAndNoReset(resumed.rollout) && !flight.rollout_state.reset_pending,
	      "the release has to end on the controller's read, and on nothing else -- a hold that never "
	      "ended would leave the vehicle with no rollout steering at all");
	check("the_hold_costs_no_second_reset",
	      flight.rollout_state.reset_cycles == 1,
	      "ending the hold is not a release: a reset here would re-clear a wheel that is already "
	      "clear and start the hold over");
}

// The bound the scenario above stops short of, and the reason it is a scenario of its own: passing it
// does not produce more of the same behaviour, it produces a different terminal state. A release the
// controller never reads is not held forever -- it costs at most `kMaxNeutralFrames` actual neutral
// frames, and once they are gone with the cache still unproven the arbiter stops sending, latches the
// fault, and refuses the visual authority that would otherwise write a second heading on top of the
// one it could not clear. Held open instead, the neutral would be sent on evidence that has already
// failed; dropped quietly, the cached heading would go on actuating with nothing said.
void scenarioTheSendBoundEndsAReleaseNothingReads()
{
	Flight flight{};
	flyAndLand(flight);

	step(flight, currentMessage(flight, kHeadingA_rad));

	flight.wheel_controller_running = false;

	int neutral_frames = 0;
	int bounded_at = -1;
	int finite_heading_cycles = 0;
	int vision_cycles = 0;

	for (int i = 0; i < 2 * static_cast<int>(Phase5Rollout::kMaxNeutralFrames); ++i) {
		flight.advance(kCycleUs);
		const Cycle cycle = step(flight, silence());

		if (cycle.rollout.cleanup_fault) {
			if (bounded_at < 0) {
				bounded_at = i;
			}

			// Counted from the fault on: the claim is that the fault is a refusal, so what matters is
			// what the arbiter does after it, not what the hold did before it.
			finite_heading_cycles += std::isfinite(cycle.rollout.wheel_heading_rad) ? 1 : 0;
			vision_cycles += cycle.rollout.vision_authority ? 1 : 0;

		} else {
			neutral_frames += (cycle.rollout.reset_pending && cycle.rollout.wheel_neutral) ? 1 : 0;
		}
	}

	const int cycles_after_the_bound = 2 * static_cast<int>(Phase5Rollout::kMaxNeutralFrames) - bounded_at;

	value("bound_neutral_frames", neutral_frames);
	value("bound_reached_at", bounded_at);
	value("bound_cycles_after", cycles_after_the_bound);
	value("bound_finite_heading_cycles", finite_heading_cycles);
	value("bound_vision_cycles", vision_cycles);

	check("the_bound_is_reached_with_the_obligation_still_unproven",
	      bounded_at > 0 && neutral_frames == static_cast<int>(Phase5Rollout::kMaxNeutralFrames)
	      && flight.rollout_state.cleanup_fault,
	      "the release may cost its bound and no more; a run in which the bound is never reached is "
	      "not evidence that it is enforced");

	check("the_wheel_is_refused_after_the_bound",
	      cycles_after_the_bound > 0 && finite_heading_cycles == 0 && vision_cycles == 0,
	      "after the bound the arbiter publishes native content and refuses visual authority -- the "
	      "cache it could not clear is still in the controller, so a second heading must not be "
	      "written over it");
}

// The same failure, from the other side: fresh valid evidence arriving while the controller has not
// read the release yet. The evidence may not take the wheel, because taking it would clear nothing --
// the reset the cache needs is still pending, and admitting the heading would leave the integrator the
// previous visual cycle wrote exactly where it was.
void scenarioFreshEvidenceWaitsForTheReleaseToBeRead()
{
	Flight flight{};
	flyAndLand(flight);

	step(flight, currentMessage(flight, kHeadingA_rad));

	// Stop reading, then let the lease lapse. The release is published on the first cycle the evidence
	// is no longer fresh -- ten cycles on from the granting message -- and from that cycle on nothing
	// may take the wheel until it has been read.
	flight.wheel_controller_running = false;

	Cycle released{};
	bool have_release = false;

	for (int i = 0; i <= kCyclesPerLease + 1 && !have_release; ++i) {
		flight.advance(kCycleUs);
		released = step(flight, silence());
		have_release = released.rollout.neutral_reset_issued;
	}

	int vision_during_the_hold = 0;
	int heading_during_the_hold = 0;
	const int cycles = 50;

	for (int i = 0; i < cycles; ++i) {
		flight.advance(kCycleUs);
		// A bridge that never stopped sending, with a heading different from the one being cleared.
		const Cycle cycle = step(flight, currentMessage(flight, kHeadingB_rad));

		vision_during_the_hold += cycle.rollout.vision_authority ? 1 : 0;
		heading_during_the_hold += std::isfinite(cycle.rollout.wheel_heading_rad) ? 1 : 0;
	}

	value("held_evidence_release_cycle", have_release && isNeutralReset(released.rollout) ? 1 : 0);
	value("held_evidence_cycles", cycles);
	value("held_evidence_vision_cycles", vision_during_the_hold);
	value("held_evidence_finite_heading_cycles", heading_during_the_hold);

	check("the_release_precedes_the_fresh_evidence", have_release && isNeutralReset(released.rollout),
	      "the scenario is only about ordering if the release really happened before the evidence "
	      "arrived");

	check("fresh_evidence_cannot_take_a_wheel_that_has_not_been_cleared",
	      vision_during_the_hold == 0 && heading_during_the_hold == 0,
	      "the pending reset is what clears the previous visual cycle's cached heading *and* its "
	      "integrator; a heading admitted over it would replace the cache and leave the integrator");

	// And the moment the controller reads it, the evidence is admitted -- the hold delays the
	// heading, it does not lose it.
	flight.wheel_controller_running = true;
	const Cycle admitted = stepPastTheHold(flight, currentMessage(flight, kHeadingB_rad));

	value("held_evidence_admitted_heading", admitted.rollout.wheel_heading_rad == kHeadingB_rad ? 1 : 0);
	value("held_evidence_resets_total", static_cast<double>(flight.rollout_state.reset_cycles));

	check("the_evidence_takes_the_wheel_once_the_release_is_read",
	      admitted.rollout.vision_authority && admitted.rollout.wheel_heading_rad == kHeadingB_rad
	      && flight.rollout_state.reset_cycles == 1,
	      "a hold that outlived its cause would strand the rollout on native steering with the "
	      "bridge still sending usable evidence");
}

// The same shape, caused by a message the gate refuses rather than by silence. The wheel behaviour has
// to be identical; the operator-facing reason must not be, which is the entire reason
// `evidence_received` crosses the seam separately from `evidence_valid`.
void scenarioARefusedMessageCostsTheSameOneReset()
{
	Flight flight{};
	flyAndLand(flight);

	const Cycle granting = step(flight, currentMessage(flight, kHeadingA_rad));
	check("a_refused_rollout_starts_from_vision",
	      granting.rollout.vision_authority && flight.evidence_state.latched);

	int resets = 0;
	int extra_resets = 0;
	int invalid_reason_during_the_stream = 0;
	int named_refusals = 0;
	int alarm_cycles = 0;
	int sequence_floor_held = 0;
	const int stream_cycles = 100;

	for (int i = 0; i < stream_cycles; ++i) {
		flight.advance(kCycleUs);

		// A message the bridge really sends, refused on the wire rule rather than on the flight: the
		// declared lease is longer than any lease this build will honour.
		Message refused_message = currentMessage(flight, kHeadingA_rad);
		refused_message.relative_ttl_us = kOutOfRangeTtlUs;

		const Cycle cycle = step(flight, refused_message);

		resets += cycle.rollout.neutral_reset_issued ? 1 : 0;
		extra_resets += (i > 0 && cycle.rollout.neutral_reset_issued) ? 1 : 0;
		invalid_reason_during_the_stream +=
			cycle.rollout.reason == Phase5Rollout::REASON_EVIDENCE_INVALID ? 1 : 0;
		named_refusals += (cycle.evidence.acknowledgment == Phase5Evidence::ACK_REFUSED
				   && cycle.evidence.reason == Phase5Evidence::REASON_TTL_RANGE) ? 1 : 0;
		alarm_cycles += cycle.rollout.alarm ? 1 : 0;
		sequence_floor_held += cycle.evidence.accepted_sequence == granting.evidence.accepted_sequence ? 1 : 0;
	}

	value("refused_stream_cycles", stream_cycles);
	value("refused_stream_named_refusals", named_refusals);
	value("refused_stream_alarm_cycles", alarm_cycles);
	value("refused_stream_accepted_sequence", static_cast<double>(granting.evidence.accepted_sequence));
	value("refused_stream_resets_total", resets);
	value("refused_stream_extra_resets", extra_resets);
	value("refused_stream_invalid_reason_cycles", invalid_reason_during_the_stream);

	check("a_refused_stream_costs_one_reset_in_total",
	      resets == 1 && extra_resets == 0 && flight.rollout_state.reset_cycles == 1,
	      "a permanently refused bridge must not hold the wheel neutral for the whole rollout");
	check("a_refused_stream_is_reported_as_an_invalid_message_and_not_as_silence",
	      invalid_reason_during_the_stream == stream_cycles,
	      "a bridge that is sending and being refused is a different fault from one that stopped");
	check("a_refused_stream_never_re_takes_the_wheel", !flight.rollout_state.latched_vision);
	check("a_refused_stream_names_its_rule_on_every_cycle", named_refusals == stream_cycles,
	      "every cycle of a refused stream has to carry the rule it was refused against");
	check("a_refused_stream_alarms_on_every_cycle", alarm_cycles == stream_cycles);
	check("a_refused_message_does_not_advance_the_accepted_sequence",
	      sequence_floor_held == stream_cycles
	      && flight.evidence_state.accepted_sequence == granting.evidence.accepted_sequence,
	      "the sequence floor must stay where the last accepted message left it, or a replayed old "
	      "message would be the next thing that looks new");
}

// Silence and refusal are the same to the wheel and different to the operator. Stated as a comparison,
// so a change that made one of them stop being reported fails here rather than in the field.
void scenarioTheTwoWaysOfLosingEvidenceAreDistinguishable()
{
	uint8_t quiet_reason = Phase5Rollout::REASON_NONE;
	uint8_t refused_reason = Phase5Rollout::REASON_NONE;

	{
		Flight flight{};
		flyAndLand(flight);
		step(flight, currentMessage(flight, kHeadingA_rad));

		// Run past the live lease so the cycle being observed is the release, not a lease renewal.
		for (int i = 0; i <= kCyclesPerLease; ++i) {
			flight.advance(kCycleUs);
			const Cycle cycle = step(flight, silence());

			if (cycle.rollout.neutral_reset_issued) {
				quiet_reason = cycle.rollout.reason;
			}
		}
	}

	{
		Flight flight{};
		flyAndLand(flight);
		step(flight, currentMessage(flight, kHeadingA_rad));
		flight.advance(kCycleUs);

		Message refused_message = currentMessage(flight, kHeadingA_rad);
		refused_message.relative_ttl_us = kOutOfRangeTtlUs;
		const Cycle cycle = step(flight, refused_message);
		refused_reason = cycle.rollout.reason;
	}

	check("silence_and_refusal_release_the_wheel_the_same_way",
	      quiet_reason == Phase5Rollout::REASON_EVIDENCE_EXPIRED
	      && refused_reason == Phase5Rollout::REASON_EVIDENCE_INVALID,
	      "the two reasons have to differ: an operator told only 'evidence lost' cannot tell a bridge "
	      "that stopped from one that is sending and being refused");
}

// Recovery is a fresh *valid* message, not merely a fresh one. The gate is the only thing that can
// decide which of those a message is, so this is a seam property and not an arbiter one.
void scenarioRecoveryNeedsAFreshValidMessage()
{
	Flight flight{};
	flyAndLand(flight);

	step(flight, currentMessage(flight, kHeadingA_rad));

	// Let the lease lapse so the rollout is released and native. The release is held until the wheel
	// controller is seen to read it, so the loop runs to the release and the hold is then spent.
	Phase5Rollout::Verdict release{};
	bool have_release = false;

	for (int i = 0; i <= kCyclesPerLease + 1; ++i) {
		flight.advance(kCycleUs);
		const Cycle cycle = step(flight, silence());

		if (cycle.rollout.neutral_reset_issued && !have_release) {
			release = cycle.rollout;
			have_release = true;
		}
	}

	// The first cycle past the hold: the release has been read and the wheel is native and free.
	const Cycle freed = stepPastTheHold(flight, silence());

	check("the_rollout_is_released_before_recovery",
	      have_release && isNeutralReset(release) && flight.rollout_state.reset_cycles == 1
	      && !flight.rollout_state.latched_vision,
	      "the release cycle is the one that costs the reset; what has to be true afterwards is that "
	      "no heading is actuating");
	check("the_hold_has_ended_before_recovery_is_tested",
	      isNativeWithNaNAndNoReset(freed.rollout) && !flight.rollout_state.reset_pending,
	      "the recovery limb is about the gate's admission rule; a hold still in force would answer "
	      "for it and the scenario would prove nothing");

	// A refused message is fresh and arriving, and must not resume visual steering.
	Message refused_message = currentMessage(flight, kHeadingB_rad);
	refused_message.relative_ttl_us = kOutOfRangeTtlUs;
	flight.advance(kCycleUs);
	const Cycle refused = step(flight, refused_message);

	check("a_refused_message_does_not_resume_visual_steering",
	      !refused.rollout.vision_authority && isNativeWithNaNAndNoReset(refused.rollout),
	      "freshness is not validity: the gate's verdict is what decides, and it said no");

	// A valid one does.
	flight.advance(kCycleUs);
	const Cycle recovered = step(flight, currentMessage(flight, kHeadingB_rad));

	value("recovery_resets_total", static_cast<double>(flight.rollout_state.reset_cycles));
	value("recovery_heading_cycles", recovered.rollout.wheel_heading_rad == kHeadingB_rad ? 1 : 0);

	check("a_fresh_valid_message_resumes_visual_steering",
	      recovered.rollout.vision_authority && recovered.rollout.wheel_enabled
	      && !recovered.rollout.wheel_neutral && recovered.rollout.wheel_heading_rad == kHeadingB_rad,
	      "the recovery limb: only a request that is both fresh and valid may take the wheel back");
	check("recovery_does_not_cost_another_reset", flight.rollout_state.reset_cycles == 1,
	      "resuming is not releasing; a reset here would clear the heading that was just accepted");
	check("recovery_supersedes_the_old_heading",
	      flight.evidence_state.heading_rad == kHeadingB_rad
	      && flight.evidence_state.heading_rad != kHeadingA_rad);
}

// A latch belongs to the session that produced it. The wheel cache outlives the decision that wrote it,
// so the boundary has to convert the latch into a reset that is owed rather than simply forget it.
void scenarioASessionChangeReleasesTheCachedHeading()
{
	Flight flight{};
	flyAndLand(flight);

	step(flight, currentMessage(flight, kHeadingA_rad));
	flight.advance(kCycleUs);

	// A new armed session under the same boot, with the bridge following it.
	flight.session_key = kOtherSessionKey;
	flight.record_boot_nonce = flight.boot_nonce;

	Message new_session_message = currentMessage(flight, kHeadingB_rad);
	const Cycle boundary = step(flight, new_session_message);

	value("session_change_resets", static_cast<double>(flight.rollout_state.reset_cycles));
	value("session_change_vision_cycles", boundary.rollout.vision_authority ? 1 : 0);

	check("a_session_change_costs_the_reset_the_old_heading_was_owed",
	      isNeutralReset(boundary.rollout) && flight.rollout_state.reset_cycles == 1,
	      "clearing the latch is not enough: the cached heading it wrote is still in the controller");
	check("the_new_session_does_not_inherit_the_old_heading",
	      !boundary.rollout.vision_authority && headingIsNaN(boundary.rollout.wheel_heading_rad)
	      && !flight.evidence_state.airborne_seen && !flight.evidence_state.latched,
	      "a flight that has not taken off cannot have landed, so the new session starts ineligible");

	// A hold is ended by the wheel controller's heartbeat, which belongs to the controller and not to
	// the session, so the boundary cannot simply drop the release it started: the new session has to
	// carry it until it is read, or the heading the old session cached is never cleared. The cycle
	// below is the one a boundary that dropped the hold would have handed straight to vision.
	flight.advance(kCycleUs);
	const Cycle carried = step(flight, currentMessage(flight, kHeadingB_rad));

	value("new_session_hold_carried", carried.rollout.reset_pending ? 1 : 0);
	value("new_session_hold_vision_cycles", carried.rollout.vision_authority ? 1 : 0);
	value("new_session_hold_heading_finite", std::isfinite(carried.rollout.wheel_heading_rad) ? 1 : 0);

	check("the_new_session_carries_the_hold_the_boundary_started",
	      carried.rollout.reset_pending && carried.rollout.wheel_neutral
	      && headingIsNaN(carried.rollout.wheel_heading_rad)
	      && carried.rollout.owner == Phase5Rollout::OWNER_NEUTRAL_RESET
	      && !carried.rollout.vision_authority,
	      "a boundary that dropped the release would leave the old session's cached heading in the "
	      "wheel controller, which is precisely the failure the hold exists to prevent");

	// The new session's own takeoff and landing admit its own evidence, and nothing of the old one
	// survives into it -- and the hold it carried costs no second reset.
	flyAndLand(flight);
	const Cycle admitted = stepPastTheHold(flight, currentMessage(flight, kHeadingA_rad));

	value("new_session_resets_total", static_cast<double>(flight.rollout_state.reset_cycles));

	check("the_new_session_is_admitted_on_its_own_flight",
	      admitted.rollout.vision_authority && admitted.rollout.wheel_heading_rad == kHeadingA_rad
	      && flight.rollout_state.reset_cycles == 1,
	      "the reset the boundary cost is the only one; the new flight is admitted like any other");
}

// The properties that hold on every cycle of every scenario above, rather than on the cycles a
// scenario chose to look at. This is the "telemetry matches the arbitration" check: whatever the status
// topic would say about a cycle has to be what the arbiter actually did on it.
void scenarioEveryCycleIsCoherentAndPublishable()
{
	int publish_allowed = 0;
	int vision_cycles = 0;
	int reset_cycles = 0;
	int unowned_but_publishing = 0;
	int vision_without_heading = 0;
	int reset_not_neutral = 0;
	int neutral_with_a_heading = 0;
	int authoritative_reset_contradiction = 0;
	int status_topic_disagreements = 0;
	int unowned_cycles_offering_content = 0;
	int landing_carried_the_arbiter = 0;
	int landing_carried_a_second_writer = 0;

	for (const Phase5Rollout::Verdict &verdict : g_verdicts) {
		const bool allowed = Phase5Rollout::wheelPublishAllowed(verdict, Phase5Rollout::PUBLISHER_NONE);
		publish_allowed += allowed ? 1 : 0;
		vision_cycles += verdict.vision_authority ? 1 : 0;
		reset_cycles += verdict.neutral_reset_issued ? 1 : 0;

		// Publishing is allowed on exactly the cycles the arbiter claims, and every *other* publisher
		// is refused on every cycle: the topic has one publisher per cycle and this is not it.
		if (allowed != verdict.authoritative) {
			unowned_but_publishing++;
		}

		for (const Phase5Rollout::WheelPublisher publisher :
		     {Phase5Rollout::PUBLISHER_TAKEOFF, Phase5Rollout::PUBLISHER_LANDING,
		      Phase5Rollout::PUBLISHER_ELSEWHERE}) {
			if (Phase5Rollout::wheelPublishAllowed(verdict, publisher)) {
				unowned_but_publishing++;
			}
		}

		if (verdict.vision_authority && !std::isfinite(verdict.wheel_heading_rad)) {
			vision_without_heading++;
		}

		if (verdict.neutral_reset_issued && !(verdict.wheel_neutral && headingIsNaN(verdict.wheel_heading_rad))) {
			reset_not_neutral++;
		}

		if (verdict.wheel_neutral && !headingIsNaN(verdict.wheel_heading_rad)) {
			neutral_with_a_heading++;
		}

		// A cycle the arbiter does not own is native territory with nothing released: the stock
		// landing publish is what reaches the wheel, byte for byte.
		if (!verdict.authoritative
		    && (verdict.vision_authority || verdict.neutral_reset_issued
			|| verdict.owner != Phase5Rollout::OWNER_NATIVE)) {
			authoritative_reset_contradiction++;
		}

		// The ownership an operator reads, against the frame the wheel controller was handed, on
		// every cycle of the corpus and for every publisher that could have been in force on it. The
		// status is built the way the manager builds it, so a disagreement here is a status that
		// reports an ownership the topic did not have.
		for (const Phase5Rollout::WheelPublisher publisher :
		     {Phase5Rollout::PUBLISHER_NONE, Phase5Rollout::PUBLISHER_TAKEOFF,
		      Phase5Rollout::PUBLISHER_LANDING, Phase5Rollout::PUBLISHER_ELSEWHERE}) {
			const WheelTopic topic = publishWheelTopic(verdict, publisher);
			const RolloutStatus status = statusOf(verdict, publisher);

			if (status.authoritative != topic.from_arbiter) {
				status_topic_disagreements++;
			}

			// A cycle the arbiter owns nothing on carries no arbiter wheel content, whatever the
			// verdict's own fields say: those fields describe a frame nobody published.
			if (!status.authoritative
			    && (status.wheel_enabled || status.wheel_neutral
				|| std::isfinite(status.wheel_heading_rad))) {
				unowned_cycles_offering_content++;
			}

			if (publisher == Phase5Rollout::PUBLISHER_LANDING) {
				if (status.authoritative && topic.from_arbiter) {
					landing_carried_the_arbiter++;

					if (Phase5Rollout::wheelPublishAllowed(verdict, publisher)) {
						landing_carried_a_second_writer++;
					}
				}
			}
		}
	}

	value("composition_cycles_observed", static_cast<double>(g_verdicts.size()));
	value("composition_publish_allowed_cycles", publish_allowed);
	value("composition_vision_cycles", vision_cycles);
	value("composition_reset_cycles", reset_cycles);

	check("the_wheel_is_published_on_exactly_the_owned_cycles", unowned_but_publishing == 0,
	      "a cycle with no owner is the only one this arbiter may publish on, and every other "
	      "publisher has to be refused on every cycle");
	check("vision_authority_always_carries_a_finite_heading", vision_without_heading == 0);
	check("a_reset_cycle_is_always_neutral_with_no_heading", reset_not_neutral == 0,
	      "the reset is the only mechanism that clears the cached setpoint; a reset that carried a "
	      "heading would clear nothing");
	check("a_neutral_cycle_never_carries_a_heading", neutral_with_a_heading == 0);
	check("a_cycle_the_arbiter_does_not_own_is_left_to_native",
	      authoritative_reset_contradiction == 0);
	check("the_composition_exercised_both_owners_and_both_kinds_of_release",
	      vision_cycles > 0 && reset_cycles > 0,
	      "a corpus that never actuated vision or never released would satisfy every rule above "
	      "vacuously");
	check("the_status_ownership_is_the_topic_ownership_on_every_cycle",
	      status_topic_disagreements == 0,
	      "the status named an owner the wheel topic did not have, so what an operator reads about "
	      "the rollout is not what the rollout did");
	check("a_cycle_the_arbiter_owns_nothing_on_carries_no_arbiter_wheel_content",
	      unowned_cycles_offering_content == 0,
	      "the status offered wheel fields on a cycle the arbiter published nothing on, so a reader "
	      "cannot tell the arbitration's own output from the frame in force");
	check("the_landing_publish_carries_the_arbiter_without_a_second_writer",
	      landing_carried_the_arbiter > 0 && landing_carried_a_second_writer == 0,
	      "the one cycle the arbiter owns without being allowed to publish has to exist in the "
	      "corpus -- otherwise this rule is vacuous -- and its publisher must never add a second "
	      "frame");
}

} // namespace

int main()
{
	scenarioTheTakeoffRollIsNeverARolloutWindow();
	scenarioTheTakeoffGroundRollsStatusMatchesItsTopic();
	scenarioAnHonestRolloutIsAdmitted();
	scenarioTheLeaseBoundsTheRelease();
	scenarioAControllerThatMissesTheReleaseNeverGetsTheHeadingBack();
	scenarioTheSendBoundEndsAReleaseNothingReads();
	scenarioFreshEvidenceWaitsForTheReleaseToBeRead();
	scenarioARefusedMessageCostsTheSameOneReset();
	scenarioTheTwoWaysOfLosingEvidenceAreDistinguishable();
	scenarioRecoveryNeedsAFreshValidMessage();
	scenarioASessionChangeReleasesTheCachedHeading();
	scenarioEveryCycleIsCoherentAndPublishable();

	value("total_cycles_observed", static_cast<double>(g_verdicts.size()));
	value("total_checks", g_checks);

	std::printf("SUMMARY checks=%d failures=%d\n", g_checks, g_failures);
	std::fflush(stdout);
	return g_failures == 0 ? 0 : 1;
}
