/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
//
// Snapshot harness for the Phase 5 Commander handshake and the landing auto-disarm it unlocks.
//
// Three production pieces are under test and all three are executed rather than read:
//
//   * `runwaytakeoff::Phase5DisarmHandshake` -- whether the ground-release boundary may take the
//     release, and whether Commander may install one. Both sides of one contract, so the harness
//     drives a modelled boundary against a modelled Commander rather than testing each alone; the
//     property that matters is that no ordering lets the boundary proceed on an answer Commander
//     would not have given.
//
//   * `px4::Phase5DisarmAcceptance` -- what an accepted session does to the landing auto-disarm.
//     Almost every property here is about a *sequence*: an accept, a loss, a clear, a rearm. A
//     single-call test cannot see "the hold survived the publisher stopping", which is the point.
//     One property is about a *pair*: whether an approval the rollout only appears to have earned
//     reaches the disarm, which is why the production `runwaytakeoff::Phase5Rollout` is compiled in
//     and executed here rather than modelled. The interval a stop dwell claims is visible only from
//     the rollout's own record, and no reading of a status can re-derive it -- so the consumer half
//     is measured against the producer's actual verdict instead of against a hand-written one.
//
//   * the production `systemlib::Hysteresis`, byte for byte from the tree, driving the preflight
//     inaction question. The stock window is shorter than a legitimate Phase 3 alignment, and the
//     claim that a provably active alignment may restart it -- and only restart it -- is measured
//     here rather than argued.
//
// The boundary's own call ordering is checked as a source property, because the property *is* the
// ordering: the release hold has to sit between the geometry gate and `_runway_takeoff.init()`. A
// behavioural test of the boundary would need the whole mode manager, so what is pinned instead is
// the position of one call inside one function of one file.

#include "Phase5DisarmAcceptance.h"
#include "Phase5DisarmHandshake.h"
#include "Phase5Rollout.h"

#include <hysteresis/hysteresis.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace runwaytakeoff;

namespace
{

constexpr uint64_t kSecondUs = 1'000'000;
constexpr uint64_t kCycleUs = 20'000;
// A second arm cycle, later on the same clock. What a rearm produces, and what an installation that
// outlived the cycle it was granted in has to lapse on -- the case a generation comparison cannot see
// when the vehicle is disarmed and re-armed inside one armed life, or between two cycles of the side
// holding the installation.
constexpr uint64_t kLaterArmUs = kSecondUs + 40 * kCycleUs;
constexpr uint64_t kBootNonce = 0x5A5A1234ABCD0001ull;
constexpr uint64_t kOtherBootNonce = 0x5A5A1234ABCD0002ull;
constexpr uint64_t kSessionId = 41;
constexpr uint64_t kOtherSessionId = 42;
constexpr uint64_t kGeneration = 7;

int g_checks = 0;
int g_failures = 0;

// The two sources the ordering checks read, supplied by the Python driver so that every path in this
// corpus stays in one place.
const char *g_mode_manager_path = nullptr;
const char *g_commander_path = nullptr;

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
}

using Handshake = Phase5DisarmHandshake;
using Acceptance = px4::Phase5DisarmAcceptance;

Handshake::Identity identity(const uint64_t boot_nonce = kBootNonce, const uint64_t session = kSessionId)
{
	Handshake::Identity id{};
	id.px4_boot_nonce = boot_nonce;
	id.armed_session_id = session;
	return id;
}

// A modelled boundary and a modelled Commander, wired the way the two modules are: the boundary
// publishes a request, Commander reads it and answers, the boundary reads the answer. The point of
// modelling both is that the *pair* is the contract -- a request Commander admits and an answer the
// boundary accepts have to be the same ones.
struct Pair {
	Handshake::Geometry geometry{};
	Handshake::Flight commander{};
	uint64_t transaction{0};
	uint64_t installed_arm_since_us{0};
	Handshake::RequestView published{};
	uint8_t refusal{Handshake::REFUSAL_NOT_RECEIVED};
	Handshake::AckView answered{};
	bool installed{false};
};

bool exchange(Pair &pair, const Handshake::Identity &id, const uint64_t transaction, const uint64_t now_us)
{
	pair.transaction = transaction;
	pair.published.received = true;
	pair.published.timestamp = now_us;
	pair.published.protocol_version = Handshake::kProtocolVersion;
	pair.published.transaction_id = transaction;
	pair.published.identity = id;

	pair.refusal = Handshake::admitRequest(pair.published, pair.commander, pair.geometry, now_us);

	pair.answered.received = true;
	pair.answered.timestamp = now_us;
	pair.answered.protocol_version = Handshake::kProtocolVersion;
	pair.answered.transaction_id = transaction;
	pair.answered.identity = id;
	pair.answered.armed_generation = pair.commander.armed_generation;
	// Commander answers from its own lifecycle: the arm-cycle stamp on the answer is the one it holds,
	// which is the same value the boundary reads for itself off `vehicle_status`.
	pair.answered.armed_since_us = pair.commander.armed_since_us;
	pair.answered.accepted = pair.refusal == Handshake::REFUSAL_NONE;
	pair.answered.refusal = pair.refusal;

	pair.installed = Handshake::releaseInstalled(pair.answered, id, pair.commander, transaction, now_us);

	if (pair.installed) {
		pair.installed_arm_since_us = pair.commander.armed_since_us;
	}

	return pair.installed;
}

// A landing-geometry verdict this flight, current at `seen_us`: the identity it was derived for, the
// moment this side read it, and the moment the publisher derived it. The two stamps are separate
// bounds and neither implies the other -- a verdict derived before the flight it is being rested on
// can be read this cycle and still be about a moment the flight has left -- so a caller that wants a
// current verdict has to state both, and one that wants the stale case moves one of them.
Handshake::Geometry validGeometry(const Handshake::Identity &id, const uint64_t seen_us)
{
	Handshake::Geometry geometry{};
	geometry.received = true;
	geometry.valid = true;
	geometry.protocol_version = Handshake::kGeometryProtocolVersion;
	geometry.identity = id;
	geometry.timestamp = seen_us;
	geometry.source_timestamp = seen_us;
	return geometry;
}

// ---------------------------------------------------------------- the release handshake

void checkReleaseAdmission()
{
	const Handshake::Identity id = identity();

	// The ordinary case: armed, this flight, valid current geometry, in protocol, fresh.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);

		const bool installed = exchange(pair, id, Handshake::transactionFor(id, 0), kSecondUs);

		report("a_valid_current_request_from_the_armed_flight_is_admitted",
		       installed && pair.refusal == Handshake::REFUSAL_NONE,
		       "the release is the only path to the takeoff roll, so its ordinary case has to work");
	}

	// Not armed. Commander's own lifecycle, not the request's claim.
	{
		Pair pair{};
		pair.commander = {false, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);

		const bool installed = exchange(pair, id, Handshake::transactionFor(id, 0), kSecondUs);

		report("a_request_is_refused_when_commander_is_not_armed",
		       !installed && pair.refusal == Handshake::REFUSAL_NOT_ARMED,
		       "a release installed while disarmed would be a session nothing could supervise");
	}

	// A different flight entirely: another boot's session id.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);
		const Handshake::Identity other = identity(kOtherBootNonce, kSessionId);

		const bool installed = exchange(pair, other, Handshake::transactionFor(other, 0), kSecondUs);

		report("a_request_naming_another_boot_is_refused",
		       !installed && pair.refusal == Handshake::REFUSAL_NOT_ARMED,
		       "the armed session id restarts at one on every boot, so the nonce is what tells two apart");
	}

	// No geometry at all.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};

		const bool installed = exchange(pair, id, Handshake::transactionFor(id, 0), kSecondUs);

		report("a_request_without_landing_geometry_is_refused",
		       !installed && pair.refusal == Handshake::REFUSAL_GEOMETRY,
		       "the release rests on the landing geometry, so a flight without one cannot release");
	}

	// Geometry for a valid flight, but not this one.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(identity(kBootNonce, kOtherSessionId), kSecondUs);

		const bool installed = exchange(pair, id, Handshake::transactionFor(id, 0), kSecondUs);

		report("a_request_resting_on_another_flights_geometry_is_refused",
		       !installed && pair.refusal == Handshake::REFUSAL_GEOMETRY,
		       "a valid verdict from the flight before is still valid, which is why identity is checked");
	}

	// Geometry that is this flight's but no longer being published.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);

		const bool installed = exchange(pair, id, Handshake::transactionFor(id, 0),
						kSecondUs + Handshake::kGeometryMaxAgeUs + 1);

		report("a_request_resting_on_stale_geometry_is_refused",
		       !installed && pair.refusal == Handshake::REFUSAL_GEOMETRY_STALE,
		       "matching identities survive a navigator that stopped publishing, so age is a second bound");
	}

	// Geometry the verdict itself calls unusable.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);
		pair.geometry.valid = false;

		const bool installed = exchange(pair, id, Handshake::transactionFor(id, 0), kSecondUs);

		report("a_request_resting_on_refused_geometry_is_refused",
		       !installed && pair.refusal == Handshake::REFUSAL_GEOMETRY,
		       "the release gate refuses this flight too; the handshake must not be the weaker of the two");
	}

	// The geometry's *own* stamp, which is not the receipt time and is not implied by it. A subscriber
	// that started reading late, or a cached verdict handed back after a rearm, would otherwise be
	// judged current on the strength of when this side happened to read it -- and a stamp from a clock
	// ahead of this one is not freshness either, because no age can be inferred from it. Both
	// directions are refusals rather than clamps, which is the direction that keeps the release shut.
	{
		Pair old_pair{};
		old_pair.commander = {true, id, kGeneration, kSecondUs};
		old_pair.geometry = validGeometry(id, kSecondUs);
		old_pair.geometry.source_timestamp = kSecondUs - Handshake::kGeometryMaxAgeUs - 1;
		const bool old_installed = exchange(old_pair, id, Handshake::transactionFor(id, 0), kSecondUs);

		Pair future_pair{};
		future_pair.commander = {true, id, kGeneration, kSecondUs};
		future_pair.geometry = validGeometry(id, kSecondUs);
		future_pair.geometry.source_timestamp = kSecondUs + 1;
		const bool future_installed = exchange(future_pair, id, Handshake::transactionFor(id, 0), kSecondUs);

		Pair unstated_pair{};
		unstated_pair.commander = {true, id, kGeneration, kSecondUs};
		unstated_pair.geometry = validGeometry(id, kSecondUs);
		unstated_pair.geometry.source_timestamp = 0;
		const bool unstated_installed = exchange(unstated_pair, id, Handshake::transactionFor(id, 0), kSecondUs);

		report("a_request_resting_on_geometry_the_publisher_did_not_stamp_is_refused",
		       !old_installed && old_pair.refusal == Handshake::REFUSAL_GEOMETRY_STALE
		       && !future_installed && future_pair.refusal == Handshake::REFUSAL_GEOMETRY_STALE
		       && !unstated_installed && unstated_pair.refusal == Handshake::REFUSAL_GEOMETRY_STALE,
		       "deriving a verdict before the flight is not freshness, and an unstamped one cannot be aged at all");
	}

	// A request written before the arm cycle it is being judged in. The armed-session id and the boot
	// nonce cannot catch this replay -- a request from the flight before names both correctly -- so the
	// moment this side armed is the only fact that says the flight it was written for is over. The
	// bound is inclusive of the edge itself, which is the ordinary case: a boundary that asks in the
	// cycle it is armed on is not asking about the flight before it.
	{
		Pair stale_pair{};
		stale_pair.commander = {true, id, kGeneration, kSecondUs};
		stale_pair.commander.armed_since_us = kSecondUs;
		stale_pair.geometry = validGeometry(id, kSecondUs);
		const bool stale_installed = exchange(stale_pair, id, Handshake::transactionFor(id, 0), kSecondUs - 1);

		Pair edge_pair{};
		edge_pair.commander = {true, id, kGeneration, kSecondUs};
		edge_pair.commander.armed_since_us = kSecondUs;
		edge_pair.geometry = validGeometry(id, kSecondUs);
		const bool edge_installed = exchange(edge_pair, id, Handshake::transactionFor(id, 0), kSecondUs);

		report("a_request_written_before_the_arm_cycle_is_refused",
		       !stale_installed && stale_pair.refusal == Handshake::REFUSAL_BEFORE_ARM && edge_installed,
		       "a replay names everything correctly and is still about a flight that has ended");
	}
}

void checkReleaseMatching()
{
	const Handshake::Identity id = identity();
	const uint64_t transaction = Handshake::transactionFor(id, 0);

	// An answer for a different transaction. This is the case the id exists for: a latest-value topic
	// hands back the previous attempt's answer and it must not open this attempt.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);
		exchange(pair, id, transaction, kSecondUs);

		Handshake::AckView stale = pair.answered;
		stale.transaction_id = Handshake::transactionFor(id, 9);

		report("an_acceptance_for_another_transaction_does_not_release",
		       !Handshake::releaseInstalled(stale, id, pair.commander, transaction, kSecondUs),
		       "without this, the answer to the previous attempt would open the next one");
	}

	// An answer about another flight.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);
		exchange(pair, id, transaction, kSecondUs);

		Handshake::AckView foreign = pair.answered;
		foreign.identity = identity(kBootNonce, kOtherSessionId);

		report("an_acceptance_from_another_flight_does_not_release",
		       !Handshake::releaseInstalled(foreign, id, pair.commander, transaction, kSecondUs),
		       "an acceptance that outlives the flight it was given for is the stale-true failure");
	}

	// An answer from an arm cycle the vehicle has left. This is the half of the binding the generation
	// cannot carry, and it is the ordinary case rather than a corner: a disarm ends the cycle the
	// acceptance was granted in without moving one *name* on the topic -- the boot, the session id and
	// the transaction are all still this vehicle's -- so everything a handshake can check about what
	// the answer says about itself still holds. Only the moment it was granted for has passed.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);
		exchange(pair, id, transaction, kSecondUs);

		// The answer the topic still holds was written in the cycle before; the vehicle is in this one.
		Handshake::AckView earlier = pair.answered;
		earlier.armed_since_us = kSecondUs - kCycleUs;
		const bool earlier_refused = !Handshake::releaseInstalled(earlier, id, pair.commander, transaction,
					     kSecondUs);

		// The same interval read from the other side: the answer is the one this side asked for and the
		// vehicle re-armed after it was written, which moves the cycle without moving any name on it.
		Handshake::Flight rearmed{true, id, kGeneration + 1, kLaterArmUs};
		const bool moved_refused = !Handshake::releaseInstalled(pair.answered, id, rearmed, transaction,
					   kSecondUs);

		// And with the vehicle disarmed inside the same armed life: same names, no arm cycle at all.
		Handshake::Flight disarmed{false, id, kGeneration, 0};
		const bool disarmed_refused = !Handshake::releaseInstalled(pair.answered, id, disarmed, transaction,
					      kSecondUs);

		report("an_acceptance_from_an_earlier_arm_cycle_does_not_release",
		       earlier_refused && moved_refused && disarmed_refused,
		       "a disarm ends the arm cycle the acceptance was granted in and leaves every name on the "
		       "topic intact, so the cycle itself is the only fact that can refuse it");
	}

	// An answer that states no arm cycle is an answer nothing can be held against -- the same rule as
	// a request without one, on the side that receives rather than the side that sends.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);
		exchange(pair, id, transaction, kSecondUs);

		Handshake::AckView ack = pair.answered;
		ack.armed_since_us = 0;

		report("an_acceptance_without_an_arm_cycle_does_not_release",
		       !Handshake::releaseInstalled(ack, id, pair.commander, transaction, kSecondUs),
		       "an arm cycle that cannot be placed in time is not a flight a release may be opened for");
	}

	// Stale, future, and unset stamps.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);
		exchange(pair, id, transaction, kSecondUs);

		Handshake::AckView ack = pair.answered;
		const bool stale_refused = !Handshake::releaseInstalled(ack, id, pair.commander, transaction,
					   kSecondUs + Handshake::kAcceptMaxAgeUs + 1);
		ack.timestamp = kSecondUs + 10 * kSecondUs;
		const bool future_refused = !Handshake::releaseInstalled(ack, id, pair.commander, transaction, kSecondUs);
		ack.timestamp = 0;
		const bool unset_refused = !Handshake::releaseInstalled(ack, id, pair.commander, transaction, kSecondUs);

		report("an_acceptance_that_is_stale_future_or_unstamped_does_not_release",
		       stale_refused && future_refused && unset_refused,
		       "the bound catches a Commander that stopped; a future stamp means two clocks, not freshness");
	}

	// A refusal is not a release, however well it matches. Both flags are the *only* thing wrong with
	// the answer here, so the check says what it means and not merely that a broken answer is refused.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);
		exchange(pair, id, transaction, kSecondUs);

		pair.answered.accepted = false;
		pair.answered.refusal = Handshake::REFUSAL_NONE;
		const bool none_refused = !Handshake::releaseInstalled(pair.answered, id, pair.commander, transaction,
					   kSecondUs);
		pair.answered.accepted = true;
		pair.answered.refusal = Handshake::REFUSAL_GEOMETRY;
		const bool flagged_refused = !Handshake::releaseInstalled(pair.answered, id, pair.commander,
					      transaction, kSecondUs);

		report("a_refusal_never_reads_as_a_release",
		       none_refused && flagged_refused,
		       "the acceptance flag and the refusal have to agree; either one alone is not a release");
	}

	// An acceptance with no generation is not bindable.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);
		exchange(pair, id, transaction, kSecondUs);

		Handshake::AckView ack = pair.answered;
		ack.armed_generation = 0;

		report("an_acceptance_without_an_armed_generation_does_not_release",
		       !Handshake::releaseInstalled(ack, id, pair.commander, transaction, kSecondUs),
		       "the installation is bound to an arm cycle; an answer with none cannot be bound to one");
	}
}

void checkHandshakeProtocol()
{
	const Handshake::Identity id = identity();

	{
		const uint64_t first = Handshake::transactionFor(id, 0);
		const uint64_t again = Handshake::transactionFor(id, 0);
		const uint64_t second_attempt = Handshake::transactionFor(id, 1);
		const uint64_t other_flight = Handshake::transactionFor(identity(kOtherBootNonce, kSessionId), 0);

		report("the_transaction_is_stable_for_one_flight_and_attempt",
		       first == again && first != 0,
		       "a boundary that re-asks while it waits has to be recognisable as the same transaction");
		report("a_new_attempt_or_a_new_flight_is_a_new_transaction",
		       first != second_attempt && first != other_flight && second_attempt != other_flight,
		       "otherwise the previous attempt's answer would speak for this one");
	}

	// A build that speaks a different contract.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);
		exchange(pair, id, Handshake::transactionFor(id, 0), kSecondUs);

		pair.published.protocol_version = Handshake::kProtocolVersion + 1;
		const uint8_t refused = Handshake::admitRequest(pair.published, pair.commander, pair.geometry,
					kSecondUs);

		report("an_unknown_protocol_version_is_refused",
		       refused == Handshake::REFUSAL_PROTOCOL,
		       "a field whose meaning changed must not be read under the old meaning");
	}

	// A request with no transaction, and one with no identity.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);

		pair.published.received = true;
		pair.published.timestamp = kSecondUs;
		pair.published.protocol_version = Handshake::kProtocolVersion;
		pair.published.identity = id;
		pair.published.transaction_id = 0;
		const uint8_t no_transaction = Handshake::admitRequest(pair.published, pair.commander, pair.geometry,
					      kSecondUs);

		pair.published.transaction_id = 0x1234;
		pair.published.identity = identity(0, 0);
		const uint8_t no_identity = Handshake::admitRequest(pair.published, pair.commander, pair.geometry,
					   kSecondUs);

		report("a_request_without_a_transaction_or_an_identity_is_refused",
		       no_transaction == Handshake::REFUSAL_NO_TRANSACTION
		       && no_identity == Handshake::REFUSAL_NO_IDENTITY,
		       "a zero identity is 'not stated', never 'the first one'");
	}

	// A request that is unset, from the future, or too old.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);
		pair.published.received = true;
		pair.published.protocol_version = Handshake::kProtocolVersion;
		pair.published.transaction_id = 0x1234;
		pair.published.identity = id;

		pair.published.timestamp = 0;
		const uint8_t unset = Handshake::admitRequest(pair.published, pair.commander, pair.geometry, kSecondUs);
		pair.published.timestamp = kSecondUs + 10 * kSecondUs;
		const uint8_t future = Handshake::admitRequest(pair.published, pair.commander, pair.geometry, kSecondUs);
		pair.published.timestamp = kSecondUs;
		const uint8_t old = Handshake::admitRequest(pair.published, pair.commander, pair.geometry,
				    kSecondUs + Handshake::kRequestMaxAgeUs + 1);

		report("an_unset_future_or_expired_request_is_refused",
		       unset == Handshake::REFUSAL_TIME && future == Handshake::REFUSAL_TIME
		       && old == Handshake::REFUSAL_TIME,
		       "a request queued behind a disarm must not be admitted after it");
	}

	// A held installation is bound to the arm cycle it was granted in -- the cycle, not the count.
	{
		Pair pair{};
		pair.commander = {true, id, kGeneration, kSecondUs};
		pair.geometry = validGeometry(id, kSecondUs);
		exchange(pair, id, Handshake::transactionFor(id, 0), kSecondUs);

		const Handshake::Flight same{true, id, kGeneration, kSecondUs};
		// A rearm, which is a new cycle as well as a new count: the two always move together, and it is
		// the cycle the boundary can read for itself.
		const Handshake::Flight rearmed{true, id, kGeneration + 1, kLaterArmUs};
		const Handshake::Flight disarmed{false, id, kGeneration + 1, 0};
		const Handshake::Flight other{true, identity(kOtherBootNonce, kSessionId), kGeneration + 1, kSecondUs};

		const uint64_t installed_edge = pair.installed_arm_since_us;
		const bool holds = Handshake::installationHolds(id, installed_edge, same, kSecondUs, kSecondUs);
		const bool rearm_lapses = !Handshake::installationHolds(id, installed_edge, rearmed, kLaterArmUs, kSecondUs);
		const bool disarm_lapses = !Handshake::installationHolds(id, installed_edge, disarmed, kLaterArmUs,
					   kSecondUs);
		const bool other_lapses = !Handshake::installationHolds(id, installed_edge, other, kSecondUs, kSecondUs);
		const bool aged_lapses = !Handshake::installationHolds(id, installed_edge, same,
					kSecondUs + Handshake::kAcceptMaxAgeUs + 1, kSecondUs);

		report("a_held_installation_lapses_with_the_flight_it_was_granted_for",
		       holds && rearm_lapses && disarm_lapses && other_lapses && aged_lapses,
		       "the boundary re-reads this every cycle it holds: the answer was read once, the flight moves");

		// The arm cycle has to be *stated*, on both sides of the comparison -- the vehicle's and the
		// one this side recorded when it installed. A stamp is the only form of "which arm cycle" that
		// does not come out of the answer being judged: the generation a boundary has is the one
		// Commander echoed back in that answer, so comparing it with itself agrees whatever the vehicle
		// has done since. An installation whose edge is missing -- recorded from an answer that named
		// none, or held while the vehicle states none -- is held over a bound that cannot be read, and
		// it lapses rather than standing on nothing.
		const Handshake::Flight unstamped{true, id, kGeneration};

		const bool unstated_lapses = !Handshake::installationHolds(id, installed_edge, unstamped, kSecondUs, kSecondUs);
		const bool unrecorded_lapses = !Handshake::installationHolds(id, 0, same, kSecondUs, kSecondUs);

		report("a_held_installation_lapses_when_the_arm_cycle_is_not_stated",
		       unstated_lapses && unrecorded_lapses,
		       "an arm cycle that cannot be placed in time is not evidence a release may stand on");
	}
}

// ---------------------------------------------------------------- the accepted session

// A Commander in the state the tests need, driven the way production drives it: one call that reads
// the topics and evaluates the policy, with the record carried between them.
//
// The model is built to fail the way the real one fails, which is why three things that would be
// convenient to fold into the call sites live here instead:
//
//   * `local.identity` is *built*, never asserted. Production never reads it off the request -- a
//     binding filled in from the message it is used to judge is a value compared with itself -- so
//     the model derives it from the session already held or from the landing-geometry topic, and
//     judges every request *against* it.
//   * the geometry topic keeps publishing, so the receipt time and the publisher's own stamp move
//     with the clock the way a live publisher moves them. A model that stamped them once would make
//     every admission after a second of test time a staleness test by accident.
//   * the request is read on the cycle it is evaluated on, the way `copy()` is read inside
//     `phase5_update_acceptance`, so the admission and the session decision see the same clock.
struct Commander {
	Acceptance::Record record{};
	Acceptance::Local local{};
	Acceptance::Admission admission{};
	Acceptance::Status status{};
	uint64_t now_us{kSecondUs};

	// The flight this side armed under, on the same clock as `now_us`. The arm edge is what a request
	// replayed from the flight before fails on, so it is part of the model's own lifecycle and never
	// anything a topic said.
	uint64_t armed_since_us{kSecondUs};

	// The release the rollout's approval is an approval *of*, as the boundary installed it: the
	// transaction it asked under and the arm generation Commander's own answer carried back. The model
	// moves these exactly where production moves them -- when an acceptance is installed -- so a test
	// can move them the way a stale topic would and see the approval refused.
	uint64_t release_transaction{0};
	uint64_t release_generation{0};

	// The landing-geometry verdict, on the topic Commander re-reads it from rather than off the
	// request. Three independent ways to make it unaccountable, because the policy has to be indifferent
	// to all of them: `geometry_publishing` false is a publisher that stopped (the stamps age out),
	// `geometry_valid` false is one that is still publishing and reports its own sample unmeasurable,
	// and `geometry_protocol_version` is a message this build cannot read.
	Handshake::Geometry geometry{};
	bool geometry_publishing{true};
	bool geometry_valid{true};
	uint16_t geometry_protocol_version{Handshake::kGeometryProtocolVersion};

	// What the request on the topic says this cycle, if there is one. Held rather than applied so the
	// admission is decided at the cycle's own `now`, the way production decides it, and it stays on the
	// topic until `admitNothing()` takes it off: the mode manager re-asks every cycle it is waiting for
	// the release, and Commander reads the topic with `copy()`, so a request that was published is
	// still the request being read on the next cycle.
	struct Pending {
		bool received{false};
		uint64_t transaction{0};
		uint32_t attempt{0};
		Handshake::Identity claimed{};
	};

	Pending pending{};

	// The landing session's own record, as the mode manager's `phase5_session_record` feeds it. This is
	// the session's lifecycle and not a view of its activity, which is the whole reason it is read
	// separately from the status: `Armed` is the state the release is installed in and the state a
	// session waits in, and telling that apart from a session that has closed is the pre-takeoff
	// decision. `valid` is deliberately not modelled -- the policy does not read it, and it is false
	// throughout `Armed`, which is the ordinary alignment.
	//
	// Absent by default: a Commander whose counterparty has published no record at all is the state
	// every check that is not about this record runs in, and it has to behave exactly as before.
	Acceptance::SessionView session{};

	// One cycle's worth of the record, naming the flight the way a live publisher names it: the
	// session's own identity once one is held, and the flight the geometry named before that. `named`
	// overrides it, which is how a test makes the record name a flight this side never admitted.
	void liveSession(const uint8_t state, const Handshake::Identity &named = {})
	{
		session.received = true;
		session.timestamp = now_us;
		session.protocol_version = Acceptance::kSessionRecordProtocolVersion;
		session.identity = named.px4_boot_nonce != 0
				   ? named
				   : (record.identity.px4_boot_nonce != 0 ? record.identity : local.identity);
		session.state = state;
	}

	void noSession()
	{
		session = {};
	}

	// The answer Commander published on this cycle, or the last one it published. `transaction_id` is
	// zero when it published none, which is a different fact from an answer that refused.
	Handshake::AckView ack{};

	Commander()
	{
		local.armed = true;
		local.armed_generation = kGeneration;
		local.have_taken_off = false;
		local.landed = false;
		geometry.identity = identity();
		refreshGeometry(now_us);
		refreshBinding();
	}

	// The landing-geometry topic, as a live publisher feeds it. The identity is whatever the publisher
	// last named; only the stamps move.
	//
	// `geometry_valid` is the publisher's own verdict on its sample, and it is a separate switch because
	// a publisher that keeps publishing and reports the sample unmeasurable is a different case from one
	// that stopped: the message is current and the message is refused, which is exactly the case a
	// reader that only aged its inputs would read as fresh. A test that wants the stale case turns
	// `geometry_publishing` off instead and lets the stamps stand still.
	void refreshGeometry(const uint64_t now)
	{
		if (!geometry_publishing) { return; }

		geometry.received = true;
		geometry.valid = geometry_valid;
		geometry.protocol_version = geometry_protocol_version;
		geometry.timestamp = now;
		geometry.source_timestamp = now;
	}

	// The one place `local.identity` is built, in the order production builds it: the identity of the
	// session Commander admitted, else the flight the landing-geometry publisher named, else nothing.
	// Deliberately not the request's claim -- the request is judged against this, and the two are the
	// same value only when the claim is true.
	void refreshBinding()
	{
		local.identity = {};

		if (Acceptance::inSession(record.state)) {
			local.identity = record.identity;

		} else if (geometry.received && geometry.valid) {
			local.identity = geometry.identity;
		}
	}

	// A request on the topic, named the way the boundary names one: a transaction and the flight it
	// believes it is asking for. What it *claims* is not what it is judged against.
	void admit(const uint64_t transaction, const Handshake::Identity &claimed,
		   const uint32_t attempt = 0)
	{
		pending = {true, transaction, attempt, claimed};
	}

	void admit(const uint64_t transaction)
	{
		admit(transaction, local.identity);
	}

	void admitNothing()
	{
		pending = {};
	}

	// A status about this flight, current at `now_us`, saying what the caller wants it to say.
	//
	// The approval fields default to a stop this side could act on -- on the ground, valid, stamped
	// this cycle, at rest, and bound to the release this session installed -- because that is the only
	// combination the policy may act on. A test that wants an approval *refused* therefore has to say
	// which half is wrong, which is the point: the checks below are each one refusal.
	void liveStatus(const bool session_active = true, const bool defer_disarm = false,
			const bool disarm_ready = false, const bool stop_evidence_alarm = false)
	{
		status.received = true;
		status.timestamp = now_us;
		status.protocol_version = Acceptance::kStatusProtocolVersion;
		// The rollout names the flight it is talking about; once a session exists that is the record's
		// identity, and before it does it is the flight the geometry named.
		status.identity = record.identity.px4_boot_nonce != 0 ? record.identity : local.identity;
		status.session_active = session_active;
		status.defer_disarm = defer_disarm;
		status.disarm_ready = disarm_ready;
		status.stop_evidence_alarm = stop_evidence_alarm;
		status.disarm_transaction_id = release_transaction;
		status.disarm_armed_generation = release_generation;
		status.landed = true;
		status.speed_valid = true;
		status.ground_speed_m_s = 0.f;
		status.speed_sample_us = now_us;
	}

	void noStatus()
	{
		status = {};
	}

	// One cycle of `Commander::phase5_update_acceptance`: the topics as they are now, the admission
	// decided against this side's own binding, the policy evaluated, and the answer computed from the
	// committed record *afterwards* -- which is where production publishes it, and the whole of the
	// reason a cycle that clears a session cannot answer the boundary that it installed one.
	Acceptance::Verdict step(const uint64_t advance_us = kCycleUs)
	{
		now_us += advance_us;
		refreshGeometry(now_us);
		refreshBinding();

		// ... and the record re-stamped, which is what a publisher that is still running does. A record
		// that stopped, or that was never published, is the case the policy's freshness bound exists to
		// catch, so the model lets a test stop it simply by not publishing one.
		if (session.received) {
			session.timestamp = now_us;
		}

		admission = {};
		ack = {};

		if (pending.received) {
			Handshake::RequestView request{};
			request.received = true;
			// Re-stamped every cycle, which is what a boundary that is still waiting for the release
			// publishes: it re-asks rather than republishing one frozen frame.
			request.timestamp = now_us;
			request.protocol_version = Handshake::kProtocolVersion;
			request.transaction_id = pending.transaction;
			request.attempt = pending.attempt;
			request.identity = pending.claimed;

			admission.request_received = true;
			admission.transaction_id = pending.transaction;
			admission.transaction_attempt = pending.attempt;
			admission.refusal = Handshake::admitRequest(request,
					     {local.armed, local.identity, local.armed_generation, armed_since_us},
					     geometry, now_us);
		} else {
			admission.refusal = Handshake::REFUSAL_NOT_RECEIVED;
		}

		const Acceptance::Verdict verdict = Acceptance::evaluate(record, local, admission, status, session, now_us);

		if (pending.received) {
			// The answer is computed from the record `evaluate` left behind, never from the request:
			// the release is installed exactly when the session that survived the call is this
			// request's own transaction. An admissible request whose transaction did not commit is
			// answered a deferral, which is a distinct fact from a refusal.
			const bool committed = Acceptance::inSession(record.state)
					       && record.transaction_id == pending.transaction
					       && record.identity.matches(pending.claimed)
					       && record.armed_generation == local.armed_generation;

			const uint8_t answer = verdict.transaction_refused
					       ? static_cast<uint8_t>(Handshake::REFUSAL_TRANSACTION_ORDER)
					       : ((admission.refusal == Handshake::REFUSAL_NONE && !committed)
						  ? static_cast<uint8_t>(Handshake::REFUSAL_DEFERRED)
						  : admission.refusal);

			ack.received = true;
			ack.timestamp = now_us;
			ack.protocol_version = Handshake::kProtocolVersion;
			ack.transaction_id = pending.transaction;
			ack.identity = pending.claimed;
			ack.armed_generation = local.armed_generation;
			ack.accepted = answer == Handshake::REFUSAL_NONE;
			ack.refusal = answer;

			if (ack.accepted) {
				// The boundary installs what it was answered, and Commander's record is what the
				// rollout's later approval has to name.
				release_transaction = pending.transaction;
				release_generation = record.armed_generation;
			}
		}

		return verdict;
	}
};

// A Commander accepted at the ground release and taken off, which is the position every landing
// case below starts from: the release boundary has been passed and the aircraft is flying.
Commander acceptedInFlight()
{
	Commander commander{};
	commander.local.have_taken_off = true;
	commander.admit(Handshake::transactionFor(commander.local.identity, 0));
	commander.liveStatus();
	commander.step();
	commander.admitNothing();
	return commander;
}

void checkAcceptedSession()
{
	// Before any request, the flight is on the stock path: nothing suppressed, nothing authorized,
	// no alarm. This is the branch every flight in the fleet that never asks for a Phase 5 release
	// takes, and it has to be indistinguishable from the code as it was.
	{
		Commander commander{};
		commander.local.have_taken_off = true;
		commander.local.landed = true;
		commander.admitNothing();
		commander.noStatus();

		const Acceptance::Verdict verdict = commander.step();

		report("an_unaccepted_flight_takes_the_stock_path",
		       !verdict.suppress_landing_disarm && !verdict.disarm_authorized && !verdict.alarm
		       && verdict.state == Acceptance::STATE_NOT_ACCEPTED,
		       "the parameter's own meaning has to survive for every flight that never asks");
	}

	// Accepted at the boundary, still on the ground. The landing dwell is not touched: this is the
	// pre-takeoff window, where the landing auto-disarm is unreachable anyway and the preflight
	// policy is the one in force.
	{
		Commander commander{};
		commander.admit(Handshake::transactionFor(commander.local.identity, 0));
		commander.liveStatus();
		commander.step();
		commander.admitNothing();
		commander.local.landed = true;   // landed=true before Arm, or through a long alignment
		const Acceptance::Verdict verdict = commander.step();

		report("a_session_awaiting_takeoff_does_not_touch_the_landing_dwell",
		       verdict.state == Acceptance::STATE_AWAITING_TAKEOFF && !verdict.suppress_landing_disarm
		       && !verdict.disarm_authorized,
		       "a landed estimate before takeoff is the preflight policy's business, not Phase 5's");
		recordValue("awaiting_takeoff_state", verdict.state);
	}

	// In flight, with a live rollout that is reporting a flight rather than a landing. There is
	// nothing to disarm on and nothing to say: the hold stands by default now -- the approval is what
	// lifts it -- but a hold in the air is inert, and what this check is for is that it never
	// authorizes a disarm and never cries wolf on a healthy airborne rollout.
	//
	// The status describes the vehicle it is about. `landed = true` here would be a rollout claiming
	// a stopped aircraft while Commander's own land detector says the aircraft is flying, which is
	// the contradictory message the two checks below are about and not a healthy flight.
	{
		Commander commander = acceptedInFlight();
		commander.liveStatus(true, false, false);
		commander.status.landed = false;
		const Acceptance::Verdict verdict = commander.step();

		report("an_in_flight_session_authorizes_nothing_and_alarms_on_nothing",
		       verdict.state == Acceptance::STATE_IN_FLIGHT && !verdict.disarm_authorized
		       && !verdict.alarm,
		       "in the air the landing disarm is unreachable, so a healthy status is neither a reason to act nor a fault");
	}

	// A status that withdraws the deferral without carrying a stop ready in its place. Every field
	// on it is current, in protocol and identity-matched, so nothing above refuses it -- and it asks
	// Commander to run its own landing dwell while the stop underneath is not ready. Obeying it is
	// the timer-only disarm, and it is what a hold keyed on the publisher's `defer_disarm` would do.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, /*defer_disarm=*/false, /*disarm_ready=*/false);
		const Acceptance::Verdict verdict = commander.step();

		report("a_status_that_withdraws_the_deferral_without_a_stop_is_held_and_alarmed",
		       verdict.suppress_landing_disarm && verdict.alarm && !verdict.disarm_authorized
		       && verdict.state == Acceptance::STATE_EVIDENCE_FAULT,
		       "the deferral is a request the publisher can withdraw; the evidence for lifting the hold is not");
	}

	// The same withdrawal with the measurement itself gone: `landed` claimed, `disarm_ready` not
	// claimed, the sample unusable. This is the sharpest form of it, because the stock landing dwell
	// would run on a vehicle whose stop was never measured -- the one thing the stop criterion exists
	// to prevent.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, false, false);
		commander.status.speed_valid = false;
		commander.status.ground_speed_m_s = NAN;
		const Acceptance::Verdict verdict = commander.step();

		report("a_withdrawn_deferral_on_an_unmeasurable_stop_is_held_and_alarmed",
		       verdict.suppress_landing_disarm && verdict.alarm && !verdict.disarm_authorized
		       && !verdict.stop_evidence_valid,
		       "an unmeasurable stop is not a stop, whatever the status says the deferral is");
	}

	// Landed, the rollout asking to be waited for. The landing dwell is held off.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		const Acceptance::Verdict verdict = commander.step();

		report("an_accepted_session_holds_the_landing_disarm_while_the_rollout_asks",
		       verdict.state == Acceptance::STATE_LANDED_AWAITING_STOP && verdict.suppress_landing_disarm
		       && !verdict.disarm_authorized && !verdict.alarm,
		       "the parameter's dwell measures landed time; the rollout replaces that with a measured stop");
	}

	// The hold survives Mission completion. `_mission_in_progress` is Commander's, and a rollout that
	// is still running after the LAND item completes is still the same rollout.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();

		// The mission completes. The only thing that changes is a fact Commander keeps outside this
		// policy, so the verdict must be unmoved.
		commander.admit(Handshake::transactionFor(commander.local.identity, 0));
		const Acceptance::Verdict after_completion = commander.step();

		report("mission_completion_does_not_end_a_live_rollout",
		       after_completion.suppress_landing_disarm && after_completion.accepted
		       && after_completion.state == Acceptance::STATE_LANDED_AWAITING_STOP,
		       "the rollout outlives the LAND item; ending the hold there would disarm mid-rollout");
	}

	// A repeat request re-affirms rather than restarting. The acceptance time is what a session's
	// length is measured from, so a boundary that re-asks every cycle must not move it.
	{
		Commander commander{};
		commander.admit(Handshake::transactionFor(commander.local.identity, 0));
		commander.liveStatus();
		commander.step();
		const uint64_t accepted_us = commander.record.accepted_us;

		for (int i = 0; i < 20; ++i) {
			commander.admit(Handshake::transactionFor(commander.local.identity, 0));
			commander.step();
		}

		report("a_repeat_request_does_not_restart_the_session",
		       commander.record.accepted_us == accepted_us
		       && commander.record.state == Acceptance::STATE_AWAITING_TAKEOFF,
		       "a session whose start time follows its requester is a session with no start time at all");
	}

	// The finding this check exists for, driven through the production policy: a request from a
	// *different, earlier* attempt arriving while a later one is installed. The boundary re-asks every
	// cycle it waits, and the topic it re-asks on is latest-value, so the boundary's own attempt 33 can
	// still be sitting on the topic when the policy is holding attempt 99's installation -- one late
	// frame, one restarted requester, one publisher that reordered. The transaction ids differ and
	// nothing on either message says which is which, so a receiver that simply took the latest would
	// move the binding backwards onto a release it had already superseded.
	//
	// The reference is the production installation: transaction 99 is installed first, then 33 arrives.
	// The binding must still name 99, the refusal must be reported on the answer, and the session must
	// survive -- a refusal of a *request* is not an ending of the session.
	{
		Commander commander{};
		commander.admit(Handshake::transactionFor(commander.local.identity, 99), commander.local.identity, 99);
		commander.liveStatus();
		const Acceptance::Verdict installed = commander.step();

		commander.admit(Handshake::transactionFor(commander.local.identity, 33), commander.local.identity, 33);
		const Acceptance::Verdict reordered = commander.step();

		report("an_earlier_attempt_never_replaces_the_installed_release",
		       installed.accepted && commander.record.transaction_attempt == 99
		       && commander.record.transaction_id == Handshake::transactionFor(commander.local.identity, 99)
		       && reordered.transaction_refused
		       && commander.ack.refusal == Handshake::REFUSAL_TRANSACTION_ORDER
		       && reordered.accepted && reordered.state == Acceptance::STATE_AWAITING_TAKEOFF
		       && commander.record.transaction_attempt == 99     /* the binding did not move */
		       && commander.record.transaction_id == Handshake::transactionFor(commander.local.identity, 99),
		       "the id alone has no order, so an earlier attempt must not be adopted just for arriving later");
	}

	// The same pair read in the other order, so the check is about the ordering rule and not about the
	// two particular values: 33 first, then 99. The later attempt is adopted, which is what a boundary
	// that retried after a failure legitimately does.
	{
		Commander commander{};
		commander.admit(Handshake::transactionFor(commander.local.identity, 33), commander.local.identity, 33);
		commander.liveStatus();
		commander.step();

		commander.admit(Handshake::transactionFor(commander.local.identity, 99), commander.local.identity, 99);
		const Acceptance::Verdict advanced = commander.step();

		report("a_later_attempt_is_adopted",
		       advanced.accepted && commander.record.transaction_attempt == 99
		       && commander.record.transaction_id == Handshake::transactionFor(commander.local.identity, 99)
		       && commander.record.state == Acceptance::STATE_AWAITING_TAKEOFF,
		       "a requester that retries is asking for the same flight's release, so the binding follows the attempt forward");
	}

	// A transaction that is not the one the attempt it carries derives. Both fields are on the request
	// and neither can be checked without the other, so a fabricated id is refused at admission rather
	// than installed: the identity-and-attempt pair is what the boundary names its release by, and an id
	// that does not derive from the pair names nothing.
	{
		Commander commander{};
		const uint64_t fabricated = Handshake::transactionFor(commander.local.identity, 7);
		commander.admit(fabricated, commander.local.identity, 99);
		commander.liveStatus();
		const Acceptance::Verdict verdict = commander.step();

		report("a_transaction_that_does_not_derive_from_its_attempt_is_refused",
		       !verdict.accepted && verdict.state == Acceptance::STATE_NOT_ACCEPTED
		       && commander.ack.refusal == Handshake::REFUSAL_TRANSACTION_ORDER
		       && commander.record.transaction_id == 0,
		       "the id and the attempt have to agree, or the pair names no release at all");
	}

	// The ordinary re-ask, which is the case that must stay silent. The boundary re-publishes the same
	// transaction every cycle it waits, so this is the one request shape that arrives over and over --
	// and it must be neither an adoption nor a refusal, or the operator would be shown a fault on a
	// handshake that is behaving exactly as designed.
	{
		Commander commander{};
		commander.admit(Handshake::transactionFor(commander.local.identity, 5), commander.local.identity, 5);
		commander.liveStatus();
		commander.step();

		commander.admit(Handshake::transactionFor(commander.local.identity, 5), commander.local.identity, 5);
		const Acceptance::Verdict verdict = commander.step();

		report("a_re_ask_on_the_installed_transaction_is_neither_an_adoption_nor_a_refusal",
		       !verdict.transaction_refused && commander.ack.accepted
		       && commander.ack.refusal == Handshake::REFUSAL_NONE
		       && commander.record.transaction_attempt == 5
		       && commander.record.transaction_id == Handshake::transactionFor(commander.local.identity, 5)
		       && verdict.accepted,
		       "the boundary re-asks every cycle it waits; a fault reported on every one of them is not a fault");
	}

	// One mismatched message does not establish a session. The admission is the only way in, and a
	// status that claims a session is not one.
	{
		Commander commander{};
		commander.admitNothing();
		commander.liveStatus(true, true, false);
		const Acceptance::Verdict verdict = commander.step();

		report("a_status_claiming_a_session_does_not_establish_one",
		       verdict.state == Acceptance::STATE_NOT_ACCEPTED && !verdict.suppress_landing_disarm,
		       "the session is the one Commander admitted, not the one a topic declares");
	}
}

void checkBoundaryGoesQuiet()
{
	// The boundary asks once per cycle *while it is waiting*. The moment the release is installed it
	// stops -- so for the whole flight that matters, every cycle of the rollout and of the landing
	// that ends it, no request arrives at all.
	//
	// That is the ordinary case, not an edge: a request is the exception. Anything Commander reads off
	// a request has to survive the request stopping, or the session dies at the instant it becomes
	// useful. These checks drive that case, and they are what an earlier draft of this harness was
	// missing: it held the identity fixed and merely stopped admitting, which is not what production
	// did with a message it had not received.
	constexpr int kQuietCycles = 200;

	Commander commander = acceptedInFlight();
	// Landed and waiting: the rollout the boundary installed the release for, on the ground, deferring
	// the disarm until it has a measured stop. That is what the status says for the whole loop --
	// `defer_disarm` is the deferral the producer derives from its own `landed` and its own verdict
	// (`Phase5Rollout.cpp`), and a status that withdrew it without a stop ready would be the
	// contradiction `checkAcceptedSession` pins, not a healthy rollout.
	commander.local.landed = true;
	const Handshake::Identity before = commander.record.identity;
	recordValue("accepted_identity_boot_nonce", static_cast<double>(before.px4_boot_nonce));
	recordValue("accepted_identity_session_id", static_cast<double>(before.armed_session_id));

	bool stayed_accepted = true;
	bool ever_cleared = false;
	bool ever_alarmed = false;

	for (int cycle = 0; cycle < kQuietCycles; ++cycle) {
		commander.admitNothing();
		commander.liveStatus(true, /*defer_disarm=*/true, /*disarm_ready=*/false);
		const Acceptance::Verdict verdict = commander.step();

		stayed_accepted = stayed_accepted && verdict.accepted;
		ever_cleared = ever_cleared || verdict.clear_reason != Acceptance::CLEAR_NONE;
		ever_alarmed = ever_alarmed || verdict.alarm;
	}

	const Handshake::Identity after = commander.record.identity;
	const bool identity_intact = after.px4_boot_nonce == before.px4_boot_nonce
				     && after.armed_session_id == before.armed_session_id;

	recordValue("quiet_cycles", static_cast<double>(kQuietCycles));

	report("a_healthy_rollout_stays_accountable_after_the_boundary_stops_asking",
	       stayed_accepted && !ever_cleared && !ever_alarmed && identity_intact,
	       "the boundary asking is the exception; a ramp that stops asking is the ordinary flight");

	// A run of healthy live statuses is the case that has to be quiet. A missing status is a
	// different case, and it is meant to hold -- see `checkLostRolloutStatus`.
	report("the_boundary_going_quiet_is_not_read_as_a_reboot",
	       commander.record.clear_reason != Acceptance::CLEAR_REBOOT
	       && commander.record.state != Acceptance::STATE_CLEARED,
	       "an absent request is an absent request, not a changed boot");

	// And the property the whole handshake exists for. The stop completes, the rollout says so, and
	// the approval has to arrive -- which it cannot if the session died of silence first.
	commander.liveStatus(true, false, true);
	const Acceptance::Verdict ready = commander.step();

	report("a_stop_that_becomes_ready_after_the_boundary_stopped_asking_still_authorizes",
	       ready.accepted && ready.disarm_authorized && !ready.suppress_landing_disarm && !ready.alarm,
	       "the release is installed once and the landing comes much later; silence in between is normal");
}

void checkLostRolloutStatus()
{
	// A held rollout whose status stops. The disarm stays held and Commander says so on its own
	// authority -- the publisher may be the thing that stopped, so the supervision cannot depend on
	// it still running.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();
		commander.noStatus();
		const Acceptance::Verdict verdict = commander.step();

		report("a_missing_status_holds_the_disarm_and_alarms",
		       verdict.suppress_landing_disarm && verdict.alarm && !verdict.disarm_authorized
		       && verdict.state == Acceptance::STATE_EVIDENCE_FAULT,
		       "a supervision that needed its subject running to report its absence would report nothing");
	}

	// The same, with the status still on the topic but old.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();
		commander.now_us += Acceptance::kStatusMaxAgeUs + 1;
		const Acceptance::Verdict verdict = commander.step(0);

		report("a_stale_status_holds_the_disarm_and_alarms",
		       verdict.suppress_landing_disarm && verdict.alarm && !verdict.disarm_authorized,
		       "the age bound catches a publisher that stopped, which is a different fault to a refusal");
	}

	// A status from another build.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();
		commander.status.protocol_version = Acceptance::kStatusProtocolVersion + 1;
		const Acceptance::Verdict verdict = commander.step();

		report("a_foreign_protocol_status_is_not_accountable",
		       verdict.suppress_landing_disarm && verdict.alarm && !verdict.disarm_authorized,
		       "a build that changed the meaning of a field must not have it read as asking");
	}

	// A status about another flight that is *not* current. It is unaccountable, so it holds and
	// alarms -- and it must not end the session either. There is no reading of this message on which
	// it says anything about this flight, and "definite mismatch" is therefore not a category this
	// side has: a status naming another flight can be a publisher that restarted, is mid-rebuild or
	// is simply mislabelling, and none of those is evidence that the session held here is over. What
	// ends a session is either Commander's own local lifecycle -- the disarm, the rearm, and the
	// reboot that ends the record by ending the process that holds it -- or a message that identifies
	// this flight and reports its session over. Clearing on a stale identity left on a latest-value
	// topic is neither, and would end a live session every time the publisher hiccuped.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();

		commander.status.identity = identity(kBootNonce, kOtherSessionId);
		commander.status.timestamp = commander.now_us - Acceptance::kStatusMaxAgeUs - 1;
		const Acceptance::Verdict verdict = commander.step();

		report("an_unaccountable_status_naming_another_flight_holds_without_clearing",
		       verdict.suppress_landing_disarm && verdict.alarm && verdict.accepted
		       && verdict.state == Acceptance::STATE_EVIDENCE_FAULT,
		       "the hold stays because the session is Commander's; only a status that identifies "
		       "this flight and reports its session over, or Commander's own local lifecycle, ends it");
	}

	// The rollout's own stop-evidence alarm. It is already saying the stop cannot be measured; the
	// hold is the same hold and the alarm is Commander's own, raised once.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false, true);
		const Acceptance::Verdict verdict = commander.step();

		report("an_unmeasurable_stop_holds_the_disarm",
		       verdict.suppress_landing_disarm && verdict.alarm && !verdict.disarm_authorized
		       && verdict.state == Acceptance::STATE_EVIDENCE_FAULT,
		       "the publisher already refuses to approve; Commander must not fall back onto the timer");
	}

	// The alarm clears when the status comes back, so a recurrence is reported again rather than the
	// operator learning to ignore a latched one.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();
		commander.noStatus();
		const Acceptance::Verdict faulted = commander.step();
		commander.liveStatus(true, true, false);
		const Acceptance::Verdict recovered = commander.step();
		commander.noStatus();
		const Acceptance::Verdict again = commander.step();

		report("the_alarm_clears_when_the_status_returns",
		       faulted.alarm && !recovered.alarm && recovered.suppress_landing_disarm && again.alarm,
		       "a latched alarm is one the operator learns to ignore");
	}

	// The load-bearing one: no amount of a lost status produces an authorization. A hold that could
	// be waited out would be a timer, and a timer here disarms an aircraft whose stop was never
	// measured.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();
		commander.noStatus();

		bool ever_authorized = false;
		bool ever_released = false;

		for (int i = 0; i < 1000; ++i) {
			const Acceptance::Verdict verdict = commander.step(kSecondUs);

			if (verdict.disarm_authorized) { ever_authorized = true; }

			if (!verdict.suppress_landing_disarm) { ever_released = true; }
		}

		report("a_lost_status_never_becomes_a_timer_disarm",
		       !ever_authorized && !ever_released,
		       "1000 seconds of silence: the block has no way to end on its own, which is why it alarms");
		recordValue("seconds_held_without_a_status", 1000.0);
	}
}

// --- a stop this side cannot read -----------------------------------------------------------------
//
// The hold Commander keeps is a hold on a *measurement*. The accepted session suppresses the landing
// auto-disarm until the rollout says the vehicle has stopped, and the reason that is a safety behaviour
// rather than a delay is that the stop is measured. A status can be perfectly current, in protocol,
// about this flight, asking to be waited for and claiming nothing -- and carry no readable speed sample
// underneath it. The publisher's own `stop_evidence_alarm` is a summary of exactly that, and the argument
// that makes `defer_disarm` a summary this side may disagree with applies to it unchanged: the
// measurement is the sample, and re-reading the sample rather than the summary is the whole reason this
// policy is host-executable. Without that read the deferral is a block with no way to end whose ending is
// a measurement nobody is taking, and nobody is told -- which is a different failure from every one the
// alarm already covered, because in all of those the status itself was unaccountable.
//
// The line these checks draw is between "no measurement" and "a measurement that is not a stop yet". A
// vehicle still rolling above the bound is being measured and simply has not stopped; alarming on that
// would fire on every ordinary rollout and mean nothing. That is the same distinction the publisher's own
// alarm makes, and it has to be made here for the same reason: an alarm that fires on the ordinary case
// is one the operator learns to ignore.
void checkUnreadableStopEvidence()
{
	// The reviewed case in the shape the review states it: the status is current, so the status age says
	// nothing; the deferral is up, so the publisher is not handing the decision back; and the sample the
	// whole hold rests on expired half a second ago.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.status.speed_sample_us = commander.now_us - Acceptance::kSpeedSampleMaxAgeUs - 1;
		const Acceptance::Verdict verdict = commander.step();

		report("a_deferral_over_an_expired_sample_holds_the_disarm_and_alarms",
		       verdict.suppress_landing_disarm && verdict.alarm && !verdict.disarm_authorized
		       && verdict.state == Acceptance::STATE_EVIDENCE_FAULT,
		       "a hold whose only exit is a measurement that is not being taken has to reach the operator");
	}

	// Every way the sample can be unreadable, on that same deferring status. The publisher said the
	// vehicle is down, deferred the decision and raised nothing of its own; this side reads the sample
	// rather than taking the publisher's silence about it as the answer.
	//
	// `approval_bound` is asserted *true* throughout, and that is the point of the shape rather than an
	// aside: this status names the release this session installed, so `approval_refused` -- the fault
	// that already existed -- is false and the alarm here cannot be coming from it. What is missing is
	// the measurement under the claim, and nothing else, so the alarm can only be the new reading.
	{
		const auto is_a_fault = [](Commander &commander) {
			const Acceptance::Verdict verdict = commander.step();
			return verdict.suppress_landing_disarm && verdict.alarm && !verdict.disarm_authorized
			       && verdict.approval_bound && !verdict.stop_evidence_valid
			       && verdict.state == Acceptance::STATE_EVIDENCE_FAULT;
		};

		// No stamp on the sample at all, which is what a caller that fills in the fields it knows and
		// leaves the stamp default sends.
		Commander unstamped = acceptedInFlight();
		unstamped.local.landed = true;
		unstamped.liveStatus(true, true, false);
		unstamped.status.speed_sample_us = 0;
		const bool no_stamp = is_a_fault(unstamped);

		// A stamp from the future: two clocks rather than freshness, and not a measurement of now.
		Commander ahead = acceptedInFlight();
		ahead.local.landed = true;
		ahead.liveStatus(true, true, false);
		ahead.status.speed_sample_us = ahead.now_us + kSecondUs;
		const bool from_the_future = is_a_fault(ahead);

		// The estimator said it could not measure, and said so the way the topic says it.
		Commander invalid = acceptedInFlight();
		invalid.local.landed = true;
		invalid.liveStatus(true, true, false);
		invalid.status.speed_valid = false;
		invalid.status.ground_speed_m_s = NAN;
		const bool not_measured = is_a_fault(invalid);

		// A sample handed over as valid with no value in it. `speed_valid` is the estimator's opinion of
		// the sample; a NaN underneath it is the topic's own token for a measurement that is not there,
		// and it must not be read as a stationary vehicle by way of a comparison that is false for it.
		Commander unvalued = acceptedInFlight();
		unvalued.local.landed = true;
		unvalued.liveStatus(true, true, false);
		unvalued.status.ground_speed_m_s = NAN;
		const bool no_value = is_a_fault(unvalued);

		// And the reviewed one again, so that all five are stated in one place.
		Commander expired = acceptedInFlight();
		expired.local.landed = true;
		expired.liveStatus(true, true, false);
		expired.status.speed_sample_us = expired.now_us - Acceptance::kSpeedSampleMaxAgeUs - 1;
		const bool timed_out = is_a_fault(expired);

		report("every_way_a_stop_sample_can_be_unreadable_is_held_and_alarmed",
		       no_stamp && from_the_future && not_measured && no_value && timed_out,
		       "a deferral with no measurable stop under it has no way to end, and the operator is the remedy");
	}

	// The other side of the line, and the one that has to stay quiet. A sample that is current, readable
	// and reports a vehicle that has not stopped yet is an ordinary rollout in progress.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.status.ground_speed_m_s = Acceptance::kStopSpeedM_s + 0.01f;
		const Acceptance::Verdict rolling = commander.step();

		report("a_speed_still_above_the_bound_is_a_hold_and_not_a_fault",
		       rolling.suppress_landing_disarm && !rolling.alarm && !rolling.disarm_authorized
		       && rolling.state == Acceptance::STATE_LANDED_AWAITING_STOP,
		       "a rollout that is being measured and has not stopped yet is the case the alarm must not name");

		// And a sample that is current and under the bound with the rollout simply not ready yet: the
		// deferral is a wait either way, and a wait is not a fault.
		commander.status.ground_speed_m_s = 0.f;
		commander.status.speed_sample_us = commander.now_us;
		const Acceptance::Verdict waiting = commander.step();

		report("a_settled_sample_short_of_the_dwell_is_a_hold_and_not_a_fault",
		       waiting.suppress_landing_disarm && !waiting.alarm && !waiting.disarm_authorized
		       && waiting.state == Acceptance::STATE_LANDED_AWAITING_STOP,
		       "the fault is a stop that cannot be read, not one the rollout has not finished measuring");
	}

	// The fault is a statement about this cycle, like every other reading here: a sample that comes back
	// current lifts it without approving anything, and a recurrence is reported again rather than the
	// operator learning to ignore a latched alarm.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.status.speed_sample_us = commander.now_us - Acceptance::kSpeedSampleMaxAgeUs - 1;
		const Acceptance::Verdict faulted = commander.step();
		commander.liveStatus(true, true, false);
		const Acceptance::Verdict recovered = commander.step();
		commander.status.speed_sample_us = commander.now_us - Acceptance::kSpeedSampleMaxAgeUs - 1;
		const Acceptance::Verdict again = commander.step();

		report("a_current_sample_lifts_the_fault_without_approving_anything",
		       faulted.alarm && recovered.suppress_landing_disarm && !recovered.alarm
		       && !recovered.disarm_authorized
		       && recovered.state == Acceptance::STATE_LANDED_AWAITING_STOP && again.alarm,
		       "the fault is re-made every cycle, so a recurrence is reported rather than remembered");
	}
}

void checkApprovalIsTheOnlyAuthorization()
{
	// The approval, and nothing else.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, false, true);
		const Acceptance::Verdict verdict = commander.step();

		report("a_matched_approval_is_the_only_authorization",
		       verdict.disarm_authorized && verdict.state == Acceptance::STATE_STOP_READY
		       && !verdict.suppress_landing_disarm && !verdict.alarm,
		       "the approval is the rollout's, and Commander acts on it through the ordinary disarm");
	}

	// An approval from another flight, on both routes it can arrive by. A current foreign status is
	// definite, so it ends the session rather than holding it; a stale one is unaccountable, so it
	// holds with an alarm. The two routes disagree about almost everything -- and agree, which is the
	// point, that neither of them authorizes a disarm.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, false, true);
		commander.step();
		commander.status.identity = identity(kBootNonce, kOtherSessionId);
		const Acceptance::Verdict current_foreign = commander.step();

		Commander stale_commander = acceptedInFlight();
		stale_commander.local.landed = true;
		stale_commander.liveStatus(true, false, true);
		stale_commander.step();
		stale_commander.status.identity = identity(kBootNonce, kOtherSessionId);
		stale_commander.status.timestamp = stale_commander.now_us - Acceptance::kStatusMaxAgeUs - 1;
		const Acceptance::Verdict stale_foreign = stale_commander.step();

		report("an_approval_from_another_flight_does_not_authorize",
		       !current_foreign.disarm_authorized && !stale_foreign.disarm_authorized
		       && stale_foreign.suppress_landing_disarm,
		       "a stopped session's last approval is exactly what a latest-value topic would hand back");
	}

	// An approval carrying the publisher's own stop-evidence alarm.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, false, true, true);
		const Acceptance::Verdict verdict = commander.step();

		report("an_approval_alongside_the_stop_evidence_alarm_does_not_authorize",
		       !verdict.disarm_authorized && verdict.suppress_landing_disarm,
		       "the two fields disagree, and the disagreeing direction has to be the closed one");
	}

	// The approval names a release, and the naming is the whole of what makes it this flight's. The
	// rollout's stop is a bool on a latest-value topic: every release attempt on this boot writes it,
	// and what Commander reads is whatever was written last. The transaction and the arm cycle are
	// what tell this release from the one before it -- and both are needed, because a transaction is
	// derived from the flight's identity and so repeats across an arm cycle, while a generation
	// repeats across every attempt within one.
	{
		// Another release attempt on the same boot and the same session: the same flight, the same
		// armed generation, a different transaction. This is the replay the session identity cannot
		// catch, because both flights are the same flight.
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, false, true);
		commander.status.disarm_transaction_id = Handshake::transactionFor(identity(), 1);
		const Acceptance::Verdict replayed = commander.step();

		// The other half: the installed transaction, an arm cycle that is not this one. The
		// transaction matches exactly and the message is still not this flight's approval.
		Commander rearmed = acceptedInFlight();
		rearmed.local.landed = true;
		rearmed.liveStatus(true, false, true);
		rearmed.status.disarm_armed_generation = kGeneration + 1;
		const Acceptance::Verdict other_generation = rearmed.step();

		// And a status naming no release at all, which is what a publisher that never installed one
		// sends -- and what a caller that fills in `disarm_ready` and forgets the binding sends.
		Commander unbound = acceptedInFlight();
		unbound.local.landed = true;
		unbound.liveStatus(true, false, true);
		unbound.status.disarm_transaction_id = 0;
		unbound.status.disarm_armed_generation = 0;
		const Acceptance::Verdict unbounded = unbound.step();

		// None of them authorizes, and none of them falls through to the landing timer either: each
		// holds the disarm and raises the alarm, because `disarm_ready` was said and this side would
		// not act on it. That distinction is the operator's remedy -- wait, versus go and read the
		// rollout -- and it is also what keeps a refused approval from being a timer-only disarm.
		report("an_approval_for_another_release_or_arm_cycle_does_not_authorize",
		       !replayed.disarm_authorized && replayed.suppress_landing_disarm && replayed.alarm
		       && !replayed.approval_bound
		       && !other_generation.disarm_authorized && other_generation.suppress_landing_disarm
		       && other_generation.alarm && !other_generation.approval_bound
		       && !unbounded.disarm_authorized && unbounded.suppress_landing_disarm && unbounded.alarm
		       && !unbounded.approval_bound,
		       "the transaction alone repeats across an arm cycle and the generation alone repeats within one");

		// The same flight, one cycle later, with the installed release named correctly. The binding is
		// re-made from the topic every cycle, so a refusal is a statement about one message and never a
		// latch that closes the session it was asked about.
		commander.liveStatus(true, false, true);
		const Acceptance::Verdict recovered = commander.step();

		report("an_approval_that_names_the_installed_release_is_still_read_after_a_refusal",
		       recovered.disarm_authorized && recovered.approval_bound && recovered.stop_evidence_valid
		       && !recovered.suppress_landing_disarm && !recovered.alarm,
		       "a refused approval is not a closed session, or the operator's remedy would be a reboot");
	}

	// The stop underneath the approval, re-validated here rather than taken from the publisher's
	// summary of it. `disarm_ready` is a claim about a measurement and the measurement is the sample,
	// so a status can be perfectly fresh while the sample it rests on is not -- which is exactly the
	// gap the status age alone leaves open, and the one that would let a still-fresh `ready` from a
	// rollout that stopped measuring perform the disarm.
	{
		// A fresh status resting on a sample older than the bound the rollout itself holds it to.
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, false, true);
		commander.status.speed_sample_us = commander.now_us - Acceptance::kSpeedSampleMaxAgeUs - 1;
		const Acceptance::Verdict stale_sample = commander.step();

		// A stop nobody measured: no stamp on the sample at all.
		Commander unmeasured = acceptedInFlight();
		unmeasured.local.landed = true;
		unmeasured.liveStatus(true, false, true);
		unmeasured.status.speed_sample_us = 0;
		const Acceptance::Verdict no_sample = unmeasured.step();

		// The estimator said it could not measure, and said so the way the topic says it.
		Commander invalid = acceptedInFlight();
		invalid.local.landed = true;
		invalid.liveStatus(true, false, true);
		invalid.status.speed_valid = false;
		invalid.status.ground_speed_m_s = NAN;
		const Acceptance::Verdict invalid_speed = invalid.step();

		// Current, valid, and still moving: the sample sits exactly on the threshold, which is a
		// refusal -- the bound is strictly below it.
		Commander moving = acceptedInFlight();
		moving.local.landed = true;
		moving.liveStatus(true, false, true);
		moving.status.ground_speed_m_s = Acceptance::kStopSpeedM_s;
		const Acceptance::Verdict at_threshold = moving.step();

		// And the aircraft is not on the ground, whatever the rollout's own `landed` says.
		Commander airborne = acceptedInFlight();
		airborne.local.landed = true;
		airborne.liveStatus(true, false, true);
		airborne.status.landed = false;
		const Acceptance::Verdict not_landed = airborne.step();

		report("the_stop_is_revalidated_from_the_sample_the_approval_rests_on",
		       !stale_sample.disarm_authorized && stale_sample.suppress_landing_disarm && stale_sample.alarm
		       && !stale_sample.stop_evidence_valid
		       && !no_sample.disarm_authorized && no_sample.suppress_landing_disarm && no_sample.alarm
		       && !no_sample.stop_evidence_valid
		       && !invalid_speed.disarm_authorized && invalid_speed.suppress_landing_disarm
		       && invalid_speed.alarm && !invalid_speed.stop_evidence_valid
		       && !at_threshold.disarm_authorized && at_threshold.suppress_landing_disarm
		       && at_threshold.alarm && !at_threshold.stop_evidence_valid
		       && !not_landed.disarm_authorized && not_landed.suppress_landing_disarm
		       && not_landed.alarm && !not_landed.stop_evidence_valid,
		       "a fresh `disarm_ready` over a stale sample is the timer-only disarm wearing the approval's name");

		// The same message with the sample refreshed. Authorized, so what the checks above refused is
		// the sample and not the arrangement around it.
		commander.liveStatus(true, false, true);
		const Acceptance::Verdict refreshed = commander.step();

		report("the_same_approval_is_read_once_the_sample_is_current",
		       refreshed.disarm_authorized && refreshed.stop_evidence_valid && refreshed.approval_bound
		       && !refreshed.suppress_landing_disarm,
		       "the bound is on the sample, so a current sample is the whole of the difference");
	}

	// The stop the approval rests on is a claim about an *interval*, and the cycle that reads the
	// status cannot check it: `disarm_ready` is a bool, the sample underneath it is current, and a
	// readiness set across a stretch nobody observed is indistinguishable from one that was earned.
	// So the check runs end to end -- the production arbiter over a schedule that pauses inside the
	// dwell, and the readiness it produces fed to the production acceptance policy -- because the
	// claim under test is about what the pair does, not about either half alone. The two halves are
	// one arrangement: a refusal of the unearned readiness means nothing unless the same consumer
	// still reads an earned one, or the refusal is just a consumer that refuses everything.
	{
		Phase5Rollout::Inputs inputs{};
		inputs.enabled = true;
		inputs.armed = true;
		inputs.auto_enabled = true;
		inputs.landed = true;
		inputs.session_valid = true;
		inputs.session_matches = true;
		inputs.session_key = kGeneration;
		inputs.speed_valid = true;
		inputs.ground_speed_m_s = 0.f;
		inputs.stop_speed_m_s = Phase5Rollout::kStopSpeedM_s;
		inputs.stop_dwell_us = Phase5Rollout::kDefaultStopDwellUs;

		// A settled sample at t = 1 s, no cycle evaluated until t = 5 s, settled again. Each sample is
		// current on the cycle that reads it; nothing at all covers the four seconds between them.
		Phase5Rollout::State paused_rollout{};
		inputs.speed_sample_us = kSecondUs;
		const Phase5Rollout::Verdict first_measurement =
			Phase5Rollout::evaluate(inputs, kSecondUs, paused_rollout);
		inputs.speed_sample_us = 5 * kSecondUs;
		const Phase5Rollout::Verdict across_the_gap =
			Phase5Rollout::evaluate(inputs, 5 * kSecondUs, paused_rollout);

		Commander unearned = acceptedInFlight();
		unearned.local.landed = true;
		unearned.liveStatus(true, across_the_gap.defer_disarm, across_the_gap.disarm_ready,
				    across_the_gap.stop_evidence_alarm);
		const Acceptance::Verdict consumed = unearned.step();

		// The same rollout, evaluated at the cadence its own bound requires instead of across the
		// pause. The dwell is the same three seconds of settled ground speed and the readiness is
		// real, so this consumer has to read it.
		Phase5Rollout::State settled_rollout{};
		Phase5Rollout::Verdict earned{};

		for (uint64_t now = kCycleUs; now <= 5 * kSecondUs; now += kCycleUs) {
			inputs.speed_sample_us = now;
			earned = Phase5Rollout::evaluate(inputs, now, settled_rollout);
		}

		Commander earned_commander = acceptedInFlight();
		earned_commander.local.landed = true;
		earned_commander.liveStatus(true, earned.defer_disarm, earned.disarm_ready,
					    earned.stop_evidence_alarm);
		const Acceptance::Verdict authorized = earned_commander.step();

		// The two intervals the rollout itself reports, which is the whole of the difference the
		// consumer is being asked about: nothing measured across the gap, and the bound measured at
		// cadence. Recorded because they are the producer's own numbers rather than this harness's.
		recordValue("unearned_stop_dwell_us", static_cast<double>(across_the_gap.stop_dwell_elapsed_us));
		recordValue("earned_stop_dwell_us", static_cast<double>(earned.stop_dwell_elapsed_us));

		report("a_readiness_the_evidence_does_not_cover_never_reaches_the_disarm",
		       !first_measurement.disarm_ready && !across_the_gap.disarm_ready
		       && !consumed.disarm_authorized && consumed.suppress_landing_disarm && !consumed.alarm
		       && earned.disarm_ready
		       && earned.stop_dwell_elapsed_us >= Phase5Rollout::kDefaultStopDwellUs
		       && authorized.disarm_authorized && authorized.stop_evidence_valid
		       && !authorized.suppress_landing_disarm,
		       "a `ready` set over an interval nobody measured is the timer-only disarm wearing the approval's name");
	}

	// The same end-to-end shape for the other half of the interval's integrity. Here the readiness was
	// legitimately earned, and then the rollout consumed a sample stamped *behind* the one it had already
	// charged the interval to. That stamp is inside freshness and inside the previous sample's window, so
	// there is nothing about the sample itself for a consumer to refuse; what does not exist is the
	// interval the readiness would be a statement about, and the readiness is what Commander acts on.
	{
		Phase5Rollout::Inputs inputs{};
		inputs.enabled = true;
		inputs.armed = true;
		inputs.auto_enabled = true;
		inputs.landed = true;
		inputs.session_valid = true;
		inputs.session_matches = true;
		inputs.session_key = kGeneration;
		inputs.speed_valid = true;
		inputs.ground_speed_m_s = 0.f;
		inputs.stop_speed_m_s = Phase5Rollout::kStopSpeedM_s;
		inputs.stop_dwell_us = Phase5Rollout::kDefaultStopDwellUs;

		// To the bound at the cadence the bound requires, so the readiness is real before the stamp is
		// moved. What the consumer is being asked about is the sample after it, not the arrangement.
		Phase5Rollout::State rewound_rollout{};
		Phase5Rollout::Verdict earned{};

		for (uint64_t now = kCycleUs; now <= 5 * kSecondUs; now += kCycleUs) {
			inputs.speed_sample_us = now;
			earned = Phase5Rollout::evaluate(inputs, now, rewound_rollout);
		}

		// A tenth of a second behind the sample the dwell consumed -- which is the last stamp the loop
		// above fed, `5 * kSecondUs` -- on the cycle after it.
		inputs.speed_sample_us = 5 * kSecondUs - 100'000;
		const Phase5Rollout::Verdict regressed =
			Phase5Rollout::evaluate(inputs, 5 * kSecondUs + kCycleUs, rewound_rollout);

		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, regressed.defer_disarm, regressed.disarm_ready,
				    regressed.stop_evidence_alarm);
		const Acceptance::Verdict consumed = commander.step();

		// The same rollout, one evaluation earlier, when the sample was still the newest one. It
		// authorizes, which is what makes the check above a statement about the regression rather than
		// about a consumer that refuses everything.
		Commander earned_commander = acceptedInFlight();
		earned_commander.local.landed = true;
		earned_commander.liveStatus(true, earned.defer_disarm, earned.disarm_ready,
					    earned.stop_evidence_alarm);
		const Acceptance::Verdict authorized = earned_commander.step();

		recordValue("regressed_stop_dwell_us", static_cast<double>(regressed.stop_dwell_elapsed_us));

		report("a_readiness_a_regressed_sample_cannot_carry_never_reaches_the_disarm",
		       earned.disarm_ready && !regressed.disarm_ready && regressed.stop_dwell_elapsed_us == 0
		       && !consumed.disarm_authorized && consumed.suppress_landing_disarm && !consumed.alarm
		       && authorized.disarm_authorized && authorized.stop_evidence_valid,
		       "the sample is current and the interval it would carry is not, so the readiness was never measured");
	}

	// An approval that lapses. Read once, it authorized; the flight then loses the status and the
	// authorization is withdrawn, which is what makes the Commander-side re-check load-bearing.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, false, true);
		const Acceptance::Verdict approved = commander.step();
		commander.noStatus();
		const Acceptance::Verdict lapsed = commander.step(kSecondUs);

		report("the_approval_is_withdrawn_when_the_status_lapses",
		       approved.disarm_authorized && !lapsed.disarm_authorized && lapsed.suppress_landing_disarm,
		       "the disarm decision is re-made every cycle; an approval is a statement about this one");
	}

	// An approval read before takeoff. `disarm_ready` on a flight that has not started its takeoff
	// roll is not an approval of anything -- and it must not hold the preflight policy either, since
	// that policy has a reason and a parameter of its own and an accepted session has no business
	// reaching into it.
	{
		Commander commander{};
		commander.admit(Handshake::transactionFor(commander.local.identity, 0));
		commander.liveStatus();
		commander.step();
		commander.admitNothing();
		commander.local.landed = true;
		commander.liveStatus(true, false, true);
		const Acceptance::Verdict verdict = commander.step();

		report("an_approval_before_takeoff_neither_authorizes_nor_holds",
		       !verdict.disarm_authorized && !verdict.suppress_landing_disarm
		       && verdict.state == Acceptance::STATE_AWAITING_TAKEOFF,
		       "the accepted-session rules only ever touch the post-takeoff landing auto-disarm");
	}
}

// One run of a message-driven end condition: how many cycles it took to end the session, and what the
// policy did while the condition was standing. The two flags are what separate "the end was confirmed"
// from "the hold was dropped on the way", which is the whole of the difference the confirmation window
// makes -- and the reason the checks below are not satisfied by a clear alone.
struct EndRun {
	bool held_while_confirming{false};     // the first cycle held the disarm and alarmed
	bool released_while_confirming{false}; // a cycle before the clear was neither holding nor alarming
	bool cleared_on_a_clear{false};        // the run ended with a clear reason recorded
	int cycles{0};                         // cycles driven, the clear included
};

// Drive whatever condition is currently on `status` until the session ends or `max_cycles` is spent.
//
// The status is re-stamped every cycle without being changed, which is what a live publisher does and
// what these runs are about: a run that let the message age would be measuring the freshness bound
// instead of what the message says. Nothing else about it moves, so the clear can only be the
// confirmation window running out.
EndRun runMessageEnd(Commander &commander, const int max_cycles)
{
	EndRun run{};

	for (int i = 0; i < max_cycles; ++i) {
		commander.status.timestamp = commander.now_us;
		const Acceptance::Verdict verdict = commander.step();
		run.cycles = i + 1;

		if (verdict.clear_reason != Acceptance::CLEAR_NONE) {
			run.cleared_on_a_clear = true;
			return run;
		}

		if (verdict.suppress_landing_disarm && verdict.alarm) {
			run.held_while_confirming = true;

		} else {
			run.released_while_confirming = true;
		}
	}

	return run;
}

// One run of a condition that must *not* end the session: how many cycles were driven, whether the
// session survived all of them, and what the hold did along the way.
//
// This exists because the failure mode these checks are about is silent. A policy that clears a live
// session on a message it cannot account for does not crash and does not report anything: it hands the
// landing back to the ordinary timer, and the flight that Phase 5 was suppressing the disarm for is
// disarmed before it has come to a stop. So the check has to assert the negative directly.
//
// The three facts are reported separately rather than collapsed, because they are not the same claim and
// the runs below need different ones:
//
//   * `ever_cleared` -- the session ended. This is the failure under test.
//   * `released_suppression` -- some cycle left the landing auto-disarm unheld. This is the *effect* of
//     that failure and the thing the flight actually experiences, so a run that cleared and reopened
//     within the window would still be caught by it.
//   * `alarm_every_cycle` -- the operator was told, every cycle. Only the runs whose own status is the
//     unaccountable input can require this: an unaccountable *geometry* verdict with a healthy status is
//     inert, because the geometry only decides admissions, so demanding an alarm there would be asserting
//     something the policy has no reason to do.
struct HoldRun {
	bool ever_cleared{false};
	bool released_suppression{false};
	bool alarm_every_cycle{true};
	int cycles{0};
};

// Drive a standing condition for `cycles` cycles and report what the hold did. Every cycle re-stamps the
// status the way a live publisher does, so nothing here is measuring a freshness bound by accident.
//
// That promise is about the whole status, which is why the speed sample is re-stamped with it and not
// only the topic's own timestamp. A publisher that is still publishing is publishing all of what it
// carries; re-stamping one field and letting the other age is not a live publisher, it is a publisher
// republishing a cached measurement -- a different scenario, and one this helper's callers are not
// asking about. Leaving them coupled made every run here also a test of the speed-sample bound, which
// none of these checks name: the standing conditions they drive are the identity, the geometry verdict
// and the session, and their comments say so ("the status stays healthy here on purpose"). A hold whose
// sample really has expired is the reviewed case, and it is stated on its own in
// `checkUnreadableStopEvidence` rather than arriving here as a side effect of the loop count.
//
// A cycle that clears is recorded and the run continues: the point is to see whether the clear happened
// at all, and a run that stopped at the first one would hide a later release.
HoldRun runHeld(Commander &commander, const int cycles)
{
	HoldRun run{};

	for (int i = 0; i < cycles; ++i) {
		commander.status.timestamp = commander.now_us;
		commander.status.speed_sample_us = commander.now_us;
		const Acceptance::Verdict verdict = commander.step();
		run.cycles = i + 1;

		if (verdict.clear_reason != Acceptance::CLEAR_NONE) {
			run.ever_cleared = true;
		}

		if (!verdict.suppress_landing_disarm) {
			run.released_suppression = true;
		}

		if (!verdict.alarm) {
			run.alarm_every_cycle = false;
		}
	}

	return run;
}

void checkSessionClearing()
{
	// Disarm ends it, with the reason recorded.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();
		commander.local.armed = false;
		const Acceptance::Verdict verdict = commander.step();

		report("a_disarm_clears_the_session",
		       verdict.state == Acceptance::STATE_CLEARED
		       && verdict.clear_reason == Acceptance::CLEAR_DISARM
		       && !verdict.suppress_landing_disarm && !verdict.disarm_authorized,
		       "the clear is Commander's own lifecycle fact, which is what makes it trustworthy");
	}

	// Rearm ends it, on the generation Commander itself counted.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();
		commander.local.armed_generation = kGeneration + 1;
		const Acceptance::Verdict verdict = commander.step();

		report("a_rearm_clears_the_session",
		       verdict.state == Acceptance::STATE_CLEARED
		       && verdict.clear_reason == Acceptance::CLEAR_REARM,
		       "the armed generation is the one fact about the flight no publisher can assert");
	}

	// The same rearm, on a cycle the boundary is also asking on -- which is what the boundary does on
	// every cycle it is waiting for the release, and therefore what a rearm on the ground actually
	// looks like. The clear has to be reported before anything is admitted, or the reason for it is
	// overwritten in the call that produced it and no operator ever reads it.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();

		// Armed again, and the new flight is already asking: a fresh session id, a fresh generation,
		// and a refusal-free request under a fresh transaction. It is also a *new* flight, so it has
		// not taken off -- the `have_taken_off` the session it replaces carried belongs to that
		// session, and carrying it into the next one would be the arming-generation mistake in another
		// costume. The vehicle is off the ground only in the sense that it is standing on it.
		const Handshake::Identity rearmed = identity(kBootNonce, kSessionId + 1);
		commander.local.armed_generation = kGeneration + 1;
		commander.local.landed = false;
		commander.local.have_taken_off = false;
		commander.admit(Handshake::transactionFor(rearmed, 0), rearmed);
		const Acceptance::Verdict cleared = commander.step();

		report("a_rearm_while_the_boundary_asks_still_reports_the_clear",
		       cleared.state == Acceptance::STATE_CLEARED
		       && cleared.clear_reason == Acceptance::CLEAR_REARM
		       && !cleared.accepted && !cleared.suppress_landing_disarm,
		       "the clear is an edge; an admission in the same cycle would erase it");

		// And the session that rearm opened is admitted on the next cycle, so the cycle spent
		// reporting the clear is a delay and not a refusal.
		//
		// It is admitted because the *landing geometry* names the new flight, and that is the whole of
		// how a new flight becomes admissible: the record was zeroed by the clear, so the binding falls
		// back to the independent topic, and the request is then judged against a flight this side
		// established rather than against the claim it arrived carrying. A publisher that moved the
		// geometry moves the flight; a request that merely asserts one does not.
		commander.geometry.identity = rearmed;
		commander.liveStatus(true, false, false);
		const Acceptance::Verdict admitted = commander.step();

		report("the_session_the_rearm_opened_is_admitted_on_the_next_cycle",
		       admitted.accepted
		       && admitted.clear_reason == Acceptance::CLEAR_NONE
		       && admitted.state == Acceptance::STATE_AWAITING_TAKEOFF,
		       "the admission waits a cycle for the clear to be reported, and no longer");
	}

	// A different boot on the landing-geometry topic. In production a reboot reaches this policy in two
	// ways and they are not the same claim:
	//
	//   * the process restarted, in which case the record went with it -- there is nothing left to clear,
	//     so there is no branch to reach and no test that could drive one;
	//   * the topic names another boot while a session is held, which is what this drives.
	//
	// The second is the only one a branch could ever have been reached on, and it must not end the
	// session. A verdict that disagrees about the boot is a verdict about a flight this side never
	// admitted, because the identity the record is bound to is the boot *and* the armed session id
	// together and the id alone restarts at one on every process. Acting on it would hand the landing to
	// the ordinary timer on the strength of a message that is not about this flight.
	//
	// The status stays healthy here on purpose, so what this run isolates is the geometry verdict alone:
	// the session is untouched, the hold is untouched, and two hundred cycles -- ten times the
	// confirmation window -- produce no clear and no release. `alarm_every_cycle` is deliberately not
	// asserted: the geometry topic decides admissions and says nothing about the rollout, so with a
	// healthy status there is nothing here for the operator to act on.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();

		commander.geometry.identity = identity(kOtherBootNonce, kSessionId);
		const HoldRun run = runHeld(commander, 200);

		report("a_foreign_boot_never_ends_a_live_session",
		       run.cycles == 200 && !run.ever_cleared && !run.released_suppression
		       && commander.record.state == Acceptance::STATE_LANDED_AWAITING_STOP
		       && commander.record.clear_reason == Acceptance::CLEAR_NONE
		       && commander.record.identity.matches(identity()),
		       "a verdict that disagrees about the boot is about a flight this side never admitted, so it is never acted on");
	}

	// The same topic, still publishing and reporting its own sample unmeasurable. It is the case a
	// reader that only aged its inputs would read as fresh, and it is the case the reboot evidence used
	// to be sourced from when the check was weaker. It must be as far from ending a session as a
	// verdict that never arrived.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();

		commander.geometry_valid = false;
		const HoldRun run = runHeld(commander, 200);

		report("an_invalid_geometry_verdict_never_ends_a_live_session",
		       run.cycles == 200 && !run.ever_cleared && !run.released_suppression
		       && commander.record.clear_reason == Acceptance::CLEAR_NONE
		       && commander.record.identity.matches(identity()),
		       "a publisher that keeps publishing and refuses its own sample is not evidence about which process this is");
	}

	// And the topic that stopped. The stamps stand still, so the verdict goes stale on its own; a
	// rebooting publisher is exactly this for the length of the reboot, and the flight is in the air
	// throughout it.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();

		commander.geometry_publishing = false;
		const HoldRun run = runHeld(commander, 200);

		report("a_stale_geometry_verdict_never_ends_a_live_session",
		       run.cycles == 200 && !run.ever_cleared && !run.released_suppression
		       && commander.record.clear_reason == Acceptance::CLEAR_NONE
		       && commander.record.identity.matches(identity()),
		       "a publisher that stopped publishing is a gap in supervision, not a reboot this side may act on");
	}

	// A persistent mismatch: a current, in-protocol status that names another flight, re-stamped every
	// cycle so it is never the *freshness* bound being measured. It says nothing about this flight, so
	// there is no amount of time it can stand for that would make it evidence about this flight: it
	// holds, it alarms, and it never ends the session -- however long it runs.
	//
	// This is the regression that matters most, because the failure it guards against is silent. A
	// policy that clears here does not report anything: it releases the landing auto-disarm back to the
	// ordinary timer while the flight is still rolling, which is the exact failure Phase 5 exists to
	// prevent. Note that the status is *not* aged: `runHeld` re-stamps it, so nothing about this run is
	// a freshness test and the only thing that could clear it is the policy's own reading of it.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();
		commander.status.identity = identity(kBootNonce, kOtherSessionId);

		const HoldRun run = runHeld(commander, 200);

		report("a_persistent_mismatch_holds_and_alarms_without_ending_the_session",
		       run.cycles == 200 && !run.ever_cleared && !run.released_suppression
		       && run.alarm_every_cycle
		       && commander.record.state == Acceptance::STATE_EVIDENCE_FAULT
		       && commander.record.clear_reason == Acceptance::CLEAR_NONE
		       && commander.record.identity.matches(identity()),
		       "a status naming another flight cannot become evidence about this one by standing longer; it is held and alarmed indefinitely");
	}

	// The mismatch case with the identity field empty, which is the shape a publisher that has not
	// filled its own fields in produces and therefore the most likely one in the field. Same answer, and
	// for the same reason: it says nothing about this flight.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();
		commander.status.identity = Handshake::Identity{};

		const HoldRun run = runHeld(commander, 200);

		report("a_zero_identity_status_never_ends_a_live_session",
		       run.cycles == 200 && !run.ever_cleared && !run.released_suppression
		       && run.alarm_every_cycle
		       && commander.record.identity.matches(identity()),
		       "an all-zero identity names no flight at all, so it cannot be a statement that another one is flying");
	}

	// An accountable status that says the rollout session has ended. The same window, the same hold
	// until it has run out, and the reason is the other one a message may end a session with.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();
		commander.liveStatus(false, false, false);

		const EndRun run = runMessageEnd(commander, 200);
		const int minimum_cycles = static_cast<int>(Acceptance::kSessionEndConfirmUs / kCycleUs);

		report("leaving_phase5_clears_the_session",
		       run.cleared_on_a_clear && run.cycles >= minimum_cycles && run.cycles <= minimum_cycles + 2
		       && commander.record.clear_reason == Acceptance::CLEAR_LEFT_PHASE5
		       && run.held_while_confirming && !run.released_while_confirming,
		       "a rollout that has ended must not go on holding a disarm for a flight it left -- nor end one on a single frame");
	}

	// The negative that makes the two above safe, and the reason the window exists at all: one
	// mismatched message is not a lifecycle. A publisher mid-rebuild, one that restarted, or one that
	// published the wrong session id for a single cycle all produce exactly one such sample, and a
	// session ended on one of them would end the suppression this side exists to hold.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();

		commander.status.identity = identity(kBootNonce, kOtherSessionId);
		const Acceptance::Verdict mismatch = commander.step();

		commander.liveStatus(true, true, false);   // the publisher comes back
		const Acceptance::Verdict recovered = commander.step();

		report("a_single_mismatched_message_does_not_end_the_session",
		       mismatch.accepted && mismatch.suppress_landing_disarm && mismatch.alarm
		       && recovered.accepted && recovered.clear_reason == Acceptance::CLEAR_NONE
		       && commander.record.identity.matches(identity()),
		       "one sample off a latest-value topic is not a lifecycle, and the alarm is how the operator hears about it");
	}

	// The negative that makes the two above safe: an unaccountable status never clears. A stale,
	// missing or foreign-protocol message is indistinguishable from "nothing is being said", and
	// clearing on it would end a live session every time the publisher hiccuped.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);
		commander.step();

		commander.noStatus();
		const Acceptance::Verdict missing = commander.step();
		commander.status.received = true;
		commander.status.timestamp = commander.now_us;
		commander.status.protocol_version = Acceptance::kStatusProtocolVersion + 1;
		commander.status.session_active = false;
		const Acceptance::Verdict foreign = commander.step();

		report("an_unaccountable_status_never_clears_the_session",
		       missing.accepted && missing.state == Acceptance::STATE_EVIDENCE_FAULT
		       && foreign.accepted,
		       "only a local confirmation or a definite mismatch ends it; silence is neither");
	}

	// Once cleared, the stock path is back, and it stays back: the session is not re-established by
	// a status that claims one.
	{
		Commander commander = acceptedInFlight();
		commander.local.armed = false;
		commander.step();
		commander.liveStatus(true, true, true);
		const Acceptance::Verdict after = commander.step();

		report("a_cleared_session_returns_the_stock_path",
		       !after.accepted && !after.suppress_landing_disarm && !after.disarm_authorized
		       && after.state == Acceptance::STATE_CLEARED,
		       "a status that claims a session is not a session");
	}

	// Manual disarm, the kill switch and the emergency paths do not come through the approval. The
	// policy's authorization is a single bool that only a matched approval sets, so there is no path
	// from here to those, and this check pins that the policy never authorizes on its own.
	{
		Commander commander = acceptedInFlight();
		commander.local.landed = true;
		commander.liveStatus(true, true, false);

		bool authorized_without_an_approval = false;

		for (int i = 0; i < 500; ++i) {
			if (commander.step(kCycleUs).disarm_authorized) { authorized_without_an_approval = true; }
		}

		report("no_state_reaches_the_disarm_without_a_matched_approval",
		       !authorized_without_an_approval,
		       "500 cycles of a held rollout, and the approval is still only reachable from the message");
	}
}

// ---------------------------------------------------------------- the session that ends before takeoff

// An accepted session that never got as far as a takeoff, and the flight that follows it.
//
// The accepted window and the flying window are not the same window. A session is admitted at the
// ground-release boundary and then *waits*: the takeoff roll, the climb and the mission all happen
// after it. Everything that can end a Phase 5 session -- the operator aborting the alignment, the
// vehicle leaving the approved navigation chain, the disarm -- can therefore happen while the session
// is still waiting, and the policy has always been able to clear on the local lifecycle facts (a
// disarm, a rearm, a reboot) in that window.
//
// What it could not do is act on a *message* in that window, because the only message it read for an
// ending was bounded to after takeoff. `session_active` was treated as a statement about "a mode this
// flight has not entered yet" before takeoff, and so a session that was abandoned on the ground stayed
// accepted -- carrying a record that suppresses the landing auto-disarm of a flight that has not
// started, and that goes on suppressing it when that flight finally does take off. Nothing about the
// takeoff that follows such an exit belongs to Phase 5; the release it was admitted for was never
// taken, and the landing it ends with is an ordinary one.
//
// The bound was right and the message was wrong. Before takeoff `session_active` is false for a session
// that has closed *and* for one that has not latched yet, and the unlatched window is the ordinary
// state of the release: it is installed before the aircraft rolls and latches once the roll is under
// way. A status-only rule cannot tell those apart, so it would end the session at the boundary it was
// installed at. What can tell them apart is the landing session's own record -- `Idle` or `Invalid`
// under this flight's identity -- which states that the session closed rather than that nothing is
// happening. That is the evidence this section drives, and the four checks are its four sides: the
// record ends the session, the status alone does not, a session merely waiting does not, a record
// naming another flight does not. The fifth is the consequence -- the takeoff after such an exit is the
// stock path, armed and flying with the landing auto-disarm back in the caller's own dwell.
void checkSessionExitBeforeTakeoff()
{
	// The finding's own sequence, with the evidence the finding asks for: accepted at the boundary,
	// Commander armed and not having taken off, the rollout status saying this flight's session is not
	// live, and the landing session's record stating that the session has closed. Four seconds of it,
	// and the session has to end -- with its own reason, because "closed on the ground" and "the rollout
	// session ended" are different events and an operator auditing the flight is asking which happened.
	{
		Commander commander{};
		commander.admit(Handshake::transactionFor(commander.local.identity, 0));
		commander.liveStatus();
		const Acceptance::Verdict admitted = commander.step();
		commander.admitNothing();

		commander.local.landed = true;
		commander.liveStatus(false, false, false);
		commander.liveSession(static_cast<uint8_t>(runwaytakeoff::LandingSession::State::Idle));

		const int minimum_cycles = static_cast<int>(Acceptance::kSessionEndConfirmUs / kCycleUs);
		const EndRun run = runMessageEnd(commander, 4 * minimum_cycles);

		// The first two terms are the staging, not the policy: the session has to have been admitted,
		// and this Commander has to be one that has not taken off. Reported in the same check because a
		// run that did not stage the case is not a run that may pass it.
		report("a_session_that_ends_before_takeoff_is_not_still_accepted",
		       admitted.accepted && !commander.local.have_taken_off
		       && run.cleared_on_a_clear && run.cycles >= minimum_cycles && run.cycles <= minimum_cycles + 2
		       && commander.record.clear_reason == Acceptance::CLEAR_SESSION_ENDED
		       && !Acceptance::inSession(commander.record.state),
		       "a current, identity-matched record saying no session is open, and the session has to be "
		       "over -- not held until a takeoff that may make it load-bearing");
	}

	// The same four seconds of the same status with no record behind it, which is the case the bound on
	// `session_active` was there for and the reason the record had to be added rather than the bound
	// simply lifted. The aircraft is on the runway waiting for a handoff that has not been accepted yet:
	// `session_active` is false because the session has not latched, not because it has closed, and a
	// policy that read the field as an ending would end the session at the boundary it was installed at.
	// Nothing about this run is unaccountable, so nothing here is the alarm path either -- the assertion
	// is that the session is still standing.
	{
		Commander commander{};
		commander.admit(Handshake::transactionFor(commander.local.identity, 0));
		commander.liveStatus();
		const Acceptance::Verdict admitted = commander.step();
		commander.admitNothing();

		commander.local.landed = true;
		commander.liveStatus(false, false, false);
		commander.noSession();

		const int minimum_cycles = static_cast<int>(Acceptance::kSessionEndConfirmUs / kCycleUs);
		const EndRun run = runMessageEnd(commander, 4 * minimum_cycles);

		report("a_silent_status_alone_does_not_end_a_session_before_takeoff",
		       admitted.accepted && !commander.local.have_taken_off && !run.cleared_on_a_clear
		       && run.cycles == 4 * minimum_cycles
		       && Acceptance::inSession(commander.record.state)
		       && commander.record.state == Acceptance::STATE_AWAITING_TAKEOFF,
		       "the release is installed before the rollout latches, so a status that is not live yet is "
		       "the ordinary alignment and cannot be read as the session having ended");
	}

	// And the record that says the session exists but is still waiting: `Armed`, which is the state the
	// release is installed in and the state the whole alignment is spent in. This is the check that
	// pins the *state* rather than the `valid` flag: `valid` is false in exactly this state, so a reader
	// that took a record's `valid = false` as "no session is open" would end an accepted session on
	// every cycle the aircraft spent waiting on the runway -- the same failure the check above is about,
	// arriving by the other door.
	{
		Commander commander{};
		commander.admit(Handshake::transactionFor(commander.local.identity, 0));
		commander.liveStatus();
		const Acceptance::Verdict admitted = commander.step();
		commander.admitNothing();

		commander.local.landed = true;
		commander.liveStatus(false, false, false);
		commander.liveSession(static_cast<uint8_t>(runwaytakeoff::LandingSession::State::Armed));

		const int minimum_cycles = static_cast<int>(Acceptance::kSessionEndConfirmUs / kCycleUs);
		const EndRun run = runMessageEnd(commander, 4 * minimum_cycles);

		report("a_session_waiting_for_its_handoff_is_not_ended_by_a_silent_status",
		       admitted.accepted && !run.cleared_on_a_clear && Acceptance::inSession(commander.record.state)
		       && commander.record.state == Acceptance::STATE_AWAITING_TAKEOFF,
		       "`Armed` publishes valid=false, and a session waiting for its handoff is not a session "
		       "that has closed");
	}

	// A record that names another flight, in a state that would otherwise end this one. It is the same
	// refusal the status gets and for the same reason: a message about a flight this side never admitted
	// says nothing about this flight, and acting on it would take the landing auto-disarm out of Phase
	// 5's hands on the strength of a message that was never about this vehicle.
	{
		Commander commander{};
		commander.admit(Handshake::transactionFor(commander.local.identity, 0));
		commander.liveStatus();
		const Acceptance::Verdict admitted = commander.step();
		commander.admitNothing();

		commander.local.landed = true;
		commander.liveStatus(false, false, false);
		commander.liveSession(static_cast<uint8_t>(runwaytakeoff::LandingSession::State::Idle),
				      identity(kBootNonce, kOtherSessionId));

		const int minimum_cycles = static_cast<int>(Acceptance::kSessionEndConfirmUs / kCycleUs);
		const EndRun run = runMessageEnd(commander, 4 * minimum_cycles);

		report("a_record_from_another_flight_does_not_end_a_session",
		       admitted.accepted && !run.cleared_on_a_clear && Acceptance::inSession(commander.record.state),
		       "a session record naming a flight Commander never admitted is not evidence about the "
		       "flight Commander is holding");
	}

	// The path the finding asks for, on its own: the exit above, and then a takeoff. The vehicle arms
	// through it, flies, lands and stops, and the rollout -- a *live* one, still publishing a stop it has
	// measured -- asks to be waited for. None of that is Phase 5's business, because the session it would
	// have suppressed the disarm for ended before this flight began. The stock path is the assertion:
	// nothing suppressed, nothing authorized, and the caller's own landing dwell is what disarms.
	{
		Commander commander{};
		commander.admit(Handshake::transactionFor(commander.local.identity, 0));
		commander.liveStatus();
		commander.step();
		commander.admitNothing();

		commander.local.landed = true;
		commander.liveStatus(false, false, false);
		commander.liveSession(static_cast<uint8_t>(runwaytakeoff::LandingSession::State::Invalid));
		const EndRun exit = runMessageEnd(commander, 200);

		// The takeoff, the landing and the stop, on the same fixed release the session was admitted
		// under: an approval that would otherwise be matched and acted on.
		commander.local.have_taken_off = true;
		commander.local.landed = true;
		commander.liveStatus(true, true, true);
		const Acceptance::Verdict after = commander.step();

		report("a_takeoff_after_an_exit_before_takeoff_is_the_stock_path",
		       exit.cleared_on_a_clear && exit.cycles <= 200
		       && commander.record.clear_reason == Acceptance::CLEAR_SESSION_ENDED
		       && !after.accepted && !after.suppress_landing_disarm && !after.disarm_authorized
		       && after.state == Acceptance::STATE_CLEARED,
		       "an accepted session that ended before the flight took off must not govern the landing "
		       "of the takeoff that follows it");
	}
}

// ---------------------------------------------------------------- the preflight window

// The production `Hysteresis`, driven the way `handleAutoDisarm()` drives it. Nothing here is
// modelled: the type is the one the firmware runs, compiled from `src/lib/hysteresis/hysteresis.cpp`.
//
// The preflight branch is the one place where the stock behaviour and a legitimate alignment
// disagree. With `COM_SPOOLUP_TIME` 1 s and `COM_DISARM_PRFLT` 10 s the window is 11 s, and a Phase 3
// alignment that takes longer than 11 s is preempted by a timer that has nothing to do with it.
struct Preflight {
	systemlib::Hysteresis timer{false};
	uint64_t now_us{1'000'000};
	static constexpr uint64_t kSpoolupUs = 1'000'000;
	static constexpr uint64_t kPrfltUs = 10'000'000;
	static constexpr uint64_t kWindowUs = kSpoolupUs + kPrfltUs;

	// One cycle of the preflight branch as production writes it: the window is set, and the timer is
	// armed. When the alignment is provably active the window is *restarted* from this cycle.
	uint64_t step(const uint64_t advance_us, const bool alignment_active)
	{
		now_us += advance_us;
		timer.set_hysteresis_time_from(false, kWindowUs);

		if (alignment_active) {
			timer.set_state_and_update(false, now_us);
		}

		timer.set_state_and_update(true, now_us);
		return now_us;
	}

	bool fired() const { return timer.get_state(); }
};

void checkPreflightAlignmentWindow()
{
	// Measured, not assumed: the stock window fires at 11 s with no alignment running.
	{
		Preflight preflight{};
		uint64_t fired_at_us = 0;

		for (int i = 0; i < 2000; ++i) {
			preflight.step(100'000, false);

			if (preflight.fired() && fired_at_us == 0) { fired_at_us = preflight.now_us; }
		}

		recordValue("preflight_window_us", static_cast<double>(Preflight::kWindowUs));
		report("the_stock_preflight_window_preempts_a_long_alignment",
		       fired_at_us != 0 && fired_at_us - 1'000'000 <= Preflight::kWindowUs + 100'000,
		       "an 11 s timer against a longer alignment is the preemption step 9 has to answer for");
	}

	// With the alignment provably active the window does not run down: it is restarted every cycle,
	// for as long as the proof lasts.
	{
		Preflight preflight{};
		uint64_t fired_at_us = 0;

		for (int i = 0; i < 300; ++i) {   // 30 s of alignment
			preflight.step(100'000, true);
		}

		const uint64_t alignment_end_us = preflight.now_us;

		for (int i = 0; i < 2000; ++i) {
			preflight.step(100'000, false);

			if (preflight.fired() && fired_at_us == 0) { fired_at_us = preflight.now_us; }
		}

		report("a_provably_active_alignment_holds_the_window_open",
		       alignment_end_us > 11'000'000 && fired_at_us > alignment_end_us,
		       "30 s of alignment, and the preflight disarm did not fire during it");
		report("the_window_runs_down_once_the_alignment_stops",
		       fired_at_us != 0 && fired_at_us - alignment_end_us <= Preflight::kWindowUs + 100'000,
		       "the correction is bounded by the evidence: the ordinary window runs from the last valid cycle");
		recordValue("preflight_fired_after_alignment_us", static_cast<double>(fired_at_us - alignment_end_us));
	}

	// A proof that stops and starts again restarts the window rather than accumulating: there is no
	// budget being spent and none being banked.
	{
		Preflight preflight{};

		for (int i = 0; i < 200; ++i) { preflight.step(100'000, true); }   // 20 s
		const uint64_t stop_us = preflight.now_us;

		for (int i = 0; i < 50; ++i) { preflight.step(100'000, false); }   // 5 s idle
		const bool fired_during_gap = preflight.fired();
		const uint64_t gap_us = preflight.now_us - stop_us;

		report("a_stalled_alignment_restores_the_ordinary_window",
		       !fired_during_gap && gap_us == 5'000'000,
		       "5 s of silence is inside the 11 s window, so nothing fires -- and nothing was extended either");
	}
}

// ---------------------------------------------------------------- the boundary ordering

// Read a whole file into a std::string. The harness is given the two sources as command-line
// arguments so the paths stay in the Python driver, where the rest of the repository's paths live.
std::string readFile(const char *path)
{
	std::string text;
	FILE *file = std::fopen(path, "rb");

	if (file == nullptr) {
		return text;
	}

	char buffer[4096];
	size_t read = 0;

	while ((read = std::fread(buffer, 1, sizeof(buffer), file)) > 0) {
		text.append(buffer, read);
	}

	std::fclose(file);
	return text;
}

// Every occurrence of `needle`, in order. Used where the property is "for each of these", which a
// single `find` cannot express.
std::vector<size_t> allOf(const std::string &text, const char *needle)
{
	std::vector<size_t> found;

	for (size_t at = text.find(needle, 0); at != std::string::npos; at = text.find(needle, at + 1)) {
		found.push_back(at);
	}

	return found;
}

bool segmentHas(const std::string &text, const size_t from, const size_t to, const char *needle)
{
	if (from >= to || to > text.size()) {
		return false;
	}

	return text.substr(from, to - from).find(needle) != std::string::npos;
}

void checkBoundaryOrdering()
{
	const std::string mode_manager = readFile(g_mode_manager_path);
	const std::string commander = readFile(g_commander_path);

	if (mode_manager.empty() || commander.empty()) {
		report("the_boundary_sources_are_readable", false, "the harness was not given both sources");
		return;
	}

	report("the_boundary_sources_are_readable", true, nullptr);

	// The order inside the navigated takeoff path: the geometry gate, then the release handshake,
	// then the takeoff initialisation. A behavioural test of this would need the whole mode manager;
	// what is checkable, and what the property actually is, is that the release check sits between
	// the two, so nothing reaches `init()` from the geometry gate without passing it.
	{
		const std::vector<size_t> geometry_gate = allOf(mode_manager, "phase5_ground_release_blocked(now)");
		const std::vector<size_t> handshake = allOf(mode_manager, "!phase5_release_installed(now)");
		const std::vector<size_t> takeoff_init = allOf(mode_manager, "_runway_takeoff.init(now);");

		report("the_release_handshake_sits_between_the_geometry_gate_and_the_takeoff_roll",
		       !geometry_gate.empty() && !handshake.empty() && !takeoff_init.empty()
		       && geometry_gate.front() < handshake.front() && handshake.front() < takeoff_init.front(),
		       "the property is the ordering: no path from the geometry gate to init() skips the release");
	}

	// The load-bearing one for plan step 5, and the reason it is written as "for each" rather than
	// "there is one". The takeoff roll is reachable from two position-control modes -- the navigated
	// one and the no-navigator one that is selected when `_local_pos.xy_valid` is false -- so a
	// single check on the navigated path would leave the other door open. Every `init()` in the file
	// must be preceded by a release check that comes after the previous `init()`: that pairs each
	// door with its own guard and leaves no door unguarded.
	{
		const std::vector<size_t> handshake = allOf(mode_manager, "!phase5_release_installed(now)");
		const std::vector<size_t> takeoff_init = allOf(mode_manager, "_runway_takeoff.init(now);");

		bool every_door_is_guarded = !takeoff_init.empty() && handshake.size() >= takeoff_init.size();

		if (every_door_is_guarded) {
			size_t previous_init = 0;

			for (const size_t init_at : takeoff_init) {
				bool guarded = false;

				for (const size_t check_at : handshake) {
					if (check_at > previous_init && check_at < init_at) { guarded = true; }
				}

				every_door_is_guarded = every_door_is_guarded && guarded;
				previous_init = init_at;
			}
		}

		recordValue("takeoff_doors", static_cast<double>(takeoff_init.size()));
		report("every_takeoff_initialisation_is_guarded_by_its_own_release_check",
		       every_door_is_guarded,
		       "two position-control modes reach the takeoff roll; a guard on only one of them is not a guard");
	}

	// The hold the boundary waits under commands nothing. Every hold block -- there is one per door
	// -- sits inside the branch the release check guards, and publishes zero throttle with a neutral
	// wheel over an unmodified altitude, which is the frame the alignment and the geometry gate
	// already hold with. Waiting is therefore a state the aircraft stays in, not a manoeuvre.
	{
		const std::vector<size_t> handshake = allOf(mode_manager, "!phase5_release_installed(now)");
		const std::vector<size_t> takeoff_init = allOf(mode_manager, "_runway_takeoff.init(now);");

		bool every_hold_is_guarded = !handshake.empty();

		for (const size_t body_start : handshake) {
			// The body of this door's `if`: from the release check up to the `init()` it guards,
			// or -- for the last door -- to the end of the file.
			size_t body_end = mode_manager.size();

			for (const size_t init_at : takeoff_init) {
				if (init_at > body_start && init_at < body_end) { body_end = init_at; }
			}

			const size_t this_throttle = mode_manager.find("release_hold_longitudinal_sp", body_start);
			const size_t this_wheel = mode_manager.find("release_hold_runway_control", body_start);

			every_hold_is_guarded = every_hold_is_guarded
						&& this_throttle != std::string::npos && this_throttle < body_end
						&& this_wheel != std::string::npos && this_wheel < body_end
						&& segmentHas(mode_manager, body_start, body_end, ".throttle_direct = 0.f")
						&& segmentHas(mode_manager, body_start, body_end,
							      ".wheel_steering_neutral = true;");
		}

		recordValue("release_hold_blocks", static_cast<double>(handshake.size()));
		report("every_release_hold_commands_no_motion",
		       every_hold_is_guarded,
		       "a wait that might move the aircraft is not a wait, and every door has to hold the same way");
	}

	// Commander answers on every request it reads, so a refusal is published rather than left as
	// silence -- which is the only thing separating "Commander said no" from "Commander is not
	// running".
	{
		const size_t request_read = commander.find("_phase5_disarm_handshake_request_sub.copy(", 0);
		const size_t answer = commander.find("publish_phase5_handshake_ack(request.transaction_id", 0);

		report("commander_answers_every_request_it_reads",
		       request_read != std::string::npos && answer != std::string::npos && answer > request_read,
		       "an unanswered refusal is indistinguishable from a module that is not running");
	}

	// The answer is computed from the record the decision left behind, never from the request that
	// asked. This is the ordering the boundary acts on: an acceptance published *before* the decision
	// states an outcome that has not happened yet, and there is a cycle where the two disagree -- a
	// rearm or a reboot clears the session in the same call the request arrives on, the decision spends
	// that call reporting the clear, and an answer sent first would already have told the boundary the
	// release was installed. The boundary is the gate on the takeoff roll, so the flight would begin on
	// a release Commander never granted.
	{
		const size_t evaluated = commander.find("Acceptance::evaluate(_phase5_acceptance", 0);
		const size_t committed = commander.find("const bool committed = Acceptance::inSession", 0);
		const size_t answer = commander.find("publish_phase5_handshake_ack(request.transaction_id", 0);
		const size_t deferred = commander.find("Handshake::REFUSAL_DEFERRED", 0);

		report("commander_commits_the_session_before_it_answers_the_request",
		       evaluated != std::string::npos && committed != std::string::npos
		       && answer != std::string::npos && deferred != std::string::npos
		       && evaluated < committed && committed < answer,
		       "an admissible request whose acceptance did not commit has to be answered a deferral, not an acceptance");
	}

	// The handshake is serviced before either auto-disarm parameter is consulted and before the armed
	// check, because the boundary holds the aircraft until it is answered. An answer that depended on
	// `COM_DISARM_LAND` or `COM_DISARM_PRFLT` being non-zero would leave a vehicle configured with both
	// disabled waiting forever for a handshake this side never performed -- a takeoff closed by a
	// parameter that is not about the takeoff. And the session has to be supervised while disarmed
	// too, because `disarm()` is one of the ways it ends.
	{
		const size_t serviced = commander.find("phase5_update_acceptance(now)", 0);
		const size_t armed_check = commander.find("if (isArmed()) {", serviced == std::string::npos ? 0 : serviced);
		const size_t land_param = commander.find("_param_com_disarm_land.get() > 0 || _param_com_disarm_prflt.get() > 0",
					serviced == std::string::npos ? 0 : serviced);

		report("the_release_is_answered_independently_of_the_auto_disarm_parameters",
		       serviced != std::string::npos && armed_check != std::string::npos && land_param != std::string::npos
		       && serviced < armed_check && serviced < land_param,
		       "both auto-disarms off is a vehicle that still has to be told whether its release was installed");
	}

	// The approval is consumed through the ordinary disarm entry point, with the landing reason, and
	// with the flight and the *evidence* re-checked in the same branch: armed, landed, still accepted,
	// and the stop the approval rested on still holding on a freshly validated sample. The evidence is
	// in that list because `disarm_authorized` is a statement about a cycle, and the cycle that acts is
	// this one; a branch that consumed the bool without re-reading the sample underneath it would be
	// the timer-only disarm wearing the approval's name.
	{
		const size_t authorized = commander.find("phase5.disarm_authorized", 0);
		const size_t recheck = commander.find("const bool still_accepted = phase5.accepted;", 0);
		const size_t stopped = commander.find("const bool still_stopped = phase5.stop_evidence_valid", 0);
		const size_t disarm_call = commander.find("disarm(arm_disarm_reason_t::landing);", 0);
		const size_t guards = commander.find("if (still_armed && still_landed && still_accepted && still_stopped)", 0);
		const size_t next_branch = commander.find("} else if (auto_disarm_land_enabled && _have_taken_off_since_arming)",
					   0);

		report("the_approval_is_consumed_through_the_ordinary_disarm_entry_point",
		       authorized != std::string::npos && recheck != std::string::npos
		       && stopped != std::string::npos && guards != std::string::npos
		       && disarm_call != std::string::npos
		       && authorized < recheck && recheck < stopped && stopped < guards && guards < disarm_call
		       && (next_branch == std::string::npos || disarm_call < next_branch),
		       "armed, landed, session and the re-validated stop are all re-read between the approval and the disarm");
	}

	// Manual disarm, the kill switch and the emergency paths do not reach the Phase 5 approval. The
	// kill switch runs on its own hysteresis, outside the block the Phase 5 policy lives in, and
	// nothing between its condition and its `disarm()` call mentions the session -- so there is no
	// ordering of the two that could make it wait for one.
	{
		const size_t killed = commander.find("_auto_disarm_killed.set_state_and_update(_actuator_armed.kill", 0);
		const size_t kill_disarm = commander.find("disarm(arm_disarm_reason_t::kill_switch, true);", 0);

		report("the_kill_switch_disarm_does_not_pass_through_the_phase5_approval",
		       killed != std::string::npos && kill_disarm != std::string::npos
		       && killed < kill_disarm && !segmentHas(commander, killed, kill_disarm, "phase5"),
		       "the kill switch is a second timer in the same function and never consults the session");
	}

	// And the emergency path proper: `disarm()` is the one entry point, and the Phase 5 branch does
	// not add one of its own. A second `disarm(arm_disarm_reason_t::landing)` anywhere would be a
	// second route to the same act that this policy does not supervise.
	{
		const std::vector<size_t> landing_disarms = allOf(commander, "disarm(arm_disarm_reason_t::landing);");

		recordValue("landing_disarm_calls", static_cast<double>(landing_disarms.size()));
		report("there_is_one_automatic_landing_disarm",
		       landing_disarms.size() == 2,
		       "one for the Phase 5 approval, one for the stock landed dwell -- and no third");
	}
}

} // namespace

int main(int argc, char *argv[])
{
	if (argc >= 3) {
		g_mode_manager_path = argv[1];
		g_commander_path = argv[2];

	} else {
		std::printf("usage: %s <FixedWingModeManager.cpp> <Commander.cpp>\n", argv[0]);
		return 2;
	}

	checkReleaseAdmission();
	checkReleaseMatching();
	checkHandshakeProtocol();
	checkAcceptedSession();
	checkBoundaryGoesQuiet();
	checkLostRolloutStatus();
	checkUnreadableStopEvidence();
	checkApprovalIsTheOnlyAuthorization();
	checkSessionClearing();
	checkSessionExitBeforeTakeoff();
	checkPreflightAlignmentWindow();
	checkBoundaryOrdering();

	std::printf("VALUES begin\n");

	for (int i = 0; i < g_value_count; ++i) {
		std::printf("VALUE %s %.6f\n", g_values[i].name, g_values[i].value);
	}

	std::printf("VALUES end\n");
	std::printf("SUMMARY checks=%d failures=%d\n", g_checks, g_failures);
	std::fflush(stdout);
	return g_failures == 0 ? 0 : 1;
}
