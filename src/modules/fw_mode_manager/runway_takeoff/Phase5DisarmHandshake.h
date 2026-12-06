/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 *
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#pragma once

#include <cstdint>

namespace runwaytakeoff
{

/**
 * The release handshake between the Phase 5 ground-release boundary and Commander.
 *
 * Why the boundary has to ask at all
 * ----------------------------------
 * Commander is the only writer of the armed state, and it holds the landing auto-disarm. Phase 5
 * cannot suppress that disarm by asserting a session on a topic: an assertion is not an admission,
 * and a topic that claims a session is a topic any publisher -- including one left over from the
 * flight before -- can carry. So the session that Commander later suppresses on is one Commander
 * itself admitted, at a moment it can check, on evidence it can validate.
 *
 * The moment it checks is the Phase 5 ground-release boundary, the last point in the launch where
 * Commander is still the authority on whether this is a flight at all. The mode manager validates
 * the landing geometry first, then requests; Commander re-checks the geometry provenance against
 * its own view, its own armed lifecycle and its own armed generation, and answers on the same
 * transaction. The mode manager may only take the release once it has a matching acceptance, so a
 * native takeoff cannot begin on the strength of a request that was never admitted.
 *
 * Why the request carries a transaction
 * -------------------------------------
 * A request and its answer cross a topic, and a topic is latest-value: the answer a reader sees may
 * be the answer to a request it did not make, or the answer to a request made before the last
 * disarm. Every message therefore carries a transaction id, and both sides match on it before they
 * act. The id is derived deterministically from the identity of the session (boot nonce, armed
 * session id) and the attempt, so a retried request is the *same* transaction and a new attempt is a
 * different one -- that is what makes the protocol idempotent rather than merely repeated.
 *
 * What this type is not
 * ---------------------
 * It decides nothing about the rollout, the stop criterion, or the disarm itself. It answers two
 * questions -- "may this release be installed" and "is this release installed" -- and both are
 * total functions of values the caller passes in, with no PX4 headers, no uORB and no state. That is
 * what lets the boundary and the Commander-side acceptance be executed against each other on the
 * host rather than only read.
 */
class Phase5DisarmHandshake
{
public:
	// Mirrors `Phase5DisarmHandshakeRequest.msg` / `...Ack.msg`'s `PROTOCOL_VERSION`. A reader that
	// does not recognise the version refuses: a build whose meaning for a field changed must not have
	// its message read under the old meaning, and the direction of that refusal is the safe one.
	//
	// 2 added `attempt` to the request: the counter the transaction was derived from. The first
	// version's transaction was opaque, and that is the whole of what was wrong with it -- nothing on
	// the wire said whether the release a request named was the one being asked for now or an older
	// one replayed, so a receiver holding an installation had no fact with which to reject an
	// out-of-order request. The approved contract requires it to reject them. The counter is
	// published rather than recomputed because only the requester knows how many attempts it has
	// made; the transaction is then checked *against* it, so the two have to agree, and a request
	// whose id is not the id its own attempt derives is refused for that reason alone.
	//
	// 3 added `armed_since_us` to the answer: which arm cycle the acceptance was granted in, stamped
	// from Commander's own record of when it armed rather than from anything a requester can assert.
	// It is a version of its own because it is a new field a reader binds on, and because the
	// alternative for an older answer is not "less binding" but "unbindable": an answer that cannot
	// say which arm cycle it belongs to is an answer this side has nothing to hold it against, so a
	// build that read a stamped answer's fields under the previous meaning would install a release on
	// evidence it cannot place in time. The refusal direction is the safe one and it is the same rule
	// as above.
	static constexpr uint16_t kProtocolVersion = 3;

	// How current a request has to be for Commander to install on it. The request is published at a
	// release boundary the mode manager only reaches once per takeoff, so this is not a rate bound --
	// it is what stops a request that was queued behind a disarm from being admitted after it.
	static constexpr uint64_t kRequestMaxAgeUs = 1'000'000;

	// How current the acceptance has to be when the boundary reads it. The mode manager re-requests
	// every cycle it is waiting, so a live waiter always has a fresh answer; an answer that has gone
	// stale means the answering side stopped, and the release must not be taken on it.
	static constexpr uint64_t kAcceptMaxAgeUs = 1'000'000;

	// How current the landing-target verdict has to be for it to speak for the release being asked
	// for. Mirrors `kPhase5PlanMaxAgeUs`, which is the bound the release gate itself uses; the two
	// have to agree, because a release admitted on a verdict the gate would have refused is a release
	// admitted on geometry nothing else in the tree is acting on.
	static constexpr uint64_t kGeometryMaxAgeUs = 1'000'000;

	// Mirrors `Phase5LandingTarget.msg`'s `PROTOCOL_VERSION`. The verdict is read by two sides -- the
	// release gate and Commander -- and read *field by field*, so a build that took the fields of one
	// version under another version's meaning would be reading a geometry nobody derived. Version 1
	// and 2 differ in what the local pair below denotes (the frame, not the derivation), which is
	// exactly a change of meaning for a field a reader consumes; so the version is checked before any
	// field of the verdict is used, and a mismatch is a refusal rather than a best-effort read.
	static constexpr uint16_t kGeometryProtocolVersion = 2;
	// Why a request was not admitted. Ordered so that the operator-facing reasons a person would
	// check first come first; every value is distinct and every value has its own sentence below.
	enum Refusal : uint8_t {
		REFUSAL_NONE = 0,             // admitted; an acceptance carries this
		REFUSAL_NOT_RECEIVED = 1,     // nothing was read this cycle
		REFUSAL_PROTOCOL = 2,         // a build that speaks a different contract
		REFUSAL_NO_TRANSACTION = 3,   // a request that cannot be matched to an answer
		REFUSAL_NO_IDENTITY = 4,      // no boot nonce or no armed session: nothing to bind to
		REFUSAL_TIME = 5,             // unset, future, or older than the bound
		REFUSAL_NOT_ARMED = 6,        // Commander is not armed, or the generation moved
		REFUSAL_GEOMETRY = 7,         // no valid landing-target verdict for this flight
		REFUSAL_GEOMETRY_STALE = 8,   // the verdict is for this flight but no longer current
		// The request is admissible, and the acceptance it asks for has not been committed. Its own
		// value rather than "not admitted", because the two are different facts about different sides:
		// a refusal is Commander judging the request, and this is Commander's own record not having
		// moved yet -- a rearm or a reboot cleared the session in the same cycle the request arrived,
		// and the clear is an edge the operator has to be able to read. The boundary re-asks every
		// cycle it waits, so a deferral costs a cycle and is not a rejection.
		REFUSAL_DEFERRED = 9,
		// The request is older than the arm cycle it is being judged in. A request made before the
		// last arm edge is a request about the flight before it, and it is the one replay a fresh
		// identity cannot catch: the armed session id and the geometry can both still be the ones the
		// ended flight left behind.
		REFUSAL_BEFORE_ARM = 10,
		// The request names a release that is neither the one this side has installed nor a later
		// attempt at it. A session that is already accepted is bound to the release it was accepted
		// under, and that binding is the thing the landing approval is matched against, so it may not
		// be moved by a message that cannot show it is *later*. The installed binding stands and the
		// request is refused. This is the refusal the first version of the protocol could not express,
		// because its transaction carried no order: a replayed id and a current one were the same
		// message, and the only way to answer both was to absorb both.
		//
		// The cost is paid where it is cheapest. A requester that restarts inside one flight restarts
		// its attempt counter with it, so its next request is a lower attempt than the installation
		// this side holds and is refused, and the takeoff stays held with this reason reported rather
		// than proceeding on a release whose identity moved underneath it. That is the direction to
		// fail in: the alternative -- absorbing the lower attempt because it is the one that arrived
		// last -- is precisely the binding move this refusal exists to stop, and it is indistinguishable
		// here from a replay, because a replayed request and one from a restarted requester present the
		// same facts. There is no resynchronisation in the protocol, by design; the operator ends the
		// situation the way it began, by the arm cycle.
		REFUSAL_TRANSACTION_ORDER = 11,
	};

	// The identity of a flight, as both sides name it. Both fields are needed and neither is
	// sufficient: the armed session id is a per-process counter that restarts at one on every boot,
	// and the boot nonce is the only thing that tells two boots apart.
	struct Identity {
		uint64_t px4_boot_nonce{0};
		uint64_t armed_session_id{0};

		constexpr bool matches(const Identity &other) const
		{
			// A zero nonce or a zero session id is "not stated", never "the first one". Letting two
			// unstated identities match would make every message from an unplumbed publisher agree
			// with every flight.
			return px4_boot_nonce != 0 && armed_session_id != 0
			       && px4_boot_nonce == other.px4_boot_nonce
			       && armed_session_id == other.armed_session_id;
		}
	};

	// What the requesting side believes the flight is, plus the generation Commander stamps on its
	// answers. The generation is Commander's own count of arm cycles; the requester cannot know it
	// before it asks, which is exactly why the answer carries it back and the requester binds to it.
	//
	// `identity` is *this side's* name for the flight, never the request's claim. A caller that filled
	// it in from the request would make the identity test below a value compared with itself, which
	// agrees unconditionally and checks nothing; the caller is expected to bind it to its own record
	// or to an independent topic, and the host suites drive it that way.
	struct Flight {
		bool armed{false};
		Identity identity{};
		uint64_t armed_generation{0};

		// When this arm cycle began, on the same clock as `now_us`, or zero when the caller does not
		// state it. Not a replacement for the identity: it is the one fact about the flight that says
		// *when*, which is what a replayed request from an earlier cycle fails on even though
		// everything it names may still match.
		uint64_t armed_since_us{0};
	};

	// The request as read off the topic, with the caller doing the copying so this header stays free
	// of uORB. Deliberately small: everything the request says about *itself* is here, and everything
	// it would like to be believed about the world is not.
	struct RequestView {
		bool received{false};
		uint64_t timestamp{0};
		uint16_t protocol_version{0};
		uint64_t transaction_id{0};
		// Which attempt at this release the transaction was derived from. Zero is the first attempt
		// and is a legitimate value on a first request; what makes it usable is that the transaction
		// beside it has to be the one this counter derives, so an id and a counter that disagree are
		// refused rather than sorted out. See `attemptIsCoherent`.
		uint32_t attempt{0};
		Identity identity{};
	};

	// The landing-geometry verdict, as Commander reads it off the same topic the boundary validated
	// it from. Read rather than received: a request that vouched for its own geometry would be
	// evidence of nothing, so the side that installs the suppression is the side that checks.
	struct Geometry {
		bool received{false};    // a verdict has been read for this flight
		bool valid{false};       // the verdict's own answer about the geometry in it
		uint16_t protocol_version{0}; // which contract the verdict was written under
		Identity identity{};     // the flight the verdict was derived for
		uint64_t timestamp{0};   // when Commander last saw it published, on the same clock as `now_us`

		// The publisher's own stamp: when it derived the verdict. Carried next to the receipt time
		// rather than instead of it, because the two catch different faults and neither implies the
		// other. The receipt time catches a publisher that stopped. This one catches a verdict that
		// was derived before the flight it is being rested on began -- a subscriber that started
		// reading late, or a cached verdict handed back after a rearm, would otherwise be judged
		// current on the strength of when *this* side happened to read it.
		uint64_t source_timestamp{0};
	};

	// The answer as read off the topic. It repeats the transaction and the identity so that a
	// consumer can tell its own answer from the one the previous flight left on the topic, and
	// carries the refusal so a rejected release is reportable rather than only silent.
	struct AckView {
		bool received{false};
		uint64_t timestamp{0};
		uint16_t protocol_version{0};
		uint64_t transaction_id{0};
		Identity identity{};
		uint64_t armed_generation{0};
		// Which arm cycle Commander is answering in, on the same clock as `now_us`: the stamp it
		// armed on, echoed back so the requester can bind the installation to a moment rather than
		// only to a count. Zero means the answering side stated no arm cycle, which is a refusal
		// however the rest of the answer reads.
		//
		// It is here because the generation above cannot be checked by the side that receives it.
		// The generation is Commander's own count: it exists in `Flight` only because Commander reads
		// it from its own variable, and a requester has no source for it but this answer. Binding an
		// installation to a value that arrived *in the thing being validated* is binding it to itself
		// -- the comparison agrees whatever the vehicle has done since, and the only way out is a
		// fact the requester can read for itself. This is that fact: `vehicle_status.armed_time` is
		// written by Commander on the arm edge and published on a topic the handshake does not own,
		// so both sides read the same value from a source neither side's message can forge.
		uint64_t armed_since_us{0};
		bool accepted{false};
		uint8_t refusal{REFUSAL_NONE};
	};

	// The transaction id for one release attempt. Deterministic in the flight's identity and the
	// attempt, so that a request retried while the boundary waits is recognisably the *same*
	// transaction -- a repeated request must re-affirm the installation, not restart it -- while the
	// next attempt, or the next flight, is a different one.
	//
	// The mix is the 64-bit finalizer from SplitMix64: it is a bijection, cheap, and needs no state.
	// A hash collision across two flights on one boot would need two armed session ids that are
	// distinct by construction, so the id space is what makes collisions a non-question.
	static constexpr uint64_t transactionFor(const Identity &identity, uint32_t attempt)
	{
		uint64_t x = identity.px4_boot_nonce ^ (identity.armed_session_id * 0x9E3779B97F4A7C15ull)
			     ^ (static_cast<uint64_t>(attempt) * 0xBF58476D1CE4E5B9ull);
		x ^= x >> 30;
		x *= 0xBF58476D1CE4E5B9ull;
		x ^= x >> 27;
		x *= 0x94D049BB133111EBull;
		x ^= x >> 31;
		return x;
	}

	// Whether a request's transaction is the one its own attempt counter derives. This is the check
	// that turns the counter into a fact rather than a claim: a requester that names an id and a
	// counter that do not agree is stating two things that cannot both be true, and the pair is
	// refused instead of one of them being believed. `transactionFor` is deterministic and shared, so
	// a conforming requester always passes this and a fabricated id never does.
	static bool attemptIsCoherent(const Identity &identity, uint64_t transaction_id, uint32_t attempt)
	{
		return transaction_id != 0 && transaction_id == transactionFor(identity, attempt);
	}

	// Why a landing-geometry verdict may not be rested on, or `REFUSAL_NONE` when it may.
	//
	// One definition with two callers, and that is the point of it. The release gate installs the
	// suppression on this verdict, and Commander reads the same verdict to decide which process it is
	// looking at; if the second reader validated less than the first, it would be deriving a fact about
	// the flight from a message the first reader had already refused, and the two would disagree about
	// the same bytes. So both ask this, and it answers with the refusal rather than a bool so the
	// operator-facing reason survives being asked from either side.
	//
	// Six conditions and every one of them is needed:
	//   * something was read at all, and the verdict's own answer about the geometry in it;
	//   * the version it was written under, because the fields are read by name and a field whose
	//     meaning changed between versions is not a field this build can read;
	//   * the flight it was derived for -- a valid verdict from the flight before is still valid;
	//   * the two stamps that say when it was derived and when this side last saw it, because a verdict
	//     derived before the flight it is being rested on began describes a moment that has passed,
	//     however recently this side happened to read it.
	static Refusal geometryRefusal(const Geometry &geometry, const Identity &identity, uint64_t now_us,
				       uint64_t max_age_us = kGeometryMaxAgeUs)
	{
		if (!geometry.received || !geometry.valid) { return REFUSAL_GEOMETRY; }

		if (geometry.protocol_version != kGeometryProtocolVersion) { return REFUSAL_PROTOCOL; }

		if (!geometry.identity.matches(identity)) { return REFUSAL_GEOMETRY; }

		if (geometry.source_timestamp == 0 || now_us < geometry.source_timestamp
		    || now_us - geometry.source_timestamp > max_age_us) {
			return REFUSAL_GEOMETRY_STALE;
		}

		if (geometry.timestamp == 0 || now_us < geometry.timestamp
		    || now_us - geometry.timestamp > max_age_us) {
			return REFUSAL_GEOMETRY_STALE;
		}

		return REFUSAL_NONE;
	}

	// Whether Commander may install the release this request asks for, and if not, why not.
	//
	// Every branch is a refusal. What is being installed suppresses a safety behaviour, so the only
	// thing that may switch it on is a request this side can fully account for: read now, from this
	// build, about this flight, while armed in the generation that is asking, resting on a landing
	// verdict that is still valid and still current.
	static Refusal admitRequest(const RequestView &request, const Flight &flight,
				    const Geometry &geometry, uint64_t now_us,
				    uint64_t max_age_us = kRequestMaxAgeUs)
	{
		if (!request.received) { return REFUSAL_NOT_RECEIVED; }

		if (request.protocol_version != kProtocolVersion) { return REFUSAL_PROTOCOL; }

		if (request.transaction_id == 0) { return REFUSAL_NO_TRANSACTION; }

		if (request.identity.px4_boot_nonce == 0 || request.identity.armed_session_id == 0) {
			return REFUSAL_NO_IDENTITY;
		}

		if (request.timestamp == 0 || now_us < request.timestamp
		    || now_us - request.timestamp > max_age_us) {
			return REFUSAL_TIME;
		}

		// Commander's own lifecycle decides this, not the request's claim. The requester states what
		// it believes; the generation is what this side counted, and a request from before the last
		// arm edge is a request about a flight that has ended.
		if (!flight.armed || flight.armed_generation == 0) { return REFUSAL_NOT_ARMED; }

		// Strictly older than the arm cycle it is being judged in. The generation above cannot catch
		// this on its own: a request replayed from the flight before names a session id and a boot
		// nonce that a fresh boundary request names too, so the binding agrees and the only thing left
		// that says "the flight this was written for is over" is when this side armed. Zero means the
		// caller did not state the edge, and an unstated bound is not a check.
		if (flight.armed_since_us != 0 && request.timestamp < flight.armed_since_us) {
			return REFUSAL_BEFORE_ARM;
		}

		if (!flight.identity.matches(request.identity)) { return REFUSAL_NOT_ARMED; }

		// Every fact about the world this side can check, before the one fact about the message itself.
		// The order is deliberate: the conditions below decide whether this side is in a position to
		// act on a release at all, and the reason a person needs to read is the one about *that* --
		// unset, from the future, from before the arm cycle, no geometry -- rather than the shape of
		// the id. An id that is wrong and a flight that is not there are both refusals, and the
		// operator's next action follows from the second.
		const Refusal geometry_verdict = geometryRefusal(geometry, request.identity, now_us);

		if (geometry_verdict != REFUSAL_NONE) { return geometry_verdict; }

		// The request has to be internally consistent, and this is the check that makes the attempt
		// counter a fact rather than a claim. The transaction and the attempt are two names for the
		// same thing -- which release this is -- and they arrive as one message from one requester, so
		// a pair that disagrees is not a discrepancy to be resolved by preferring one field: it is a
		// statement that cannot be believed in either half. `transactionFor` is deterministic and
		// shared, so a conforming requester always passes this and a fabricated id never does.
		//
		// It is checked last because it is the only condition here that is about the message rather
		// than about the world, and because a request refused for an actionable reason -- no geometry,
		// a flight that is not armed -- is one the operator can do something about, while an id that
		// disagrees with its own counter points at a build that is wrong and nothing else is worth
		// reporting in its place.
		if (!attemptIsCoherent(request.identity, request.transaction_id, request.attempt)) {
			return REFUSAL_TRANSACTION_ORDER;
		}

		return REFUSAL_NONE;
	}

	// Whether the boundary may take the release: the answer is current, it is the answer to *this*
	// transaction, it is about this flight, it names the arm cycle this side is in, and it says yes.
	//
	// `flight` is the caller's own read of the vehicle -- the armed state and the arm-cycle stamp,
	// taken from the topic Commander writes and never from the answer being judged. It is the only
	// argument here that can contradict the answer, and without it there is nothing in this predicate
	// that an answer from an *ended* arm cycle would fail: everything else it carries about itself
	// (the boot, the session id, the transaction, the geometry) an ended cycle leaves behind intact,
	// because a disarm does not clear a publisher's topic.
	//
	// Note what is deliberately not here -- a fallback. There is no "assume admitted after a while",
	// because the thing waiting is a takeoff and the thing being assumed is permission Commander
	// never gave. A timeout keeps the release closed and reports; it does not open.
	static bool releaseInstalled(const AckView &ack, const Identity &identity, const Flight &flight,
				     uint64_t transaction_id, uint64_t now_us,
				     uint64_t max_age_us = kAcceptMaxAgeUs)
	{
		if (!ack.received || !ack.accepted || ack.refusal != REFUSAL_NONE) { return false; }

		if (ack.protocol_version != kProtocolVersion) { return false; }

		if (ack.transaction_id == 0 || ack.transaction_id != transaction_id) { return false; }

		if (!identity.matches(ack.identity)) { return false; }

		// An acceptance that is not stamped to a generation is not an acceptance this side can bind
		// to, for the same reason a request without one is not admissible.
		if (ack.armed_generation == 0) { return false; }

		// The arm cycle, which is the one thing here that cannot be settled by reading the answer.
		// All three conditions are needed. An unarmed vehicle has no arm cycle to install for; an
		// answer that states none cannot be placed in time, and an unstated bound is not a check; and
		// the one this side reads for itself has to be the one the answer names, or the acceptance
		// was granted in a cycle the vehicle has already left -- which a disarm inside one armed life
		// produces without moving any *name* on the topic.
		if (!flight.armed || flight.armed_since_us == 0 || ack.armed_since_us == 0) { return false; }

		if (ack.armed_since_us != flight.armed_since_us) { return false; }

		if (ack.timestamp == 0 || now_us < ack.timestamp || now_us - ack.timestamp > max_age_us) {
			return false;
		}

		return true;
	}

	// Whether an acceptance already installed still speaks for the flight in front of us. The
	// boundary re-reads this every cycle it holds the release, because the answer that opened the
	// release was read once and the flight can disarm underneath it.
	//
	// The binding here is the arm cycle the installation was granted in -- `installed_arm_since_us`,
	// which `releaseInstalled` has already cross-checked against this side's own read at the moment
	// it installed -- and not Commander's generation. The generation is deliberately absent, and its
	// absence is the fix rather than an omission: the only generation a boundary ever has is the one
	// the answer echoed back, so holding the installation against it compared the answer with itself
	// and agreed unconditionally, however long ago the cycle it described had ended. The arm cycle is
	// the same fact read from the other side -- `vehicle_status.armed_time` -- so it is the one form
	// of it that a boundary can check without trusting the answer it is checking.
	static bool installationHolds(const Identity &installed, uint64_t installed_arm_since_us,
				      const Flight &flight, uint64_t now_us, uint64_t installed_us,
				      uint64_t max_age_us = kAcceptMaxAgeUs)
	{
		if (!flight.armed) { return false; }

		// Stated on both sides, including the one this side recorded at install. An installation
		// whose arm cycle is missing -- because it was recorded from an answer that named none, or
		// because the vehicle is not stating one now -- is an installation nothing can be held
		// against, and it lapses rather than standing on a bound that cannot be read.
		if (installed_arm_since_us == 0 || flight.armed_since_us == 0) { return false; }

		if (flight.armed_since_us != installed_arm_since_us) { return false; }

		if (!flight.identity.matches(installed)) { return false; }

		if (installed_us == 0 || now_us < installed_us || now_us - installed_us > max_age_us) {
			return false;
		}

		return true;
	}

	// The stable snake_case token the operator-facing surfaces carry for a refusal. Never empty, so
	// a reader that knows none of these names still gets a name rather than an empty string.
	static const char *refusalToken(uint8_t refusal)
	{
		switch (refusal) {
		case REFUSAL_NONE: return "none";
		case REFUSAL_NOT_RECEIVED: return "not_received";
		case REFUSAL_PROTOCOL: return "protocol";
		case REFUSAL_NO_TRANSACTION: return "no_transaction";
		case REFUSAL_NO_IDENTITY: return "no_identity";
		case REFUSAL_TIME: return "time";
		case REFUSAL_NOT_ARMED: return "not_armed";
		case REFUSAL_GEOMETRY: return "geometry";
		case REFUSAL_GEOMETRY_STALE: return "geometry_stale";
		case REFUSAL_DEFERRED: return "deferred";
		case REFUSAL_BEFORE_ARM: return "before_arm";
		case REFUSAL_TRANSACTION_ORDER: return "transaction_order";
		default: return "unknown";
		}
	}

	// The operator-readable sentence for a refusal. Never empty, and distinct per refusal, because
	// these are the messages that tell a person which of the two systems to go and look at.
	static const char *refusalText(uint8_t refusal)
	{
		switch (refusal) {
		case REFUSAL_NONE: return "Phase 5 ground release admitted";
		case REFUSAL_NOT_RECEIVED: return "No Phase 5 release request has been received";
		case REFUSAL_PROTOCOL: return "Phase 5 release request came from an unrecognised protocol version";
		case REFUSAL_NO_TRANSACTION: return "Phase 5 release request carried no transaction to answer";
		case REFUSAL_NO_IDENTITY: return "Phase 5 release request carried no flight identity";
		case REFUSAL_TIME: return "Phase 5 release request is unset, from the future, or too old to act on";
		case REFUSAL_NOT_ARMED: return "Phase 5 release request does not match the current armed flight";
		case REFUSAL_GEOMETRY: return "Phase 5 release request rests on no valid landing geometry";
		case REFUSAL_GEOMETRY_STALE: return "Phase 5 landing geometry no longer describes the current flight";
		case REFUSAL_DEFERRED: return "Phase 5 release is admissible; the acceptance has not been committed yet";
		case REFUSAL_BEFORE_ARM: return "Phase 5 release request was written before the current arm cycle began";
		case REFUSAL_TRANSACTION_ORDER: return "Phase 5 release request names a release this side has not installed and cannot show is later";
		default: return "Phase 5 release refused for an unrecognised reason";
		}
	}
};

} // namespace runwaytakeoff
