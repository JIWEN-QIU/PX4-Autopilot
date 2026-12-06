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

#include "../fw_mode_manager/runway_takeoff/LandingSession.h"
#include "../fw_mode_manager/runway_takeoff/Phase5DisarmHandshake.h"
#include "../fw_mode_manager/runway_takeoff/Phase5Rollout.h"

namespace px4
{

/**
 * Commander's accepted Phase 5 session, and what it does to the landing auto-disarm.
 *
 * Why Commander keeps its own session
 * -----------------------------------
 * The landing auto-disarm is Commander's safety behaviour, and the thing that switches it off has to
 * be something Commander established rather than something it was told. A topic can say anything: a
 * publisher from the flight before, a build with a different meaning for the flag, a message that
 * simply stopped being refreshed. So the session here is the one Commander *admitted* through
 * `Phase5DisarmHandshake::admitRequest` at the ground-release boundary, bound to Commander's own arm
 * cycle, and it ends on Commander's own lifecycle rather than on a message.
 *
 * The consequence is the shape of the two decisions below, which are deliberately different:
 *
 *   * Suppression -- holding the landing auto-disarm off -- is a function of the *local* session.
 *     Once accepted, a rollout status that is missing, stale, from another protocol, or reporting a
 *     stop it cannot measure keeps the disarm blocked, and Commander raises its own alarm about it.
 *     It does not need a mode manager that is still running to be careful: the failure of the thing
 *     being supervised must not remove the supervision.
 *
 *   * The approval to disarm -- letting the auto-disarm *act* -- is a function of the *message*, and
 *     of the whole of it: a fresh, in-protocol, identity-matched `disarm_ready` that also names the
 *     release transaction and the arm cycle this session was admitted under, and that rests on a stop
 *     this side can re-validate. Nothing else authorizes a disarm, and in particular no timer and no
 *     fallback does. An approval that could be reached by waiting would be a disarm on a vehicle
 *     whose stop was never measured; an approval that could be reached by *echoing* would be a disarm
 *     on the strength of a number the publisher picked, which is why the transaction, the generation
 *     and the speed sample are all re-checked here rather than taken on the publisher's word.
 *
 * A message may end the local session in exactly one place, and what it takes to do so is not the same
 * question before takeoff as after it. After takeoff the rollout's own verdict is enough: a status
 * that names this flight and says its session is not live is a statement about a mode this flight has
 * *been* in, and it ends the session after `kSessionEndConfirmUs` of standing.
 *
 * Before takeoff the same field is not that statement. `session_active` is false for a session that is
 * merely not latched yet -- the window between arming and the accepted handoff, which is exactly the
 * window the release is installed in -- so clearing on it would end the session at the boundary it was
 * installed at, and end it for the ordinary case. What ends a session in that window is evidence that
 * the *session itself* has closed, which is a different thing from a view of it being inactive: the
 * landing session's own record, published by the mode manager, carrying the flight it belongs to and
 * the state that session is in. `Idle` and `Invalid` are the two states in which no session is open,
 * and they are reached by the ways a pre-takeoff session really ends -- the disarm, the operator
 * aborting, the vehicle leaving the approved navigation chain -- rather than by the absence of a
 * latched handoff, which is what `valid` being false would also mean. That is the whole reason the
 * record's *state* is read here and not its `valid` flag: a session merely waiting publishes
 * `valid = false` on every cycle of the alignment.
 *
 * Both endings are bounded *in time* as well: the condition has to stand continuously for
 * `kSessionEndConfirmUs` before anything is cleared. A single message is not a lifecycle: it is one
 * sample off a latest-value topic, and a publisher that restarted, that is mid-rebuild, or that has
 * simply published the wrong session id for one cycle would otherwise end a live session on it. Until
 * the condition has stood long enough the session is left open -- after takeoff as a hold *with* the
 * alarm, because a landed rollout whose session has ended and whose stop cannot be read is a block
 * with no way to end, and before takeoff as nothing more than the acceptance still standing, since
 * there is no suppression yet for the alarm to be about.
 *
 * A status that names *another* flight is not in that middle case at all, however accountable the
 * message is. It was, and the change is deliberate: an unaccountable status is evidence about this
 * side's ability to read the rollout, not about the rollout, so ending a session on one would trade a
 * live hold for the ordinary landing timer on the strength of a message that never mentioned this
 * flight. It holds and it alarms, like every other status this side cannot account for.
 *
 * Why a state, and not a bool
 * ---------------------------
 * Every question the operator asks about a suppressed auto-disarm -- why did it not disarm, why did
 * it disarm, is anything supervising this -- is a question about which of these the flight is in and
 * how it got there. A bool would answer all of them the same way.
 *
 * Host-executable on purpose, like the rest of the Phase 5 policy: no PX4 headers, no uORB, no
 * state, so the Commander-side decision can be driven against the real publisher's output rather
 * than read and hoped about.
 */
class Phase5DisarmAcceptance
{
public:
	// Where the accepted session is. `CLEARED` is separate from `NOT_ACCEPTED` on purpose: "this
	// flight had a session and it ended, because of X" is the operator's answer to "why did the
	// behaviour change", and a single not-accepted state would throw X away at the moment it is
	// most wanted.
	enum State : uint8_t {
		STATE_NOT_ACCEPTED = 0,      // no Phase 5 session has been admitted for this flight
		STATE_AWAITING_TAKEOFF = 1,  // admitted at ground release, still on the ground
		STATE_IN_FLIGHT = 2,         // admitted, flying, the rollout has not begun
		STATE_LANDED_AWAITING_STOP = 3, // landed, the rollout is asking to be waited for
		STATE_EVIDENCE_FAULT = 4,    // landed or flying, and the rollout status cannot be accounted for
		STATE_STOP_READY = 5,        // the rollout has approved a stop; the disarm may act
		STATE_CLEARED = 6,           // the session ended, for `clear_reason`
	};

	// Why the session ended. Every value is a local lifecycle fact except the two message-driven ends,
	// `CLEAR_LEFT_PHASE5` and `CLEAR_SESSION_ENDED`, which are what make this list more than "disarmed".
	//
	// The two are kept apart because they are different events with different evidence, and an operator
	// auditing why a landing auto-disarm was or was not suppressed is asking precisely which of the two
	// happened. `CLEAR_LEFT_PHASE5` is a flight that took off inside Phase 5 and whose rollout session
	// has since ended -- the ordinary end of a Phase 5 flight, read from the rollout's own status.
	// `CLEAR_SESSION_ENDED` is a flight that never got that far: the session was accepted at the ground
	// release and then closed while the aircraft was still on the ground, which is an abandoned takeoff
	// rather than a completed one, and it is read from the landing session's own record rather than from
	// a rollout verdict. Folding them together would report an abandoned flight as a finished one.
	//
	// `CLEAR_SESSION_MISMATCH` and `CLEAR_REBOOT` are retained in the list and on both surfaces and are
	// deliberately no longer produced by anything. They are kept because the tokens are a stable
	// operator-facing contract and a reader of a log must keep being able to render them; they are no
	// longer produced because neither ending was justified by the message it rested on.
	// `CLEAR_SESSION_MISMATCH`: a status naming another flight -- or naming none -- says nothing about
	// this flight, so it cannot be evidence that this flight's session ended; it is a status this side
	// cannot account for, which is a hold and an alarm and not a clear. The reasoning is at
	// `asks_to_end`, where the branch used to be. `CLEAR_REBOOT`: the reboot is real, but the branch
	// that named it read a boot nonce off a topic, and a verdict that could disagree about the boot is
	// by construction a verdict about a flight this side never admitted. The reboot is already handled
	// by the record not surviving the process; the reasoning is in "Commander's lifecycle" below, where
	// the branch used to be.
	enum ClearReason : uint8_t {
		CLEAR_NONE = 0,
		CLEAR_DISARM = 1,            // Commander disarmed the flight
		CLEAR_REARM = 2,             // the flight was rearmed; a new armed generation
		CLEAR_REBOOT = 3,            // retired: a reboot ends the record by ending the process that holds it
		CLEAR_SESSION_MISMATCH = 4,  // retired: a status naming another flight is held on, not acted on
		CLEAR_LEFT_PHASE5 = 5,       // a status naming this flight says its rollout session has ended
		CLEAR_SESSION_ENDED = 6,     // the landing session closed while the flight was still on the ground
	};

	// Commander's own view of the flight. Not one field of this comes from the Phase 5 publisher: the
	// armed flag, the generation, the takeoff latch and the landed estimate are all Commander's own
	// reads, and the identity is the one Commander paired with the record it accepted -- or, before it
	// has accepted anything, the flight an independent topic names.
	struct Local {
		bool armed{false};
		uint64_t armed_generation{0};
		// Commander's own name for this flight, and the identity every status and every admission is
		// judged against. Deliberately *not* read off a request: a field filled in from the message it
		// is used to check makes that check a value compared with itself, which agrees always and
		// proves nothing. The caller binds it to the session already held, or to the landing-geometry
		// topic, and never to the thing being judged.
		runwaytakeoff::Phase5DisarmHandshake::Identity identity{};
		bool have_taken_off{false};
		bool landed{false};
	};

	// This cycle's admission outcome, as produced by `admitRequest`. A refusal of anything is not an
	// acceptance and cannot open a session; it is passed through so the operator-facing surface can
	// report the reason the boundary was refused.
	struct Admission {
		bool request_received{false};
		uint8_t refusal{runwaytakeoff::Phase5DisarmHandshake::REFUSAL_NOT_RECEIVED};
		uint64_t transaction_id{0};
		// Which attempt at the release the transaction was derived from, as the requester counted it.
		// Carried beside the id because the id alone has no order: without this, a request from an
		// earlier attempt and the current one are the same message to a receiver that already holds an
		// installation, and the record's binding would be overwritten by whichever arrived last.
		uint32_t transaction_attempt{0};
	};

	// The rollout status as read off the topic this cycle, with the caller doing the copying.
	//
	// Everything an approval is made of is here, and none of it is taken on the publisher's word. The
	// identity fields are here because a status that names a *different* flight is the one message
	// that may end the session, and it can only be recognised if it is read. The transaction and the
	// generation are here because `disarm_ready` on its own is a bool a publisher -- this one, a later
	// one on another attempt, or the one from the flight before replayed off a latest-value topic --
	// can set, so the approval has to say *which* release it is approving. The stop fields are here
	// because the publisher's summary of its own measurement is not the measurement: the disarm this
	// side performs is the act, and it is re-validated here from the sample itself.
	struct Status {
		bool received{false};
		uint64_t timestamp{0};
		uint16_t protocol_version{0};
		runwaytakeoff::Phase5DisarmHandshake::Identity identity{};
		bool session_active{false};
		bool defer_disarm{false};
		bool disarm_ready{false};
		bool stop_evidence_alarm{false};

		// The release the approval belongs to: the transaction the boundary installed under, and the
		// arm cycle Commander admitted it in. Both are matched exactly against the record, so a
		// `disarm_ready` from another attempt on the same session, or from the same session on
		// another arm cycle, is not this flight's approval.
		uint64_t disarm_transaction_id{0};
		uint64_t disarm_armed_generation{0};

		// The stop the approval rests on, as the publisher measured it. `ground_speed_m_s` is NaN when
		// there is no usable measurement -- the value `Phase5RolloutStatus.msg` itself carries for an
		// invalid sample, and the default here, so a caller that fills in `disarm_ready` and forgets
		// the measurement is refused rather than read as a vehicle standing still.
		bool landed{false};
		bool speed_valid{false};
		float ground_speed_m_s{NAN};
		uint64_t speed_sample_us{0};
	};

	// The landing session's own record, as read off `phase5_session_record`.
	//
	// This is the second thing the publisher says about itself, and it says a different kind of thing
	// from the rollout status above. The status is a verdict *about* a rollout: which mode is running,
	// whether the wheel is being arbitrated, whether a stop has been measured. The record *is* the
	// session -- the mode manager's own landing-session object, published every cycle, naming the
	// flight it belongs to and stating which of the four states that session is in.
	//
	// It is read here because before takeoff it is the only thing that can say a session has closed.
	// The rollout status cannot: `session_active` is false both for a session that has ended and for one
	// that simply has not latched yet, which is the ordinary window the release is installed in. The
	// record can, because its state is not a view of activity but the lifecycle itself, and the two
	// states in which no session is open mean a session that closed rather than one that has not
	// started.
	//
	// Only the fields the decision is made of travel: the identity, so a record naming another flight
	// is a record this side cannot account for, and the state. `valid` deliberately does not, because
	// it is false in `Armed` -- the whole alignment the release is installed in the middle of -- and a
	// reader holding that flag would end an accepted session every time the aircraft was waiting.
	struct SessionView {
		bool received{false};
		uint64_t timestamp{0};
		uint16_t protocol_version{0};
		runwaytakeoff::Phase5DisarmHandshake::Identity identity{};
		// The record's own state, in the numbering `Phase5SessionRecord.msg` publishes and
		// `runwaytakeoff::LandingSession` defines. Read as `LandingSession::State` below rather than
		// against restated numbers, so that a state added to the session cannot quietly become one this
		// side reads as "no session is open".
		uint8_t state{0};
	};

	// What the policy remembers between cycles. Small and flat: it is the whole of the session, and
	// anything not in it is something the policy does not know.
	struct Record {
		State state{STATE_NOT_ACCEPTED};
		ClearReason clear_reason{CLEAR_NONE};
		runwaytakeoff::Phase5DisarmHandshake::Identity identity{};
		uint64_t armed_generation{0};
		uint64_t accepted_us{0};
		uint64_t transaction_id{0};
		// Which attempt the installed transaction is, so that a later request can be told from an
		// earlier one. Held with the id rather than recomputed from it: `transactionFor` is one-way, so
		// the attempt cannot be recovered from the id, and a receiver that inferred the order from
		// anything else -- arrival time, publication sequence -- would be ordering by its own delivery
		// rather than by the requester's attempts.
		uint32_t transaction_attempt{0};
		uint64_t state_since_us{0};

		// When the current message-driven end condition was first seen, or zero when it is not
		// standing. Only ever set and cleared by the confirmation window below.
		uint64_t end_confirm_since_us{0};
	};

	struct Verdict {
		State state{STATE_NOT_ACCEPTED};
		ClearReason clear_reason{CLEAR_NONE};
		bool state_changed{false};
		bool accepted{false};
		// Hold Commander's landing auto-disarm off this cycle. False for every flight that has no
		// accepted session, which is what keeps the stock parameter behaviour byte-for-byte intact.
		bool suppress_landing_disarm{false};
		// The approval. True only on a fresh, in-protocol, identity-matched `disarm_ready` from a
		// session the rollout still says is live.
		bool disarm_authorized{false};
		// Commander's own alarm: the session is live and the rollout cannot be accounted for, so the
		// block has no way to end and the operator is the only thing that can resolve it.
		bool alarm{false};
		// The evidence the approval rested on, as `evaluate` re-validated it on this cycle: the
		// transaction and generation match the installed release, and the stop the publisher measured
		// is on the ground, valid, current and under the threshold. Reported so the branch that
		// performs the disarm can name the facts it acted on rather than consume a bool off a topic.
		// Both are false whenever the session is not post-takeoff, so neither is a second opinion.
		bool approval_bound{false};
		bool stop_evidence_valid{false};
		// A request was admitted as a message but refused as a binding: it named a release this side
		// has not installed and cannot show is later than the one it has. Reported rather than folded
		// into the admission refusal because the request *was* admissible -- it is the installation it
		// collided with that refuses it -- and the two readings lead to different operator actions:
		// an unadmissible request is a boundary that should not be asking, and this is a boundary
		// asking about a release that has been superseded. The installed binding stands either way.
		bool transaction_refused{false};
	};

	// Mirrors `Phase5RolloutStatus.msg`'s `PROTOCOL_VERSION`. The snapshot suite asserts the two are
	// equal; a mismatch here would make every status unaccountable and alarm on a healthy flight.
	static constexpr uint16_t kStatusProtocolVersion = runwaytakeoff::Phase5Rollout::kStatusProtocolVersion;

	// Mirrors `Phase5SessionRecord.msg`'s `PROTOCOL_VERSION`. Restated rather than read off the topic
	// for the reason this header is host-executable at all: the generated message header is a build
	// artifact, and the `.msg` is not a compile-time input here. The state numbering is not restated --
	// it comes from `runwaytakeoff::LandingSession`, which is the object the mode manager publishes the
	// record *from*, so the two cannot disagree about what `Idle` means.
	static constexpr uint16_t kSessionRecordProtocolVersion = 1;

	// How old a status may be and still be accounted for. The same bound the publisher's own reader
	// uses, and the same reasoning: this catches a publisher that stopped, and nothing else.
	static constexpr uint64_t kStatusMaxAgeUs = runwaytakeoff::Phase5Rollout::kStatusMaxAgeUs;

	// The stop the approval rests on is re-validated against the publisher's own bounds, mirrored
	// rather than called. The two live in `Phase5Rollout`, whose translation unit this header is
	// deliberately not linked against -- it is compiled and executed on the host -- so the numbers
	// have to be restated here, exactly as `kStatusMaxAgeUs` already is. They have to agree with the
	// publisher's, because a Commander that re-validated the same sample against a different bound
	// would refuse approvals the rollout granted and hold a flight that had legitimately stopped.
	static constexpr uint64_t kSpeedSampleMaxAgeUs = runwaytakeoff::Phase5Rollout::kSpeedSampleMaxAgeUs;
	static constexpr float kStopSpeedM_s = runwaytakeoff::Phase5Rollout::kStopSpeedM_s;

	// How long a message-driven end condition has to stand before the session is ended on it. Long
	// enough that a single status -- one sample off a latest-value topic -- can never be the whole of
	// the evidence, and short enough that a rollout which really has ended for good releases the
	// landing auto-disarm to the ordinary policy within one dwell's worth of time. An operator who
	// sees the alarm has this long to look before the session ends, and the alarm is raised from the
	// first cycle the condition is seen, so the interval is reported and not silent.
	static constexpr uint64_t kSessionEndConfirmUs = 1'000'000;

	// The whole of the decision, as one total function of the record and this cycle's inputs.
	//
	// Order matters and is the safety argument:
	//   1. Commander's own lifecycle, which is checked first and cannot be overridden by anything the
	//      publisher says. A disarm or a rearm ends the session before any message is read, and a reboot
	//      needs no branch at all because it ends the record by ending the process that holds it.
	//   2. Admission, which may only open a session and only on a fully accountable request.
	//   3. The messages, which may end a session -- once the condition has stood for the confirmation
	//      window -- and otherwise may only hold or approve. Which message is allowed to is decided by
	//      where the flight is: before takeoff only the landing session's own record can say the
	//      session closed, and after takeoff the rollout status can. Neither may end a session on the
	//      other's evidence, because each of the two is the only thing that can say that particular
	//      fact and the other reads as a statement about something else.
	//
	// `end_confirm_since_us` is carried on every path out of here, including the ones that end the
	// session, so the window is a property of the record rather than of a single call.
	static Verdict evaluate(Record &record, const Local &local, const Admission &admission,
				const Status &status, const SessionView &session, uint64_t now_us)
	{
		using Handshake = runwaytakeoff::Phase5DisarmHandshake;

		const State previous_state = record.state;
		const ClearReason previous_clear = record.clear_reason;
		Verdict verdict{};

		// ---------------------------------------------------------------- 1. Commander's lifecycle

		if (inSession(record.state)) {
			if (local.armed && local.armed_generation != 0
			    && local.armed_generation != record.armed_generation) {
				// Armed again. The generation is Commander's own count, so this is the one fact a
				// publisher cannot forge and cannot be stale about.
				clearSession(record, CLEAR_REARM, now_us);

			} else if (!local.armed) {
				// Disarmed, including by kill switch, by an external command and by Commander's own
				// auto-disarm on this very cycle. Every one of those paths ends the session, which is
				// what makes the clear reason a local fact rather than a guess.
				clearSession(record, CLEAR_DISARM, now_us);
			}

			// There is no reboot branch here, and its absence is the decision rather than an omission.
			//
			// A reboot is real and the record must not outlive one. It cannot: the record is a member of
			// `Commander`, so a restarted process has no session to clear -- the session is gone by not
			// existing, and that is a stronger proof of a reboot than any message could carry, because
			// it is this side's own memory rather than a claim about it. A branch here would therefore
			// never be reached on the route it names.
			//
			// What such a branch *would* be reached on is the other route, and that is the one that has
			// to be closed: a topic naming a boot nonce other than the session's. There is no version of
			// that comparison that is both reachable and sound. Reaching it requires a verdict that
			// disagrees about the boot, and the identity the record is bound to is the boot *and* the
			// armed session id together -- the session id alone is a per-process counter that restarts
			// at one, so a different boot naming the same id is the ordinary case and not a match. A
			// verdict that disagrees about the boot is therefore a verdict about a flight this side
			// never admitted, which is to say a verdict this side cannot account for; the policy's
			// answer to a message it cannot account for is to hold and to alarm, and using one to end a
			// session would take the landing auto-disarm out of Phase 5's hands on the strength of a
			// message that is not about this flight. Validating the verdict before comparing it -- valid,
			// in this build's protocol version, fresh, and about this flight -- does not rescue the
			// comparison either: it makes it unreachable, because "about this flight" already includes
			// agreeing about the boot.
			//
			// So the reboot is handled where it is actually observable, by the record not surviving, and
			// the topic is left out of it. `CLEAR_REBOOT` is retained on the surfaces and produced by
			// nothing, for the same reason `CLEAR_SESSION_MISMATCH` is: a token an operator may have
			// logged must keep rendering.
		}

		// ------------------------------------------------------------------------- 2. Admission

		// Whether the block above ended a session on this call. The clear is an edge the operator has
		// to see, and admission is what would hide it: the mode manager re-requests every cycle it is
		// waiting for the release, so a rearm or a reboot that coincides with a refusal-free request
		// would clear a session and open the next one in the same call -- and the state the clear
		// produced, and the reason for it, would be overwritten before anything read either. The
		// admission below therefore waits one cycle. The boundary is holding the aircraft on the
		// ground either way, which is what it was doing already, so the cost is a cycle of a hold and
		// the gain is that "the session ended because the vehicle was rearmed" is a thing that exists
		// to be logged.
		const bool cleared_this_cycle = record.state == STATE_CLEARED && previous_state != STATE_CLEARED;

		// Only a refusal-free request can open a session, and only through the handshake -- there is
		// no other way in. The request has already been matched against the current flight and the
		// landing geometry by `admitRequest`; re-deciding any of that here would be a second copy of
		// it, and a second copy is a second place for it to be wrong.
		if (!inSession(record.state) && !cleared_this_cycle && admission.request_received
		    && admission.refusal == Handshake::REFUSAL_NONE && admission.transaction_id != 0
		    && local.armed && local.armed_generation != 0) {
			record.identity = local.identity;
			record.armed_generation = local.armed_generation;
			record.accepted_us = now_us;
			record.transaction_id = admission.transaction_id;
			record.transaction_attempt = admission.transaction_attempt;
			record.clear_reason = CLEAR_NONE;
			record.state = local.have_taken_off ? STATE_IN_FLIGHT : STATE_AWAITING_TAKEOFF;
			record.state_since_us = now_us;

		} else if (inSession(record.state) && admission.request_received
			   && admission.refusal == Handshake::REFUSAL_NONE
			   && admission.transaction_id != 0) {
			// A repeat. The mode manager re-requests every cycle it is waiting for the release, so
			// this is the ordinary case and not an error: it re-affirms the installation and must not
			// restart anything. In particular `accepted_us` is *not* moved -- a session whose start
			// time follows its requester is a session with no start time at all.
			//
			// The identity is not re-tested here. A refusal-free admission *is* the handshake's
			// verdict on the request against this side's binding, which while a session is held is
			// this very record's identity; testing it again here would be the same comparison in a
			// second place, and a second copy is a second place for it to be wrong.
			//
			// Three cases, and the middle one is the fix. The transaction is what the *approval* is
			// matched against, so the record's copy of it is the binding, and a request must not be able
			// to replace that binding merely by arriving. An id equal to the installed one is the
			// ordinary re-ask: nothing moves. An id that is a *later* attempt at this release is a
			// requester that has moved on -- its previous attempt lapsed, and it is asking under a new
			// one -- so the binding follows it forward, which is the only direction in which it may
			// move. Anything else is a request naming a release this side has not installed and cannot
			// show is later than the one it has: an older attempt replayed off a latest-value topic, a
			// fabricated id, or an id and a counter that do not derive each other. Those are refused,
			// the installed binding stands, and the refusal is reported rather than left as a silent
			// non-adoption -- a boundary holding a takeoff on a request that will never be installed is
			// a different state for the operator to be in than one waiting for its own next attempt.
			//
			// The order is read off the requester's own counter and from nothing else. Arrival time and
			// publication sequence are properties of *this* side's delivery, not of the requester's
			// attempts, and a receiver that ordered by them would be deciding which of two releases was
			// newer from the order it happened to see them in.
			if (admission.transaction_id == record.transaction_id) {
				// Re-affirmed. Not an assignment, deliberately: the two are already equal, and writing
				// one over the other would hide that the case that matters here is "nothing changed".

			} else if (admission.transaction_attempt > record.transaction_attempt
				   && Handshake::attemptIsCoherent(record.identity, admission.transaction_id,
								   admission.transaction_attempt)) {
				// A later attempt at the release. Coherence is re-checked here rather than inherited
				// from the admission: `admitRequest` checked the id against the *request's* identity,
				// and what is being moved is this record's binding, so the id has to be the one the
				// binding's own identity derives for that attempt. The two identities agree during a
				// session -- which is why this is a check and not a second binding -- but the check is
				// what makes that a fact rather than an assumption.
				record.transaction_id = admission.transaction_id;
				record.transaction_attempt = admission.transaction_attempt;

			} else {
				verdict.transaction_refused = true;
			}
		}

		// --------------------------------------------------------------------------- 3. The status

		const bool status_usable = status.received && status.protocol_version == kStatusProtocolVersion
					   && status.timestamp != 0 && now_us >= status.timestamp
					   && now_us - status.timestamp <= kStatusMaxAgeUs;

		const bool status_identifies_us = status_usable && status.identity.matches(record.identity);

		// A message this build can fully account for, about this flight, with nothing on it the
		// publisher itself is calling unmeasurable. Everything below is decided on this, and anything
		// short of it is "not accountable", which is a state and never a quiet fallback.
		const bool status_accountable = status_identifies_us && status.session_active
						&& !status.stop_evidence_alarm;

		// The landing session's own record, read for the one fact the status cannot state before
		// takeoff: that the session has closed. The record is the mode manager's own session object
		// published every cycle, so it is a lifecycle and not a view of activity, and the two states in
		// which no session is open are exactly the two that mean one closed rather than one that never
		// started -- `Idle`, which is where a closed session comes to rest, and `Invalid`, which is
		// where an abort lands.
		//
		// It is read at the same freshness and protocol bounds as the status, and for the same reason:
		// an unbounded window would let a record from any earlier moment in the flight speak for this
		// one. The record is published by the same module on the same cycles as the status -- the two
		// are published a few lines apart in the same function -- so the bound that catches a stopped
		// publisher for one catches it for the other, and restating a second, different number here
		// would only create a case where one of the two is trusted past the point the other is.
		//
		// Identity-matched, because a record naming another flight is a record about a flight this side
		// never admitted, and ending a session on one would take the landing auto-disarm out of Phase 5's
		// hands on the strength of a message that is not about this vehicle. `valid` deliberately does
		// not travel on this view: it is false in `Armed`, which is the ordinary state the release is
		// installed in and the whole alignment the session waits through, so a reader holding that flag
		// would end an accepted session every time the aircraft was sitting on the runway. Reading the
		// *state* is what separates "this session closed" from "this session has not latched yet":
		// `Armed` while the status is inactive is the unlatched window, and it is not an ending.
		const bool session_usable = session.received
					    && session.protocol_version == kSessionRecordProtocolVersion
					    && session.timestamp != 0 && now_us >= session.timestamp
					    && now_us - session.timestamp <= kStatusMaxAgeUs;

		const bool session_names_us = session_usable && session.identity.matches(record.identity);

		const bool session_ended_at_the_boundary =
			session_names_us
			&& (session.state == static_cast<uint8_t>(runwaytakeoff::LandingSession::State::Idle)
			    || session.state == static_cast<uint8_t>(runwaytakeoff::LandingSession::State::Invalid));

		// Whether this cycle's messages are asking for the session to end, and why. Which of the two
		// may answer is decided by where the flight is: before takeoff `session_active` is a statement
		// about a mode this flight has not entered yet, and the accepted session would be ended at the
		// boundary it was installed at, so the status's silence there is the ordinary unlatched window
		// and not an ending -- the landing session's record is what can speak to an ending there, and it
		// does so explicitly rather than by inference.
		//
		// One message may end the session, and it has to be a message that names this flight. That is
		// the whole of the condition, and the reason the condition used to be wider is worth stating,
		// because the wider version reads as the more careful one and is not. A status that names
		// *another* flight -- including the all-zero identity of a publisher that has not filled its
		// own fields in -- was once treated as a definite statement that this side's session was not
		// the one being described, and was allowed to end it after the confirmation window. That is
		// not what such a message says. It says nothing about this flight at all; the only thing it
		// establishes is that this side cannot account for the rollout right now, and the correct
		// response to a supervision that cannot account for its subject is to keep holding, not to
		// release. Releasing is not neutral: the session is what suppresses the landing auto-disarm, so
		// clearing it on a foreign or empty status hands the landing to the ordinary timer -- a disarm
		// on the landing estimate with no measured stop, which is the exact failure Phase 5 exists to
		// prevent. So an unaccountable status keeps the hold and raises the alarm, and only a status
		// that identifies this flight and reports that its session is over can end the session --
		// which is this side verifying the exit rather than inferring one.
		//
		// `!status.stop_evidence_alarm` belongs to the same argument: a publisher that reports it
		// cannot measure the stop is not a publisher whose "the session is over" this side should act
		// on, and it is the same publisher whose alarm would otherwise be the only trace of it.
		bool asks_to_end = false;
		ClearReason end_reason = CLEAR_NONE;

		if (inSession(record.state) && status_identifies_us
		    && !status.session_active && !status.stop_evidence_alarm) {
			if (local.have_taken_off) {
				// The rollout session ended while Commander's copy of it was still open. Takeoff has
				// happened, so `session_active` is a statement about a mode this flight has been in,
				// not a statement about one it has not reached yet -- and the message names this
				// flight, so the ending is one this side has verified rather than one it has inferred
				// from a status that was about something else.
				asks_to_end = true;
				end_reason = CLEAR_LEFT_PHASE5;

			} else if (session_ended_at_the_boundary) {
				// The session was accepted, the aircraft never took off, and the session has since
				// closed -- an abort, or an exit from the Phase 3 chain, either of which leaves the
				// record in a state that says no session is open, under this flight's own identity.
				//
				// The status's silence alone cannot decide this, and that is the gap this branch
				// closes. Before takeoff `session_active` is false for a session that has closed *and*
				// for one that simply has not latched yet, and the unlatched window is the ordinary
				// state of the release: it is installed before the aircraft starts rolling and latches
				// only once the roll is under way. So a status-only rule holds an accepted session
				// through the abort, and holds it for the rest of the flight -- through the takeoff
				// that follows, where the same silence now means the opposite, and through a landing
				// whose stop the release then suppresses past the ordinary timer. The session that
				// never flew would be the one that outlives the flight.
				//
				// The record answers it, and it answers it explicitly: `Idle` or `Invalid`, in the
				// session's own lifecycle numbering, under the identity this side admitted. That is
				// evidence and not an inference -- a fact the publisher states about a session it owns,
				// rather than a conclusion drawn from the absence of activity. An `Armed` record with a
				// silent status falls through this branch and stays held, which is what the unlatched
				// window has to do.
				asks_to_end = true;
				end_reason = CLEAR_SESSION_ENDED;
			}
		}

		// The confirmation window. A session is ended on a message only after the message's own
		// condition has stood without interruption for `kSessionEndConfirmUs`. A single message is one
		// sample off a latest-value topic: a publisher mid-rebuild, a publisher that has just
		// restarted, or the last message of a flight that has ended all produce exactly one such
		// sample, and ending a live session on one of them would end the suppression this side exists
		// to hold. Until the window has run out the condition is treated as what it also is -- a
		// message this side cannot account for -- so the hold stays and the alarm is raised.
		if (asks_to_end && inSession(record.state)) {
			if (record.end_confirm_since_us == 0) {
				record.end_confirm_since_us = now_us;
			}

			if (now_us >= record.end_confirm_since_us
			    && now_us - record.end_confirm_since_us >= kSessionEndConfirmUs) {
				clearSession(record, end_reason, now_us);
			}

		} else {
			record.end_confirm_since_us = 0;
		}

		// --------------------------------------------------------------------- The two decisions

		// Suppression and the approval are scoped to the post-takeoff landing auto-disarm and to
		// nothing else. Before takeoff the preflight inaction policy is a separate behaviour with a
		// separate reason, and an accepted session has no business reaching into it.
		const bool post_takeoff = inSession(record.state) && local.armed && local.have_taken_off;

		// The release the approval names has to be the one this side installed. The transaction alone
		// is not enough and the generation alone is not enough: a transaction is deterministic in the
		// flight's identity and the attempt, so it repeats across an arm cycle and a reboot, and a
		// generation repeats across every attempt within one. Together they name one release on one
		// armed life of the vehicle, which is the thing an approval is about.
		const bool approval_bound = status.disarm_transaction_id != 0
					    && status.disarm_transaction_id == record.transaction_id
					    && status.disarm_armed_generation != 0
					    && status.disarm_armed_generation == record.armed_generation;

		// The stop the approval rests on, re-validated from the sample rather than from the
		// publisher's summary of it. `disarm_ready` is a claim about a measurement; the disarm is the
		// act, and the act is this side's. Four ways for the claim not to hold, and every one of them
		// is a refusal: the vehicle is not on the ground, there is no valid sample, the sample cannot
		// say when it was taken or is older than the bound the rollout itself holds it to, or the
		// speed it measured is at or above the threshold. A speed the estimator could not measure is
		// NaN and is refused by the same comparison -- `NaN < bound` is false -- so an unmeasurable
		// stop can never read as a stopped vehicle.
		const bool stop_evidence_valid = status.landed && status.speed_valid
						 && speedSampleFresh(status.speed_sample_us, now_us)
						 && speedWithinBound(status.ground_speed_m_s, kStopSpeedM_s);

		// The approval, and the only thing that produces it.
		const bool approved = post_takeoff && status_accountable && status.disarm_ready
				      && approval_bound && stop_evidence_valid;

		// An approval this side will not act on. Not the same fact as "nothing was approved": the
		// publisher has said the stop was measured and this side disagrees with it -- about which
		// release it belongs to, or about the measurement underneath it. The operator has to be able
		// to tell those two apart, because the remedy for one is to wait and for the other is to go
		// and look at the rollout.
		const bool approval_refused = post_takeoff && status_accountable && status.disarm_ready
					      && !approved;

		// A status that hands the decision back to the landing timer. It says the vehicle is on the
		// ground, carries no ready stop, and does not defer -- the one combination on which a
		// caller's own landing dwell would run underneath an accepted session. The publisher's
		// `defer_disarm` is a summary this side can disagree with, so the contradiction is read here
		// and alarmed on rather than obeyed.
		const bool handed_back_without_a_stop = status_accountable && status.landed
							&& !status.disarm_ready && !status.defer_disarm;

		// Whether there is a stop here that can be read at all, which is a different question from
		// whether the stop is good enough to act on. It is read from the sample rather than from the
		// publisher's `stop_evidence_alarm` for the same reason `stop_evidence_valid` above is: the
		// alarm field is the publisher's summary of its own measurement, and a summary this side cannot
		// check is not evidence. The two can disagree, and the disagreement that matters is a fresh,
		// in-protocol, identity-matched status that defers the decision and carries no readable sample
		// underneath it: every one of the publisher's own claims is intact, so nothing else here fires,
		// and the hold would sit silent forever with no measurement behind it and no way out but the
		// operator. So it is re-read here: the estimator has to say it measured, the value has to be one
		// this side can compare -- a NaN fails the comparison below, which is the topic's own token for
		// a measurement that is not there -- and the sample has to be able to say when it was taken and
		// be inside the same bound the approval is held to.
		//
		// It is deliberately not the threshold. A sample that is readable and reports a vehicle still
		// rolling above the bound is a rollout being measured that has not stopped yet, and that is the
		// ordinary case the alarm must not name. And it is gated on the ground because a stop is
		// something only a vehicle on the ground can fail to have measured; in the air there is no stop
		// and nothing here to fault.
		const bool stop_evidence_readable = status.speed_valid
						    && status.ground_speed_m_s >= 0.f
						    && speedSampleFresh(status.speed_sample_us, now_us);
		const bool stop_evidence_unreadable = status.landed && !stop_evidence_readable;

		// The hold. It is the *default* inside an accepted post-takeoff session, and the approval is
		// the only thing that lifts it. Keying it on the publisher's `defer_disarm` instead -- holding
		// when the rollout asks and releasing when it does not -- makes the suppression a request the
		// publisher can withdraw, and the withdrawal needs no evidence at all: a fresh, in-protocol,
		// identity-matched status with `defer_disarm = false` and `disarm_ready = false` would end the
		// hold while the stop underneath it was still unmeasurable, and the stock landing dwell would
		// then run and disarm on the landing estimate alone. That is the timer-only disarm this policy
		// exists to prevent, so the sensible direction is the other one: nothing is released without
		// an approval, and every cycle without one is a cycle held.
		//
		// Held is not the same as faulted, which is why the alarm is a separate question below. While
		// the rollout is rolling it is being measured and simply has not stopped yet; that is a hold
		// and not an alarm, or the alarm would fire on every ordinary landing and mean nothing.
		const bool blocked = post_takeoff && !approved;

		// Everything the operator has to act on, and nothing else: a status this side cannot account
		// for at all, an approval whose own evidence this side rejects, a status that withdraws the
		// deferral without carrying a stop ready in its place, or a deferral resting on a stop that
		// cannot be read. Written once and used twice, because the state has to follow the alarm and two
		// spellings of one question are two chances for them to come apart.
		const bool evidence_fault = !status_accountable || approval_refused
					    || handed_back_without_a_stop || stop_evidence_unreadable;

		verdict.suppress_landing_disarm = blocked;
		verdict.disarm_authorized = approved;
		// The alarm is the hold *for a reason the operator has to act on*, which is the conjunction
		// above with the hold itself.
		verdict.alarm = blocked && evidence_fault;
		verdict.accepted = inSession(record.state);
		// Reported as the two halves the approval is made of, not as a second approval: `approved`
		// above is their conjunction with the publisher's own three claims, and the caller's re-check
		// is allowed to be narrower than the decision but never wider.
		verdict.approval_bound = post_takeoff && approval_bound;
		verdict.stop_evidence_valid = post_takeoff && stop_evidence_valid;

		// ------------------------------------------------------------------------- The state

		if (record.state == STATE_CLEARED || record.state == STATE_NOT_ACCEPTED) {
			// `clearSession` above is the only writer of these; nothing here moves them on.

		} else if (!local.have_taken_off) {
			record.state = STATE_AWAITING_TAKEOFF;

		} else if (approved) {
			record.state = STATE_STOP_READY;

		} else if (evidence_fault) {
			// The state follows the alarm, so that "the operator was told" and "this is the state
			// that means something is wrong" cannot come apart. A status that withdraws the deferral
			// without a stop ready belongs here with the other two: it is not a rollout waiting to
			// stop, it is a rollout saying something about the stop that this side will not act on.
			// The deferral over an unreadable sample belongs here for the reason its own comment
			// gives: it is not a rollout waiting either, it is one with nothing to wait for.
			record.state = STATE_EVIDENCE_FAULT;

		} else if (local.landed) {
			record.state = STATE_LANDED_AWAITING_STOP;

		} else {
			record.state = STATE_IN_FLIGHT;
		}

		if (record.state != previous_state) {
			record.state_since_us = now_us;
		}

		verdict.state = record.state;
		verdict.clear_reason = record.clear_reason;
		verdict.state_changed = record.state != previous_state || record.clear_reason != previous_clear;
		return verdict;
	}

	// Whether a state is one in which an accepted session is still open.
	static bool inSession(State state)
	{
		return state == STATE_AWAITING_TAKEOFF || state == STATE_IN_FLIGHT
		       || state == STATE_LANDED_AWAITING_STOP || state == STATE_EVIDENCE_FAULT
		       || state == STATE_STOP_READY;
	}

	// Whether a ground-speed sample stamped `sample_us` may be read as a statement about `now_us`.
	// The same three refusals `Phase5Rollout::speedSampleFresh` makes, for the same reasons: no stamp
	// at all cannot be aged, a stamp from the future means two clocks rather than freshness, and a
	// stamp older than the bound is about a moment the vehicle has left. Written as the three
	// refusals rather than as one subtraction because that expression is true for a future stamp
	// under unsigned wraparound and true for a zero stamp at t=0.
	static bool speedSampleFresh(uint64_t sample_us, uint64_t now_us,
				     uint64_t max_age_us = kSpeedSampleMaxAgeUs)
	{
		return sample_us != 0 && now_us >= sample_us && now_us - sample_us <= max_age_us;
	}

	// Whether a measured ground speed is inside the stop threshold. NaN, +inf and -inf all fail this,
	// which is what makes it a bound rather than a comparison: an unset, unmeasurable or nonsensical
	// sample must never read as a stationary vehicle. Spelled `>= 0` first so the NaN case is decided
	// by a comparison that is false for it rather than by one that is false for everything above the
	// bound as well.
	static bool speedWithinBound(float speed, float bound)
	{
		return speed >= 0.f && speed < bound;
	}

	// The stable snake_case token the operator-facing surfaces carry, so a log line and a status
	// field name the same state.
	static const char *stateToken(uint8_t state)
	{
		switch (state) {
		case STATE_NOT_ACCEPTED: return "not_accepted";
		case STATE_AWAITING_TAKEOFF: return "awaiting_takeoff";
		case STATE_IN_FLIGHT: return "in_flight";
		case STATE_LANDED_AWAITING_STOP: return "landed_awaiting_stop";
		case STATE_EVIDENCE_FAULT: return "evidence_fault";
		case STATE_STOP_READY: return "stop_ready";
		case STATE_CLEARED: return "cleared";
		default: return "unknown";
		}
	}

	// The operator-readable sentence for a state. Never empty, and distinct per state, because these
	// are what a person reads to find out what the vehicle is waiting for.
	static const char *stateText(uint8_t state)
	{
		switch (state) {
		case STATE_NOT_ACCEPTED: return "No accepted Phase 5 session; the landing auto-disarm is unmodified";
		case STATE_AWAITING_TAKEOFF: return "Phase 5 session accepted, awaiting takeoff";
		case STATE_IN_FLIGHT: return "Phase 5 session accepted, in flight";
		case STATE_LANDED_AWAITING_STOP: return "Phase 5 rollout waiting for the vehicle to stop";
		case STATE_EVIDENCE_FAULT: return "Phase 5 rollout status cannot be accounted for; landing auto-disarm held";
		case STATE_STOP_READY: return "Phase 5 rollout has approved a stop; landing auto-disarm released";
		case STATE_CLEARED: return "Phase 5 session has ended";
		default: return "Phase 5 session state is not recognised";
		}
	}

	// The stable token and sentence for why a session ended. Same contract as the state surface: the
	// reason is the whole point of having a `CLEARED` state rather than a bool.
	static const char *clearToken(uint8_t reason)
	{
		switch (reason) {
		case CLEAR_NONE: return "none";
		case CLEAR_DISARM: return "disarm";
		case CLEAR_REARM: return "rearm";
		case CLEAR_REBOOT: return "reboot";
		case CLEAR_SESSION_MISMATCH: return "session_mismatch";
		case CLEAR_LEFT_PHASE5: return "left_phase5";
		case CLEAR_SESSION_ENDED: return "session_ended";
		default: return "unknown";
		}
	}

	static const char *clearText(uint8_t reason)
	{
		switch (reason) {
		case CLEAR_NONE: return "The Phase 5 session has not ended";
		case CLEAR_DISARM: return "Phase 5 session ended: the vehicle disarmed";
		case CLEAR_REARM: return "Phase 5 session ended: the vehicle was rearmed";
		case CLEAR_REBOOT: return "Phase 5 session ended: PX4 restarted";
		case CLEAR_SESSION_MISMATCH: return "Phase 5 session ended: the rollout status names another flight";
		case CLEAR_LEFT_PHASE5: return "Phase 5 session ended: the rollout session is no longer live";
		case CLEAR_SESSION_ENDED: return "Phase 5 session ended: the landing session closed on the ground";
		default: return "Phase 5 session ended for an unrecognised reason";
		}
	}

private:
	static void clearSession(Record &record, ClearReason reason, uint64_t now_us)
	{
		record.state = STATE_CLEARED;
		record.clear_reason = reason;
		record.identity = {};
		record.armed_generation = 0;
		record.accepted_us = 0;
		record.transaction_id = 0;
		record.transaction_attempt = 0;
		record.end_confirm_since_us = 0;
		record.state_since_us = now_us;
	}
};

} // namespace px4
