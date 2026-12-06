/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
#pragma once

// Phase 5 landing rollout: who steers the nose wheel after the vehicle is on the ground, and when
// PX4 is allowed to disarm.
//
// Phase 3 owns the nose wheel from the ground-alignment gate through the takeoff handoff, and the
// native landing controller owns it from the flare until touchdown. Nothing owns it *after*
// touchdown: `control_auto_landing_straight()` / `control_auto_landing_circular()` publish
// `wheel_steering_enabled = true` with `wheel_steering_heading_rad = NAN`, and NAN is defined to
// preserve the attitude controller's cached setpoint rather than clear it. A visual heading that was
// latched before or during the approach therefore keeps driving the wheel through the whole rollout,
// with no freshness check, no session check, and no way for the operator to see that it is happening.
//
// This type is the arbiter for that window. It is deliberately *not* a second steering law: it does
// not compute a heading. It decides which of three existing things is allowed to reach the unchanged
// `FixedwingAttitudeControl` wheel controller, and it expresses that decision in the fields that
// controller already reads.
//
// Four properties are load-bearing, and each is a place where a plausible simplification is unsafe:
//
//   * **Visual authority and disarm still require PX4's own landed estimate.** The optional
//     PX4-only line owner may prepare the captured heading during this flight's final LAND window,
//     before that low-speed estimate becomes true. This is not a contact measurement and does not
//     authorize vision, lateral line correction, throttle changes or an early stop/disarm.
//
//   * **A release is a state, not a pulse, and it ends on evidence of consumption.** `wheel_steering_
//     heading_rad = NAN` alone preserves whatever was cached, so dropping visual authority by
//     publishing NAN would leave the cached visual heading actuating. The only clearing mechanism in
//     the tree is `wheel_steering_neutral = true`, which resets the controller integrator and clears
//     the cached setpoint. But `fixed_wing_runway_control` is a latest-value topic and the wheel
//     controller reads it on a schedule of its own, so a single cycle carrying that field can pass
//     without ever being read -- and the heading it exists to clear then survives into the native NAN
//     publish, which preserves a cached setpoint rather than clearing it. So the reset is held: every
//     cycle until the controller has been *seen* to read it carries the neutral again, and nothing
//     else -- not the native NAN publish, not fresh evidence -- may take the wheel before that. The
//     verdict separates the two facts a caller needs: `neutral_reset_issued` is true on the release
//     itself and on no later cycle (a release is counted once), while `reset_pending` is true for
//     every cycle the hold lasts, the release included.
//
//   * **Native fallback is not a failure.** A rollout that never had usable visual evidence is the
//     ordinary case, and it is reported as `OWNER_NATIVE` with no alarm: alarming on it would make
//     the alarm meaningless for the case that does matter, which is losing evidence that was working.
//
//   * **An unverified stop is not a stop.** The disarm approval is a dwell on *valid* PX4 ground
//     speed, and every way of losing that validity -- a stale sample, a rise back above the
//     threshold, leaving the ground, a session change -- restarts the dwell rather than pausing it.
//     A policy that merely stopped the clock when the sample went stale would approve a disarm on the
//     strength of measurements that were never taken.
//
// The type is deliberately free of PX4 headers, like its neighbours: the whole policy above is
// executed on the host by `test/phase5_rollout_snapshot_test.py` rather than only read out of the
// mode manager that drives it. `FixedWingModeManager` adapts uORB topics to `Inputs`, owns a `State`,
// and publishes the fields of the returned `Verdict`; nothing else decides any of it.

#include <cmath>
#include <cstdint>

namespace runwaytakeoff
{

// =================================================================================================
// The Phase 5 wheel-consumer registration facility
// =================================================================================================
//
// The arbiter below decides *that* a cached visual heading has to be cleared out of the wheel
// controller. The clearing happens in another module -- `FixedwingAttitudeControl` owns the wheel and
// is the only thing that ever writes it -- and until this facility existed the two agreed over a
// single number: the stamp of the newest `landing_gear_wheel` publication, the arbiter's only
// evidence that a consumer ran at all.
//
// That number cannot say *which* consumer ran. The wheel module is an object with a lifetime of its
// own: it can be stopped and started while the mode manager keeps running, and every instance of it
// writes the same topic with the same stamp semantics. A cleanup published against one instance and a
// receipt produced by another are indistinguishable in a timestamp, and so are a receipt from this
// process and one left on the topic by the process before the last restart.
//
// This facility is the missing identity. It is deliberately not part of the arbiter and not a member
// of either module object: it is owned by the *process*, so an identity it hands out survives the
// rebuild of either object and is lost only when the process is. It holds exactly five things:
//
//   * the process identity, settled once from the boot identity PX4 generated for this power-on;
//   * a monotonic consumer-instance sequence, one number per consumer object constructed in it;
//   * the current registration state of the consumer;
//   * the one unclosed cleanup obligation, if any, with its immutable token and binding;
//   * bounded proof records -- the receipts and rebuild proofs that close an obligation.
//
// Five rules are load-bearing, and each is a place where the plausible simplification is unsafe:
//
//   * **The manager reads the current instance from here, never from a receipt.** The reservation
//     API takes no instance, process or owner argument: the caller says which session it is acting
//     for and what it is doing, and the facility fills the binding from its own records. A consumer
//     that reports its own identity is not evidence of anything, so no path lets one.
//
//   * **A new owner is a different question from consuming a reserved one.** Reserving requires that
//     nothing is open -- otherwise a fresh token would be allocated over a heading that was never
//     proven cleared, and the token that cleanup is owed on would be lost. Consuming requires the
//     opposite: that an obligation *is* reserved and that process, instance, owner, token and session
//     match item by item. Folding the two into one gate would refuse the first frame after every
//     reservation, which is the one frame the whole reservation exists for.
//
//   * **The token is immutable for the life of the obligation and increments only on the next new
//     ownership.** Every later step of the same obligation -- the cleanup the arbiter publishes, the
//     cleanup a consumer performs on its own initiative, the receipts, the rebuild proof -- names the
//     token the reservation allocated. Nothing predicts a future token and nothing re-interprets an
//     old receipt under a new one.
//
//   * **A rebuild of the consumer object is its own terminal state.** The old instance proves it is
//     gone by retiring its identity after it stopped its run loop, revoked its callbacks and ended
//     its final publish; a new instance may then close the old obligation by clearing the residue and
//     saving a non-overwritable proof. This is a separate closure from a receipt and is reported as
//     one, because a new instance's receipt is evidence about the new instance and closing the old
//     obligation on it would be reading the wrong object's word. A rebuild that cannot prove the old
//     instance gone, an initialisation that failed, an exhausted proof capacity and an old instance
//     that is still runnable all keep the obligation open and latch the fault.
//
//   * **Everything fails closed.** An unsettled process identity, a non-grantable consumer, an
//     exhausted proof capacity and a latched fault all refuse a new owner, and a process restart --
//     a genuinely fresh facility -- comes up with no consumer, no obligation and no ledger, so it can
//     inherit nothing. A module object rebuild inside one process must not look like a restart, which
//     is why the process identity is settled once and a later change of the boot identity is recorded
//     as a rebuild of that object rather than as a new process.
//
// The facility is host-executable for the same reason the arbiter is: the registration rules above
// are the part of Phase 5 that a reader is least able to check by inspection, so they are executed by
// a test rather than only read out of the module that drives them.

// What this cycle's wheel arbitration is for. `PURPOSE_LEGACY` is the whole of the Phase 3 baseline
// and the default everywhere: with it the wheel consumer behaves exactly as it did before any of this
// existed. A frame that claims no Phase 5 purpose is never matched against the ledger, so a Phase 3
// ground roll cannot be refused by a facility that has never heard of it.
enum FramePurpose : uint8_t {
	PURPOSE_LEGACY = 0,          // a Phase 3 or stock frame: no Phase 5 ownership is claimed
	PURPOSE_PHASE5_VISION = 1,   // a reserved Phase 5 visual heading is actuating
	PURPOSE_PHASE5_LINE = 3,    // protected PX4-only locked-line guidance
	PURPOSE_PHASE5_CLEANUP = 2,  // a reserved Phase 5 cleanup is owed or in progress
};

// Whether the consumer object that would take ownership may be granted it.
enum ConsumerRegistration : uint8_t {
	CONSUMER_ABSENT = 0,        // no consumer object has ever registered in this process
	CONSUMER_INITIALISING = 1,  // constructed, but the registration is not complete
	CONSUMER_GRANTABLE = 2,     // constructed with valid identity and its Phase 5 residue cleared
	CONSUMER_RETIRED = 3,       // left its run loop, revoked callbacks, ended its final publish
};

// The durable ledger entry for one Phase 5 wheel ownership. `CLOSED_ACK` and `CLOSED_BY_REBUILD` are
// terminal for the obligation and keep its binding, so that a repeated cleanup or a repeated receipt
// is recognised as the same obligation rather than mistaken for a new one. The binding is kept only
// until the next ownership takes the ledger's single slot: a receipt for a closure older than that is
// refused outright, which is the safe direction, because attributing it to whatever is open now is
// the one answer that would let an old report close a new obligation.
enum WheelObligation : uint8_t {
	OBLIGATION_NONE = 0,              // nothing owns the wheel and nothing is owed
	OBLIGATION_POSSIBLY_OWNED = 1,    // reserved and published; no consumer seen to take it yet
	OBLIGATION_ACTIVE = 2,            // a consumer took the reserved heading
	OBLIGATION_OWED = 3,              // the reserved heading must still come out of the wheel
	OBLIGATION_CLOSED_ACK = 4,        // closed by a matching receipt from the owning instance
	OBLIGATION_CLOSED_BY_REBUILD = 5, // closed by a verified proof that a new instance cleared it
	OBLIGATION_FAULT = 6,             // latched; no new ownership may be granted
};

// Why the facility refused. Reported to the operator rather than folded into one "no", because the
// remedies differ: a missing consumer is a module that is not running, an open obligation is a
// cleanup that has not been proven, and a latched fault is neither.
enum RegistryRefusal : uint8_t {
	REGISTRY_OK = 0,
	REGISTRY_REFUSED_NO_PROCESS = 1,          // no boot identity has been settled yet
	REGISTRY_REFUSED_NO_CONSUMER = 2,         // no consumer object is registered
	REGISTRY_REFUSED_CONSUMER_NOT_GRANTABLE = 3, // registered but not grantable
	REGISTRY_REFUSED_STALE_INSTANCE = 4,      // the receipt names an instance that is not the owner
	REGISTRY_REFUSED_PROCESS_MISMATCH = 5,    // the receipt names another process
	REGISTRY_REFUSED_OBLIGATION_OPEN = 6,     // an unclosed obligation blocks a new owner
	REGISTRY_REFUSED_TOKEN_MISMATCH = 7,      // the token is not the reserved one
	REGISTRY_REFUSED_TOKEN_CLOSED = 8,        // the token belongs to a closed obligation
	REGISTRY_REFUSED_FAULT_LATCHED = 9,       // the facility is latched
	REGISTRY_REFUSED_CAPACITY = 10,           // a proof record could not be saved
	REGISTRY_REFUSED_NO_OBLIGATION = 11,      // there is nothing for this call to act on
	REGISTRY_REFUSED_PURPOSE = 12,            // the caller claims a purpose the ledger does not
	REGISTRY_REFUSED_OVERLAP = 13,            // two writers were inside the ledger at once
};

// What the consumer did with the wheel it used to own. Sent back to the manager as a receipt, so the
// ledger records *which* route closed the obligation and not merely that it closed.
enum CleanupResult : uint8_t {
	CLEANUP_NONE = 0,       // nothing was asked of this cycle: no receipt
	CLEANUP_NOT_OWED = 1,   // the token is this instance's, which had no Phase 5 state to clear
	CLEANUP_COMPLETED = 2,  // the complete Phase 5 clear ran and the final publish order followed
};

// Who owns the wheel, and under which immutable token. The process identity and the consumer instance
// are filled in by the facility from its own records; a caller cannot supply either, which is what
// makes a binding attributable to a live registered object rather than to whatever a caller believes.
struct OwnershipBinding {
	uint64_t owner_token{0};
	uint64_t process_id{0};
	uint64_t flight_session_id{0};
	uint32_t consumer_instance{0};
	uint8_t owner{0};
};

// The consumer's report that it ran the cleanup for a token. It carries the whole binding, not just a
// yes, so that a receipt from another instance or another process is refusable on its face rather
// than only after a lookup that might itself be stale.
struct CleanupReceipt {
	uint64_t owner_token{0};
	uint64_t process_id{0};
	uint32_t consumer_instance{0};
	uint8_t owner{0};
	uint8_t result{CLEANUP_NONE};
};

// The registration as it stood at one instant. A pair of these -- taken before and after reading a
// receipt -- is how the manager proves that the instance it matched against did not change underneath
// it. `sequence` is bumped on both sides of every ledger change, so a reader that sees the same
// sequence twice knows it read one coherent state; a reader that sees it move knows to read again
// rather than to trust either half.
struct RegistrationSnapshot {
	uint32_t sequence{0};
	uint64_t process_id{0};
	uint32_t consumer_instance{0};
	uint32_t rebuild_sequence{0};
	uint8_t registration{CONSUMER_ABSENT};
	uint8_t obligation{OBLIGATION_NONE};
	uint64_t owner_token{0};
};

// True when two snapshots describe the same registration state. Only the sequence is compared for
// exactness; the fields are compared as well so that a reader which took the pair from a writer that
// did not bump the sequence -- the failure mode of a hand-written update path -- is still caught.
inline bool registrationUnchanged(const RegistrationSnapshot &before, const RegistrationSnapshot &after)
{
	// Only an even sequence is a settled state, so a pair that contains a read the facility could not
	// complete never compares equal however alike its fields happen to look.
	return (before.sequence & 1u) == 0u
	       && before.sequence == after.sequence
	       && before.process_id == after.process_id
	       && before.consumer_instance == after.consumer_instance
	       && before.rebuild_sequence == after.rebuild_sequence
	       && before.registration == after.registration
	       && before.obligation == after.obligation
	       && before.owner_token == after.owner_token;
}

class Phase5WheelConsumerRegistry
{
public:
	// --- the manager's side ------------------------------------------------------------------

	// Bind this process's identity from the boot identity PX4 generated for this power-on. The first
	// call decides it, and only the first: a later *different* identity means the module that
	// generates it was rebuilt inside this process, which is recorded as such and is explicitly not a
	// new process. A new process is a fresh facility by construction, so it has nothing to inherit
	// and needs no detection to be safe.
	void settleProcessIdentity(uint64_t boot_nonce);

	// The registration as it stands. The manager reads the current instance here, and a receipt it
	// has just read is only ever matched against this. Read as a pair around the receipt, so that a
	// registration that changed while the receipt was being read is seen to have changed rather than
	// being silently half-of-each.
	RegistrationSnapshot snapshot();

	// Reserve a new owner and its token, or re-affirm the reserved one. Returns `REGISTRY_OK` when the
	// caller may publish the heading this cycle; `allocated` says which of the two happened, and `out`
	// is the binding to publish with. `owner` is the `Phase5Rollout::Owner` the caller intends to
	// become -- a value it is responsible for, unlike the process identity and the consumer instance,
	// which are the facility's own and which no caller may supply. That asymmetry is the point: the
	// manager can say what it is doing and for which session, and it cannot say who is listening.
	uint8_t reserveVision(uint8_t owner, uint64_t flight_session_id, uint64_t now_us,
			      OwnershipBinding &out, bool &allocated);

	// The reserved heading has to come out of the wheel. Moves an open obligation to owed and leaves
	// the token alone; a second call is a no-op, which is what makes it safe to call from every place
	// that retires the latch.
	void markOwed(uint64_t now_us);

	// Record a receipt the consumer published, and close the obligation when the receipt matches the
	// ledger exactly. Idempotent: a repeat of a receipt that already closed the obligation reports the
	// same success without changing anything. `refusal` names why a receipt did not close it.
	bool recordReceipt(const CleanupReceipt &receipt, uint64_t now_us, uint8_t &refusal);

	// Close the open obligation on a verified rebuild proof. Checked against the *current*
	// registration on every field, and refuses a proof that would re-bind the existing token to a new
	// instance: the new instance clears the residue, it does not inherit the ownership.
	bool offerRebuildProof(uint64_t now_us, uint8_t &refusal);

	// Latch the facility. Sticky by design: what it records is that Phase 5 could not establish that
	// its own residue was gone, and nothing observed later changes what was already true.
	void latchFault(uint8_t refusal, uint64_t now_us);

	// --- the consumer's side -----------------------------------------------------------------

	// A consumer object has been constructed in this process. Takes the next instance number, records
	// whether the object it is replacing retired itself, and notes whether Phase 5 residue may exist.
	// The registration is not grantable until `consumerInitialised` says the object has finished
	// initialising and its Phase 5 residue is clear.
	uint32_t beginConsumer(uint64_t now_us);

	// The consumer finished initialising and cleared its Phase 5 residue. Returns false when it may not
	// be granted ownership, which happens when the object it replaced never retired, and latches the
	// fault in that case. When Phase 5 residue was found and an obligation is open, this is where the
	// rebuild proof is saved -- once, and not overwritten while it is unconsumed.
	bool consumerInitialised(uint64_t now_us);

	// The consumer stopped its run loop, revoked its callbacks and ended its final publish, and is now
	// revoking its identity. Recorded as the teardown proof a later rebuild needs; the instance number
	// is released, so nothing can be granted ownership until a new object registers.
	void retireConsumer(uint64_t now_us);

	// The consumer is about to apply a reserved heading. The first accepted consumption is what moves
	// the obligation from possibly-owned to active; a repeat on the same token keeps it active, so a
	// steady stream of updates is one ownership and not many.
	uint8_t consumeVision(uint64_t owner_token, uint64_t now_us);

	// The consumer ran the cleanup, or found it had nothing to clean. Returns the receipt to publish,
	// filled from the facility's own binding, with `CLEANUP_NONE` when the token is not an obligation
	// this consumer may act on -- in which case there is no receipt to publish at all.
	CleanupReceipt completeCleanup(uint64_t owner_token, uint8_t result);

	// --- read-only diagnostics, for the status topic and the tests ---------------------------

	uint64_t processId() const { return _state.process_id; }
	uint32_t consumerInstance() const { return _state.current_instance; }
	uint32_t priorInstanceUnretired() const { return _state.prior_instance_unretired; }
	uint8_t registration() const { return _state.registration; }
	uint8_t obligation() const { return _state.obligation; }
	uint64_t ownerToken() const { return _state.binding.owner_token; }
	uint64_t flightSessionId() const { return _state.binding.flight_session_id; }
	uint8_t lastRefusal() const { return _state.last_refusal; }
	uint8_t faultReason() const { return _state.fault_reason; }
	bool faulted() const { return _state.fault != 0; }
	uint32_t allocations() const { return _state.allocations; }
	uint32_t cleanupsCompleted() const { return _state.cleanups_completed; }
	uint32_t receiptAttempts() const { return _state.receipt_attempts; }
	uint32_t receiptsAccepted() const { return _state.receipts_accepted; }
	uint32_t rebuildSequence() const { return _state.rebuild_sequence; }
	uint32_t retiredCount() const { return _state.retired_count; }
	uint32_t processRebuilds() const { return _state.process_rebuilds; }
	bool rebuildProofHeld() const { return _state.rebuild_proof.present != 0; }
	bool residueMarked() const { return _state.residue_marker != 0; }
	uint64_t lastChangeUs() const { return _state.last_change_us; }
	const OwnershipBinding &binding() const { return _state.binding; }
	const CleanupReceipt &lastReceipt() const { return _state.last_receipt; }
	uint32_t rebuildProofOldInstance() const { return _state.rebuild_proof.old_instance; }
	uint32_t rebuildProofNewInstance() const { return _state.rebuild_proof.new_instance; }
	uint64_t rebuildProofToken() const { return _state.rebuild_proof.owner_token; }
	uint32_t rebuildProofSequence() const { return _state.rebuild_proof.rebuild_sequence; }
	uint32_t nextInstance() const { return _state.next_instance; }
	uint64_t bootNonce() const { return _state.boot_nonce; }
	uint64_t obligationStartedUs() const { return _state.obligation_started_us; }

	static const char *registrationToken(uint8_t registration);
	static const char *obligationToken(uint8_t obligation);
	static const char *refusalToken(uint8_t refusal);

private:
	// How many teardown proofs the facility can hold at once. Bounded because the plan requires a
	// bounded proof capacity that latches rather than grows: a facility that allocated as records
	// arrived would be an unbounded log on a flight-critical path, and one that silently dropped them
	// would lose the only evidence a rebuild closure is allowed to rest on. Four is enough for the
	// rebuilds one flight can contain, and a flight that exhausts them has something wrong with it
	// that an operator should see.
	static constexpr uint32_t kMaxRetiredRecords = 4;

	struct RetiredRecord {
		uint64_t process_id{0};
		uint32_t instance{0};
		uint64_t owner_token{0};
		uint8_t teardown_proven{0};
		uint8_t consumed{0};
	};

	struct RebuildProofRecord {
		uint64_t process_id{0};
		uint32_t old_instance{0};
		uint32_t new_instance{0};
		uint64_t owner_token{0};
		uint32_t rebuild_sequence{0};
		uint8_t present{0};
	};

	struct State {
		uint64_t process_id{0};
		uint64_t boot_nonce{0};
		uint32_t process_rebuilds{0};

		uint32_t next_instance{0};
		uint32_t current_instance{0};
		uint32_t prior_instance_unretired{0};
		uint8_t registration{CONSUMER_ABSENT};
		uint32_t rebuild_sequence{0};

		// "Phase 5 has written a wheel controller's state in this process and it may not have been
		// cleared." Set when an ownership is reserved and cleared only when one is closed by a receipt
		// or by a rebuild proof, so a consumer object constructed while it stands is constructed over
		// possible residue and has to clear it -- which is what lets a rebuild be closed at all.
		uint8_t residue_marker{0};

		OwnershipBinding binding{};

		// The consumer-object count as it stood when the open obligation was reserved. A consumer
		// object constructed since then ends the attribution this facility can do by identity alone:
		// the wheel topic is latest-value, so a receipt naming the instance that held the reservation
		// may have been written before that object stopped or after it was replaced, and nothing on
		// the wire tells the two apart. The rebuild proof is the closure for that case, and it is a
		// separate terminal state precisely because a receipt cannot be read across a rebuild.
		uint32_t binding_rebuild_seq{0};

		uint8_t obligation{OBLIGATION_NONE};
		uint64_t obligation_started_us{0};
		uint64_t next_token{0};
		uint32_t allocations{0};
		uint32_t cleanups_completed{0};

		CleanupReceipt last_receipt{};
		uint32_t receipt_attempts{0};
		uint32_t receipts_accepted{0};

		RetiredRecord retired[kMaxRetiredRecords]{};
		uint32_t retired_count{0};

		RebuildProofRecord rebuild_proof{};

		uint8_t fault{0};
		uint8_t fault_reason{REGISTRY_OK};
		uint8_t last_refusal{REGISTRY_OK};

		// The stamp of the most recent call that reached the ledger, refusals included: a refusal is
		// recorded in `last_refusal`, so it is a change to what the facility says about itself and
		// hiding it here would make this field disagree with the one next to it. Reported so the status
		// topic can show how recently the registration was exercised, and used by the tests as a coarse
		// "was the ledger touched at all" signal. Whether a *refused* call altered the obligation is
		// asserted on the obligation, the token and the counters, which is where that fact lives.
		uint64_t last_change_us{0};

		// Bumped on both sides of every ledger change so a reader can tell one coherent state from a
		// torn pair. The two modules run on different threads, and the proof that a receipt was read
		// against an unchanged registration is exactly the pair this makes checkable.
		uint32_t snapshot_sequence{0};
	};

	// "An obligation this facility must not allocate over". The two closed states are deliberately
	// excluded: they are terminal for the obligation, and a new owner is what they are waiting for.
	bool obligationIsOpen() const;

	// The latch body, without the snapshot pair around it. Split out because three of the paths that
	// latch a fault are themselves inside a snapshot, and nesting one pair inside another would leave
	// the counter even while a write was in progress -- which is precisely the state a reader is
	// supposed to be able to recognise as unsettled.
	void latchFaultLocked(uint8_t refusal);

	uint8_t refuse(uint8_t refusal);

	// The two sides of a write. The counter is odd while a change is in progress, so a reader that
	// sees an odd value -- or a different even one across its own read -- knows the state it read was
	// not one state. The increment is done with the compiler's own atomic builtins rather than
	// `<atomic>`, because the arbiter's include set is pinned to two standard headers and a facility
	// that could not be compiled by the host suites could not be verified on the host.
	//
	// **How concurrent access is excluded, and why it is not a lock.** A counter alone tells a reader
	// that it read something torn; it does not stop two writers from being inside the ledger at the
	// same time, and it does not make the ordinary fields they both touch safe to access. What
	// excludes them is confinement: every path that reaches this facility -- both module's `Run()`
	// bodies, which is where the wheel consumer's registration lifecycle now runs as well -- executes
	// on `wq:nav_and_controllers`, so there is one writer thread by construction rather than by
	// convention. That is a stronger guarantee than a lock and it needs no primitive this header could
	// not name: the header is deliberately free of PX4 includes so the host suites can execute it, and
	// a kernel lock is not one of the two standard headers it is allowed.
	//
	// `openSnapshot` asserts the confinement rather than trusting it: a writer that finds the counter
	// already odd is a second writer, and that latches `REGISTRY_REFUSED_OVERLAP` -- the ledger stops
	// granting ownership instead of carrying on over a state nobody wrote as one.
	void openSnapshot();
	void closeSnapshot();
	uint32_t liveSequence();

	// Reclaim the teardown records an accepted closure has made irrelevant, so that the bounded proof
	// capacity measures rebuilds that are still open rather than rebuilds that ever happened.
	void consumeRetiredRecords(uint64_t owner_token);

	State _state{};
};

// The facility itself: one per process, not one per object, which is the whole point of it. A new
// process starts with a zeroed one and therefore with no consumer, no obligation and no ledger, so a
// restart cannot inherit the previous process's ownership.
Phase5WheelConsumerRegistry &phase5WheelConsumerRegistry();

class Phase5Rollout
{
public:
	// Who is steering the nose wheel this cycle. `OWNER_NEUTRAL_RESET` is not a steady state: it is
	// the reset that clears the cached wheel heading, held until the controller is seen to read it,
	// and it exists as a named owner so a caller that logs the owner cannot report a release as if it
	// were native steering.
	enum Owner : uint8_t {
		OWNER_NATIVE = 0,         // native PX4 landing/rollout steering, exactly as before Phase 5
		OWNER_PX4_LINE = 4,      // PX4 position/velocity guidance, not vision
		OWNER_VISION = 1,         // fresh Phase 3-style heading evidence is actuating
		OWNER_PRELAND_NEUTRAL = 3, // Phase5 LAND approach: no visual authority
		OWNER_NEUTRAL_RESET = 2,  // the reset holding the cleared wheel heading out of the controller
	};

	enum Reason : uint8_t {
		REASON_NONE = 0,
		REASON_DISABLED = 1,             // P5R_EN off: the stock landing path is untouched
		REASON_NOT_ARMED = 2,
		REASON_AUTO_DISABLED = 3,        // not in a mode that runs the landing controller
		REASON_SESSION_INVALID = 4,      // the session record does not attest this flight
		REASON_SESSION_MISMATCH = 5,     // the record is not the one the evidence is bound to
		REASON_NOT_LANDED = 6,           // pre-landed: native PX4 owns the wheel
		REASON_VISION_ACTIVE = 7,        // fresh valid evidence is actuating
		REASON_MANUAL_OVERRIDE = 8,      // the operator took the yaw axis
		REASON_EVIDENCE_INVALID = 9,     // post-landed, the request that arrived was rejected
		REASON_EVIDENCE_EXPIRED = 10,    // post-landed, valid evidence went stale
		REASON_AWAITING_EVIDENCE = 11,   // post-landed, nothing usable has arrived yet
		REASON_CLEANUP_OWED = 12,        // a carried reset was spent before evidence could take the wheel
		REASON_CLEANUP_SUSPENDED = 13,   // a reset is owed and this cycle had no window to publish it on
		REASON_CACHE_UNCONFIRMED = 14,   // the cached heading could not be proven gone; vision is refused
		// The registration facility refused this cycle's visual authority: no consumer it can
		// attribute the wheel to, an obligation it will not allocate over, or a latched fault. Its own
		// reason, because the remedy is not the camera and not the session -- it is the wheel-consumer
		// module, and an operator told only "cache unconfirmed" would go and look at the wrong thing.
		REASON_OWNERSHIP_REFUSED = 15,
		REASON_PRELAND_NEUTRAL = 16,
		REASON_LINE_ACTIVE = 17,
		REASON_LINE_UNAVAILABLE = 18,
		REASON_LINE_STOPPED = 19,
	};

	// Which existing controller published `fixed_wing_runway_control` on a cycle. The topic has
	// exactly one publisher -- `fw_mode_manager` -- and every one of its publish sites lives inside a
	// controller reached through the mode dispatch, so exactly one of them runs per cycle and a second
	// publish from the arbiter's own path would make two writers in the same cycle. Naming the fact
	// once is what lets the gate below and its caller agree about which cycles are still unowned.
	//
	// `PUBLISHER_NONE` is not "a controller is missing": it is the post-landing rollout window, the
	// one mode in which no controller publishes and the arbiter is therefore the thing that owns the
	// wheel. `PUBLISHER_ELSEWHERE` is the value that keeps the gate fail-closed -- a mode with no
	// publisher that is nonetheless *not* this arbiter's window. Collapsing the two would make every
	// unenumerated mode publishable by default, which is the same as having no gate at all.
	enum WheelPublisher : uint8_t {
		PUBLISHER_NONE = 0,       // the post-landing rollout window: no controller published this cycle
		PUBLISHER_TAKEOFF = 1,    // control_auto_takeoff() / control_auto_takeoff_no_nav()
		PUBLISHER_LANDING = 2,    // control_auto_landing_straight() / control_auto_landing_circular()
		PUBLISHER_ELSEWHERE = 3,  // a mode with no publisher that is not the rollout window
	};

	// The stop speed and dwell the disarm approval is measured against. Both are parameters
	// (`P5R_STOP_SPD`, `P5R_STOP_DWELL`) and both are *monotone*: the parameter may only make the
	// stop criterion stricter, never looser. A threshold raised above 0.3 m/s or a window shortened
	// below 3 s would approve a disarm on motion the plan requires to be observed as a stop, so those
	// values are replaced by the plan's own rather than trusted. A safety knob that can be turned
	// down is not a safety knob.
	static constexpr float kStopSpeedM_s = 0.3f;
	static constexpr uint64_t kDefaultStopDwellUs = 3'000'000;
	static constexpr uint64_t kMaxStopDwellUs = 600'000'000;

	// How old the ground-speed sample behind the stop criterion may be. This is the same 500 ms the
	// landing session already puts on a position sample (`LandingSession::kSampleTtlUs`) and the
	// alignment path puts on a heading (`GroundAlignment::kMaxHeadingAgeUs`); the stop criterion is a
	// statement about motion *now*, so it is held to the freshness every other landing input is.
	//
	// The bound exists because `speed_valid` is the estimator's opinion of a sample, not of its age.
	// `local_position` is a latest-value topic, so a subscriber that stops being updated keeps
	// handing back the last sample with `v_xy_valid` still true; without this test a vehicle whose
	// estimator had stopped would go on looking stationary and the dwell would run to the disarm
	// approval on measurements that were never taken. Freshness is measured against the sample's own
	// stamp rather than the receive cycle, which is what makes re-reading one cached sample age it
	// instead of refreshing it.
	static constexpr uint64_t kSpeedSampleMaxAgeUs = 500'000;

	// The closed heading interval the evidence has to land in. Spelled out rather than taken from
	// `M_PI`, because this file is compiled by the host suites as well as by the firmware and must
	// not depend on a platform's math header exposing the macro.
	static constexpr float kHeadingLimit_rad = 3.14159265358979323846f;

	// How many consumer heartbeats, each strictly newer than the last and than the reset's own
	// publish, end a reset. Two, and not one, because the topic is latest-value: a heartbeat published
	// after the reset is not the same fact as a *read* after it, since the controller may have read
	// the previous content and published the heartbeat afterwards. The second heartbeat's read begins
	// after the first heartbeat was published, and the first was published after the reset was stamped;
	// so the second read saw the neutral. That is a proof of consumption rather than a bet on the
	// consumer's rate, which is the difference between this and a timeout.
	static constexpr uint8_t kResetAcksNeeded = 2;

	// The bound on active sending, per logical cleanup obligation: at most this many *actual final*
	// neutral frames, or this long from the obligation's first actual publish, whichever comes first.
	// A hold that is still going after either bound is not waiting for a read, it is waiting for a
	// controller that is not going to read -- and a wheel held neutral forever is its own failure.
	// Evaluation cycles the arbiter could not publish on are not counted: they send nothing, so they
	// cost the controller nothing.
	static constexpr uint32_t kMaxNeutralFrames = 100;
	static constexpr uint64_t kMaxNeutralWindowUs = 2'000'000;

	// The attitude controller's own freshness bound on `fixed_wing_runway_control`
	// (`hrt_elapsed_time(&runway_control.timestamp) < 1_s`). It is the second, publish-free route to
	// proving the cached heading is gone: once the topic has been stale for this long, the consumer's
	// *disabled* branch is the only one it can take, and that branch resets the integrator and clears
	// the cached setpoint itself. Mirrored here rather than taken from the consumer, because the
	// arbiter is compiled without PX4 headers and because this is a contract between the two, not a
	// private constant of the reader.
	static constexpr uint64_t kRunwayControlFreshnessUs = 1'000'000;

	struct Inputs {
		bool enabled{false};       // P5R_EN
		bool armed{false};
		bool auto_enabled{false};  // the mode that runs the landing controller is selected

		// PX4's own authority boundary. Never a substitute for a contact measurement.
		bool landed{false};

		// Current session was actually airborne; only LAND may suppress pre-contact steering.
		bool prelanding_neutral{false};

		// The landing-session record. `session_valid` is the record attesting this flight at all;
		// `session_matches` is it being the session the evidence is bound to. Kept separate so the
		// verdict can name which one failed.
		bool session_valid{false};
		bool session_matches{false};

		// `session_key` is the identity the latch belongs to (the armed-session id). A change clears
		// everything the previous session latched: a latch is not transferable between flights.
		uint64_t session_key{0};

		// Fresh Phase 3-style heading evidence, already converted to a PX4 NED ground heading by the
		// unchanged Phase 3 path. `evidence_received` is "a request arrived this cycle", which is what
		// separates "the bridge went quiet" from "the bridge is sending and being refused" in the
		// operator-facing reason.
		bool evidence_received{false};
		bool evidence_fresh{false};
		bool evidence_valid{false};
		bool evidence_session_matches{false};
		float evidence_heading_rad_ned{NAN};

		// The operator has taken the yaw axis. Not an exit from the session: the rollout keeps being
		// arbitrated, but visual authority is released.
		bool manual_override{false};

		// Post-landing ground speed, PX4-estimated. `speed_valid` is the estimator's own validity.
		bool speed_valid{false};
		float ground_speed_m_s{NAN};

		// The instant `ground_speed_m_s` is a measurement *of*, taken from the message the estimator
		// published rather than from the cycle that read it. Zero means "no usable stamp", which is
		// not freshness: a sample that cannot say when it was taken cannot be a statement about now.
		//
		// This is deliberately the sample's own clock and not the reader's. The topic is latest-value,
		// so a cycle that re-reads the previous sample must not renew it -- a dwell advanced on a
		// sample that is merely being handed back is a dwell advanced on no evidence at all. The
		// caller passes the stamp it read, and the age falls out of the difference to `now_us`.
		uint64_t speed_sample_us{0};

		// The stop criterion. Each is clamped to the plan's own value by `stopSpeedBound` /
		// `stopDwellBound` inside `evaluate`, so a caller cannot loosen either one by passing a value.
		float stop_speed_m_s{kStopSpeedM_s};
		uint64_t stop_dwell_us{kDefaultStopDwellUs};

		// The wheel controller's own heartbeat: the timestamp of the newest `landing_gear_wheel`
		// publication the caller has seen, zero when it has seen none. That topic has exactly one
		// publisher -- `FixedwingAttitudeControl` -- which writes it once per one of its own cycles, so
		// a strictly newer stamp is a completed read of whatever `fixed_wing_runway_control` held when
		// that cycle began. It is the only evidence this arbiter can have that a reset it published
		// was actually consumed; see `kResetAcksNeeded`.
		//
		// Zero means "never seen", and it holds the reset rather than ending it. That is the direction
		// that fails closed: a hold is the wheel neutral, which is the state the reset exists to reach
		// anyway, while a reset ended on no evidence is the stale cached heading this whole type is
		// here to prevent.
		uint64_t wheel_consumer_heartbeat_us{0};

		// Which controller is publishing `fixed_wing_runway_control` on the cycle being evaluated.
		// Only two of the four values carry the verdict into the topic -- the rollout window, where
		// the caller publishes the verdict itself, and the landing controllers, which apply it into
		// their own frame. On the other two the arbiter's content never reaches the wheel, so a
		// neutral it "issued" there was not sent and must not be counted against the send bound.
		//
		// Defaulted to the rollout window, which is the only cycle on which `evaluate` is the whole
		// story and the only one a caller with no mode dispatch can be modelling. The manager never
		// relies on the default: `phase5_rollout_wheel_publisher()` is exhaustive and answers
		// `PUBLISHER_ELSEWHERE` for anything it does not recognise.
		WheelPublisher publisher{PUBLISHER_NONE};

		// The stamp of the newest `fixed_wing_runway_control` frame this manager has published, from
		// any of its publish sites, or zero when it has published none. It is what the consumer's own
		// freshness test is measured against, so the arbiter can tell when the topic has gone stale
		// enough that the consumer must have taken its disabled branch. See
		// `kRunwayControlFreshnessUs`.
		uint64_t last_wheel_publish_us{0};

		// The process's registration facility, or null.
		//
		// Null is the Phase 3 baseline and the whole of it: with no facility attached the arbiter
		// makes exactly the decisions it made before this existed, publishes `PURPOSE_LEGACY`, and
		// matches nothing against any ledger. That is not a fallback path but the ordinary one for a
		// caller that has not opted in, and it is why the Phase 3 takeoff ground roll cannot be
		// affected by a facility it never consults.
		//
		// Non-null adds two things and only two: the vision branch below refuses visual authority when
		// the facility will not allocate or re-affirm an obligation for it, and the verdict carries the
		// purpose and the token the consumer needs to recognise this cycle's arbitration.
		Phase5WheelConsumerRegistry *phase5_registry{nullptr};
		bool line_tracking_enabled{false};
		// Final LAND after this session was airborne. This admits PX4-only heading/cleanup before
		// landed, not visual authority or stop/disarm. Guidance freshness is checked independently.
		bool line_prelanding_window{false};
		bool line_guidance_valid{false};
		bool line_stopped{false};
		float line_heading_rad_ned{NAN};

	};

	// The caller-owned latch. Everything in it is set by `evaluate()` and survives between cycles;
	// the caller assigns a default one exactly when it wants the rollout forgotten. A session change
	// is detected from `Inputs::session_key` and clears it without the caller having to remember.
	struct State {
		uint64_t session_key{0};
		bool latched_vision{false};      // a visual heading has been applied and may be cached
		// A reset cycle is owed but could not be spent yet, because the cycle it was owed on was not
		// one this arbiter was allowed to publish a release on. Carried rather than dropped: the
		// cached heading it exists to clear does not go away by being ignored, and discharging it on
		// the next publishable cycle is what keeps a heading from one session from surviving into
		// the next one.
		bool neutral_owed{false};
		// The reset the release published has not been seen to be consumed yet, so it is being held.
		// The whole hold is these four fields: when it started (which is also the stamp the reset was
		// published with), how many heartbeats have counted towards it, the newest of them, and the
		// alarm the release was published with, which the hold reports unchanged.
		bool reset_pending{false};
		uint64_t reset_started_us{0};
		uint64_t reset_ack_us{0};
		uint8_t reset_acks{0};
		bool reset_alarm{false};

		// The send bound, per obligation rather than per epoch. `obligation_started_us` is the stamp
		// of the obligation's *first* actual neutral publish and `reset_frames` counts the actual
		// final neutral frames since. Neither is rewound when an epoch is invalidated -- how much the
		// controller has already been sent is a fact about the obligation, and restarting the count
		// on the next safe window is exactly the unbounded sending the bound exists to stop.
		uint64_t obligation_started_us{0};
		uint32_t reset_frames{0};

		// The send bound ran out without the cache being proven gone. Latched, and the one state the
		// arbiter does not leave on its own: cleanup publishing stops, new visual authority is refused
		// and the operator is told. It is deliberately not cleared by the disabled-branch proof either
		// -- once the arbiter has spent its whole budget failing to talk to the wheel controller,
		// handing the wheel back on a later observation is a claim about a controller whose behaviour
		// over the interval is not accounted for. See `kMaxNeutralFrames`.
		bool cleanup_fault{false};

		// The publish-free proof's arm. A heartbeat stamped when the topic was already past the
		// consumer's freshness bound does not by itself prove anything -- the read behind a heartbeat
		// began before the heartbeat was stamped, so that read could still have been inside the bound.
		// It is the *next* heartbeat, strictly later, that proves a read began after the topic had
		// gone stale, and that read is the one that takes the disabled branch. Held per obligation
		// like the send budget, and cleared with it.
		uint64_t stale_heartbeat_us{0};

		bool evidence_usable_seen{false};// usable evidence was actuated at least once this session
		bool dwell_active{false};
		uint64_t dwell_start_us{0};
		uint32_t reset_cycles{0};        // diagnostic: how many releases this rollout has cost
		uint8_t last_reason{REASON_NONE};

		// The cycle the dwell last ran on. Kept so that a clock that moved *backwards* is caught
		// even when it did not move back past the start: 1 s -> 4 s -> 3.5 s leaves a dwell that
		// began at 1 s and silently re-reads 3.5 s as 2.5 s of settling, which is time the vehicle
		// did not spend on the ground. A regression is a regression whatever it is relative to, so
		// the comparison is against the last cycle as well as against the start.
		//
		// Appended after every declaration the baseline carries rather than placed beside
		// `dwell_start_us`, where it reads: this State is a struct Phase 3 code holds, and a field
		// inserted in the middle of one moves every declaration after it. The differential suite
		// requires the baseline's declarations to stay a prefix of this one and names this field as
		// the only addition, so the addition goes at the end.
		uint64_t dwell_last_us{0};

		// The stamp of the last speed sample the running dwell actually consumed. The three fields
		// above are all about *when the arbiter ran* -- the cycle the dwell began on, and the cycle it
		// last ran on -- and none of them says anything about the samples in between. Freshness does
		// not close that either: it asks whether the current sample is a measurement of now, and a
		// schedule that stopped for four seconds and then resumed hands the arbiter a start, an end,
		// and two samples that are each perfectly fresh, with nothing at all covering the interval
		// between them. The elapsed time would then be credited as settling nobody measured, and
		// `disarm_ready` is what Commander reads.
		//
		// The boundary this records is the evidence's rather than the schedule's: a sample stands for
		// the interval from its own stamp up to `kSpeedSampleMaxAgeUs` past it, so the dwell may only
		// be charged for a stretch in which each sample's interval meets the next one's. The samples
		// that make up the interval are ordered: a stamp below the one recorded here is a sample from
		// before the interval rather than the next one in it, so it begins the interval again rather
		// than being charged against it. A stamp equal to the recorded one is a sample that did not
		// move -- an estimator republishing a cached sample, which is ordinary -- and holds the dwell
		// it already has. Appended for the same reason `dwell_last_us` is, and named with it in the
		// differential suite's `DECLARED_NEW_STATE_FIELDS`.
		uint64_t dwell_sample_us{0};
		bool line_mode_active{false};
	};

	struct Verdict {
		// The rollout arbitration is in force for this flight: the feature is on, the vehicle is armed
		// in an automatic mode, and the session record attests it. This is the scope the Commander
		// disarm deferral is bound to, and it is *not* the same question as who owns the wheel --
		// pre-landed, the session is live while native PX4 still owns the wheel.
		bool session_active{false};

		// True when this arbiter owns the content of the wheel-control publish this cycle. When it is
		// false the caller must publish its stock landing fields, byte for byte, unchanged.
		//
		// It says "this arbiter is willing to own the cycle", not "this arbiter's content reached the
		// topic": the arbiter is asked before the controller for the cycle has published, so it cannot
		// know which one ran. `arbiterOwnsWheelContent()` composes this flag with that publisher, and
		// it -- not this field -- is what a status topic may report as the ownership.
		bool authoritative{false};

		Owner owner{OWNER_NATIVE};
		uint8_t reason{REASON_NONE};

		// The fields the caller copies into `fixed_wing_runway_control`. Only meaningful when
		// `authoritative` is true.
		bool wheel_enabled{false};
		bool wheel_neutral{false};
		float wheel_heading_rad{NAN};

		bool vision_authority{false};     // evidence is actuating on this cycle

		// This cycle is the release: the first cycle of a reset, and the only one a release is counted
		// on. `reset_cycles` counts these, so a release that then has to be held still counts once.
		bool neutral_reset_issued{false};

		// The release is being held because the wheel controller has not yet been seen to read it.
		// True on the release cycle too, and on every cycle after it until `kResetAcksNeeded`
		// heartbeats newer than the release have been observed. A caller asking whether the wheel may
		// take a heading again has to ask this rather than `neutral_reset_issued`: while it is true the
		// cached visual heading may still be in the controller, and a NAN publish would preserve it.
		bool reset_pending{false};

		// A cleanup obligation exists and this cycle had no window to publish it on -- the arbiter is
		// not the authority, the mode is one that publishes its own wheel fields, or the operator has
		// the yaw stick. The obligation is *carried*, not dropped: nothing has been proven about the
		// cached heading, and pretending otherwise is how a heading from one flight survives into the
		// next. Reported so a reader can tell "the release is holding" from "the release is stuck".
		bool cleanup_suspended{false};

		// The cached visual heading is not proven gone. True for every cycle an obligation is
		// outstanding, published or not, and while the send-bound fault is latched. New visual
		// authority is refused for as long as it holds: the arbiter may not hand the wheel a fresh
		// heading while it cannot show that the previous one was cleared.
		bool cache_unconfirmed{false};

		// The send bound ran out with the cache still unproven, so cleanup publishing has stopped and
		// the state will not clear itself. Severe, and separate from `alarm`: that one is about losing
		// evidence, this one is about a wheel controller the arbiter can no longer talk to. Only an
		// operator can end it, and the acceptance criteria are not met while it stands.
		bool cleanup_fault{false};

		// How many actual final neutral frames this obligation has cost so far. Reported so the bound
		// is auditable rather than trusted; it counts frames that reached the wheel, so an evaluation
		// cycle with no window does not advance it.
		uint32_t neutral_frames_sent{0};

		bool alarm{false};                // usable evidence was lost: report it to the operator

		// The stop criterion cannot be measured this cycle: a live session is holding the disarm
		// deferral below, and the ground-speed sample the only way out of that deferral is defined on
		// is not valid. Its own field rather than folded into `alarm` above, because the two are
		// different subjects with different remedies -- `alarm` is about visual heading evidence, and
		// an operator told only "alarm" could not tell which of the two to go and look at.
		//
		// It reports a condition, not a remedy. It does not release the deferral and it is not a
		// timeout: handing the decision back to Commander's landed-only timer would disarm an aircraft
		// whose stop was never measured, which is the outcome the plan's "never timer-only Phase5
		// disarm" forbids. Raising it to the operator is the caller's job; this field is the condition
		// the caller raises on.
		bool stop_evidence_alarm{false};

		// The disarm approval. `defer_disarm` is the request to Commander to hold its landing
		// auto-disarm; `disarm_ready` is the approval, and is only ever true after the dwell has run
		// out on continuously valid speed samples.
		bool defer_disarm{false};
		bool disarm_ready{false};
		uint64_t stop_dwell_elapsed_us{0};

		// --- the registration facility's side of the same cycle -----------------------------------
		//
		// These four are additive and change nothing about the fields above. With no facility attached
		// they are `PURPOSE_LEGACY`, zero and false, which is precisely what a Phase 3 consumer must
		// see: a purpose it does not recognise is not a Phase 5 claim, so nothing is matched against
		// any ledger and the wheel path behaves as it always did.

		// What this cycle's arbitration is for, and the immutable token of the obligation it belongs
		// to. Reported for the *status* topic rather than for the wheel frame: the frame's own content
		// is the three wheel fields and nothing else, and the consumer pairs the frame it read with the
		// status of the same arbitration cycle to learn which reservation it is looking at. A cleanup
		// that the arbiter had no window to publish still carries `PURPOSE_PHASE5_CLEANUP` and the
		// token here, which is what lets a consumer clear the wheel on its own initiative during a
		// stretch the arbiter cannot publish on at all.
		uint8_t frame_purpose{PURPOSE_LEGACY};
		uint64_t ownership_token{0};

		// True on the cycle a new owner and its token were reserved rather than an existing reservation
		// re-affirmed. Reported so that "this is a new ownership" and "this is the same one again" are
		// distinguishable without reading the facility, which is what the differential and production
		// tests assert on.
		bool ownership_allocated{false};

		// The facility refused this cycle's visual authority, and why. Separate from `alarm`, which is
		// about losing evidence: here the evidence may be perfectly good and the wheel is still not
		// handed to it, because the facility cannot say which live consumer would take it. The wheel is
		// native's for the cycle and no visual heading is latched.
		bool ownership_refused{false};
		uint8_t ownership_refusal{REGISTRY_OK};

		// The facility's ledger and latch, reported so the operator-facing status can show what the
		// arbitration was actually attributed to rather than only what it decided.
		uint8_t registry_obligation{OBLIGATION_NONE};
		bool registry_fault{false};
	};

	// Evaluate one cycle. `state` carries the latch across cycles and is updated in place.
	static Verdict evaluate(const Inputs &inputs, uint64_t now_us, State &state);

	// True when this cycle's wheel-control content is the arbiter's -- the question a published
	// ownership has to answer, and the one `authoritative` alone cannot. Of the four publishers, two
	// carry the verdict into `fixed_wing_runway_control` and two do not:
	//
	//   * `PUBLISHER_NONE` (the rollout window): the caller publishes the verdict itself, so the
	//     arbiter's content is what reaches the controller whenever `authoritative` holds.
	//
	//   * `PUBLISHER_LANDING`: the landing controllers apply the verdict into their own frame before
	//     publishing it, so the content is the arbiter's here too, even though the caller's own
	//     publisher must stay out of the cycle.
	//
	//   * `PUBLISHER_TAKEOFF`: the takeoff controllers publish their own wheel fields and never
	//     consult the verdict. `landed` is *forced* true through the early takeoff phase by
	//     `FixedwingLandDetector`, so the arbiter is `authoritative` there while its content is
	//     nevertheless not what the wheel controller was handed.
	//
	//   * `PUBLISHER_ELSEWHERE`: no controller published this topic and the caller's publisher is
	//     refused, so nothing of the arbiter's reached the wheel either.
	//
	// Separate from `wheelPublishAllowed` because the two answer different questions about the same
	// cycle -- "may the caller publish" and "did the arbiter's content reach the controller" -- and
	// they disagree in exactly the landing mode, where the caller must not publish and the arbiter's
	// content is nonetheless the one actuating.
	static bool arbiterOwnsWheelContent(const Verdict &verdict, WheelPublisher publisher);

	// True when this cycle is one the arbiter may publish the wheel fields on. Two conditions, each
	// a way a plausible simplification would be unsafe:
	//
	//   * `authoritative` must hold. It already carries P5R_EN, armed, an automatic mode, a live
	//     session and PX4's own landed estimate, so this is not a second copy of that decision.
	//
	//   * No other controller may have published this cycle, *and* the mode must be the rollout
	//     window. This is the condition that keeps a takeoff ground roll safe, and it is not
	//     redundant with the one above: `landed` is *forced* true through the early takeoff phase by
	//     `FixedwingLandDetector`, so `authoritative` is true there too, and a publisher gated on the
	//     verdict alone would overwrite the takeoff state machine's own frame. It is keyed on who
	//     published rather than on a list of forbidden modes so that a mode added later cannot
	//     silently become a second writer -- and `PUBLISHER_ELSEWHERE` is what makes that true for a
	//     mode the caller does not know about, rather than only for the modes it thought of.
	//
	// Written in terms of `arbiterOwnsWheelContent` plus the window, so that what this gate permits
	// and what the caller reports as its ownership cannot come apart.
	static bool wheelPublishAllowed(const Verdict &verdict, WheelPublisher publisher);

	static const char *ownerToken(Owner owner);
	static const char *reasonToken(uint8_t reason);
	static const char *reasonText(uint8_t reason);

	// The dwell the approval is measured against, with an out-of-range parameter replaced by the
	// default rather than trusted. Public so the published status can report the bound that was
	// actually applied rather than the raw parameter, which is not the same number when the
	// parameter is unset.
	static uint64_t stopDwellBound(uint64_t requested);

	// Whether the ground-speed sample stamped `sample_us` may be read as a statement about `now_us`.
	//
	// Three ways for it not to be, and all three are refusals rather than clamps. No stamp at all: a
	// sample that does not say when it was taken cannot be aged, and treating it as fresh is the
	// unbounded case this bound exists to remove. A stamp in the future: the estimator's clock and
	// this one are then not the same clock, and no age can be inferred from the difference. A stamp
	// older than the bound: the measurement is about a moment the vehicle has left.
	//
	// Deliberately not `now_us - sample_us <= max_age_us` written directly, because that expression
	// is true for a future stamp under unsigned wraparound and true for a zero stamp at t=0.
	static bool speedSampleFresh(uint64_t sample_us, uint64_t now_us,
				     uint64_t max_age_us = kSpeedSampleMaxAgeUs);

	// The stop speed, with a value that would loosen the criterion replaced by the plan's own. Non-
	// finite and non-positive values are clamped for the same reason: `ground_speed < NaN` is false,
	// so an unset threshold would silently stop the dwell from ever running.
	static float stopSpeedBound(float requested);

	// --- the Commander's side of the same contract -------------------------------------------
	//
	// Commander holds the landing auto-disarm while a Phase 5 session is asking for it, and the
	// asking happens over the status topic. That makes the *reading* of the request part of this
	// contract, not the reader's private business: whether a stale topic, a foreign protocol or a
	// missing publisher counts as "still asking" has to be decided in one place, and the answer has
	// to be "no" for all three. It lives here rather than in Commander so that it can be executed on
	// the host instead of only read, which is where every other Phase 5 policy is verified.
	//
	// `kStatusProtocolVersion` mirrors `Phase5RolloutStatus.msg`'s `PROTOCOL_VERSION`; the snapshot
	// suite asserts the two are equal, because a mismatch would silently stop the deferral.
	static constexpr uint16_t kStatusProtocolVersion = 1;
	static constexpr uint64_t kStatusMaxAgeUs = 500'000;

	// The fields of the published status the deferral decision needs. A view rather than the message,
	// so this stays free of uORB and the caller does the copying.
	struct StatusView {
		bool received{false};        // a message was actually read this cycle
		uint64_t timestamp{0};       // the publisher's own timestamp, in the same epoch as `now_us`
		uint16_t protocol_version{0};
		bool session_active{false};
		bool disarm_ready{false};
		bool defer_disarm{false};
	};

	// True while an accepted Phase 5 session is asking for the landing auto-disarm to be held.
	// Fails closed on every way of not knowing: no topic, a publisher that stopped, a message from a
	// build that speaks a different contract.
	//
	// The freshness bound catches a publisher that *stopped* and nothing else. It is not a bound on
	// how long a live session may hold the suppression: the publisher is the mode manager, which
	// re-stamps the topic every cycle, so a reader sees the age of one cycle rather than of the
	// request. A session that is alive and asking holds the suppression for as long as it asks, which
	// is why the condition that can make it ask forever -- a stop criterion with no valid speed to
	// measure -- has to reach the operator rather than rely on a timeout. See
	// `Verdict::stop_evidence_alarm`.
	//
	// Defined in the header rather than in the .cpp, so that reading the request costs its reader
	// nothing but this include. Commander has no other use for the runway_takeoff library, and the
	// reason it can take this header without taking that library is the same reason the rest of this
	// type is verifiable on the host: no PX4 headers, no uORB, no state.
	static constexpr bool deferLandingDisarm(const StatusView &status, const uint64_t now_us,
			const uint64_t max_age_us = kStatusMaxAgeUs)
	{
		// Every branch here is a "no". The deferral suppresses a safety behaviour the vehicle would
		// otherwise perform, so the only thing that may switch it on is a request this build can fully
		// account for. Anything else -- a topic nobody published, a publisher that stopped, a protocol
		// from a different build -- is indistinguishable from "nothing is asking".
		if (!status.received || status.protocol_version != kStatusProtocolVersion) {
			return false;
		}

		// A timestamp in the future is not freshness: it means the publisher's clock and this one are
		// not the same clock, and no age can be inferred from it.
		if (status.timestamp == 0 || now_us < status.timestamp
		    || now_us - status.timestamp > max_age_us) {
			return false;
		}

		// The session's own verdict decides the rest. A session that has approved the disarm is no
		// longer asking for it to be held, and a session that is not live has no standing to ask.
		if (!status.session_active || status.disarm_ready) {
			return false;
		}

		return status.defer_disarm;
	}

private:
	// The release reason, in the order the operator would want to hear it. `usable_ever_seen` is the
	// state's own record of whether this session ever actuated on evidence, and it is what separates
	// "the bridge went quiet" from "no bridge was ever heard from" -- two conditions with the same
	// empty inputs and completely different causes.
	static uint8_t releaseReason(const Inputs &inputs, bool usable_ever_seen);

	// Publish a reset: clear the latch, record the obligation as one being held, and count the
	// release. `now_us` is the stamp the caller publishes the reset under, which is what the
	// heartbeats that end the hold are compared against.
	static void beginReset(State &state, uint64_t now_us, uint8_t reason, bool alarm);

	// Charge one actual final neutral frame to the obligation in progress, stamping the window's
	// start on the first of them. Called only where the neutral really reached the wheel.
	static void countNeutralFrame(State &state, uint64_t now_us);

	// Drop the accumulated consumption evidence without discharging the obligation. Used on every
	// cycle that breaks the continuity the proof is defined over: a foreign publish, a mode or landed
	// change, the arbiter losing its window, the operator taking the stick.
	static void invalidateResetEpoch(State &state);

	// Spend one heartbeat towards the pending reset, and end the hold on the last one it needs. A
	// heartbeat that is not strictly newer than the reset, or not strictly newer than the last one
	// counted, is not spent: the caller may read the same sample on two of its cycles, and one read
	// of the neutral is not two.
	//
	// Also recognises the second, publish-free proof: a heartbeat taken while `fixed_wing_runway_
	// control` had already gone stale past the consumer's own freshness bound, which forces the
	// consumer down its disabled branch -- the one that resets the integrator and clears the cached
	// setpoint without any help from this arbiter. That proof does not depend on what the topic
	// carried, so it is spent on every cycle; the heartbeat count above is spent only on a cycle the
	// arbiter owns, because a read only says something about the reset when the reset is what the
	// topic held. Returns true when the cache is proven clear.
	static bool advanceResetAcks(const Inputs &inputs, State &state, bool authoritative);

	// True when a neutral issued on this cycle would actually become the final content of
	// `fixed_wing_runway_control`. The two publishers that carry the verdict do; the takeoff
	// controllers publish wheel fields of their own and never read it, and a mode with no publisher
	// that is not the rollout window leaves the caller's publisher refused, so on both of those the
	// neutral is issued and never sent.
	static bool neutralWouldBeSent(WheelPublisher publisher);

	// --- the registration facility, from the arbiter's side ------------------------------------
	//
	// Three no-ops, each of which is a no-op *only* when no facility is attached. Written as functions
	// rather than inlined at their call sites because the call sites are the branches that retire the
	// latch, and the latch is retired in five places for five different reasons -- a session change, an
	// exit, leaving the ground, a cleanup that was owed, a release. A rule about what the facility has
	// to be told belongs in one place, or it will be told in four of the five.

	// The reserved heading has to come out of the wheel. Idempotent in the facility, so calling it
	// from every branch that retires the latch costs nothing and cannot double-up an obligation.
	static void markRegistryOwed(const Inputs &inputs, uint64_t now_us);

	// Phase 5 could not establish that its own residue is gone. Latched in the facility, which then
	// refuses every new owner until an operator resolves it.
	static void markRegistryFault(const Inputs &inputs, uint8_t refusal, uint64_t now_us);

	// Stamp the purpose and the immutable token the wheel consumer has to see. The token comes from
	// the facility, never from the caller, and is only named when the ledger actually holds an
	// obligation: a purpose with no token would ask a consumer to match a cleanup against nothing.
	static void stampPurpose(const Inputs &inputs, Verdict &verdict, uint8_t purpose);
};

} // namespace runwaytakeoff
