/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
#include "Phase5Rollout.h"

namespace runwaytakeoff
{

namespace
{
// The wheel fields every reset cycle carries, held or released. `wheel_steering_neutral` is the only
// clearing mechanism in the tree -- a NAN heading preserves the cached setpoint rather than clearing
// it -- so a cycle that means to clear the wheel has to set it, and a cycle that is holding a clear
// that has not been read yet has to set it again.
void applyNeutralWheel(Phase5Rollout::Verdict &verdict)
{
	verdict.wheel_enabled = true;
	verdict.wheel_neutral = true;
	verdict.wheel_heading_rad = NAN;
}
} // namespace

// =================================================================================================
// The Phase 5 wheel-consumer registration facility
// =================================================================================================

Phase5WheelConsumerRegistry &phase5WheelConsumerRegistry()
{
	// One per process, which is the whole point of it: an identity it hands out survives the rebuild of
	// either module object and is lost only when the process is. A fresh process starts from a zeroed
	// instance, so it comes up with no consumer, no obligation and no ledger, and inherits nothing --
	// which is why a restart needs no detection to be safe.
	static Phase5WheelConsumerRegistry registry{};
	return registry;
}

uint32_t Phase5WheelConsumerRegistry::liveSequence()
{
	return __atomic_load_n(&_state.snapshot_sequence, __ATOMIC_ACQUIRE);
}

void Phase5WheelConsumerRegistry::openSnapshot()
{
	// The increment is spelled with a local of the counter's own type: `uint32_t` is `unsigned long`
	// on some of the toolchains this firmware is built by and `unsigned int` on others, and the
	// builtins require the operand type to match the pointer's exactly.
	const uint32_t one = 1u;
	const uint32_t previous = __atomic_fetch_add(&_state.snapshot_sequence, one, __ATOMIC_SEQ_CST);

	if ((previous & 1u) != 0u) {
		// Two writers are inside the ledger at once, so the state the two of them are building is not
		// one state and no reader can be told a coherent thing about it.
		//
		// This is not expected to be reachable, and that is the point of testing for it rather than
		// documenting it: the facility is written from a single thread *by construction* -- every path
		// that reaches it runs on `wq:nav_and_controllers`, which is the queue both modules run on, and
		// the consumer's registration lifecycle was moved onto that queue precisely so that the claim
		// is structural rather than a comment. A kernel lock cannot be named from a header that has to
		// stay free of PX4 includes, so confinement is the mechanism; an odd counter here is that
		// confinement broken, and the answer for a ledger that cannot account for its own contents is
		// the plan's: stop granting ownership and latch, rather than carry on and hope the interleaving
		// was benign. `latchFaultLocked` takes no snapshot of its own, so this cannot recurse.
		latchFaultLocked(REGISTRY_REFUSED_OVERLAP);
	}
}

void Phase5WheelConsumerRegistry::closeSnapshot()
{
	const uint32_t one = 1u;
	__atomic_fetch_add(&_state.snapshot_sequence, one, __ATOMIC_SEQ_CST);
}

RegistrationSnapshot Phase5WheelConsumerRegistry::snapshot()
{
	const uint32_t sequence = liveSequence();

	RegistrationSnapshot snap{};
	snap.sequence = sequence;
	snap.process_id = _state.process_id;
	snap.consumer_instance = _state.current_instance;
	snap.rebuild_sequence = _state.rebuild_sequence;
	snap.registration = _state.registration;
	snap.obligation = _state.obligation;
	snap.owner_token = _state.binding.owner_token;

	// The fields above are copied without a lock, which is only safe because of this second read: the
	// two modules run on different threads, so a value copied while a write was in flight is not one
	// state. Marking the result unsettled -- by forcing the sequence odd -- makes that visible to the
	// caller rather than leaving it to compare two plausible-looking halves. A torn 64-bit field is
	// covered by the same mechanism, because a write is the only thing that can tear one.
	if (liveSequence() != sequence) {
		snap.sequence = sequence | 1u;
	}

	return snap;
}

bool Phase5WheelConsumerRegistry::obligationIsOpen() const
{
	return _state.obligation == OBLIGATION_POSSIBLY_OWNED
	       || _state.obligation == OBLIGATION_ACTIVE
	       || _state.obligation == OBLIGATION_OWED;
}

uint8_t Phase5WheelConsumerRegistry::refuse(const uint8_t refusal)
{
	_state.last_refusal = refusal;
	return refusal;
}

void Phase5WheelConsumerRegistry::latchFaultLocked(const uint8_t refusal)
{
	if (_state.fault != 0) {
		return;
	}

	_state.fault = 1;
	_state.fault_reason = refusal;

	// A terminal closure is left standing: what it recorded is still true, and overwriting it with the
	// fault would erase the only evidence that the heading it named was accounted for.
	if (obligationIsOpen() || _state.obligation == OBLIGATION_NONE) {
		_state.obligation = OBLIGATION_FAULT;
	}
}

void Phase5WheelConsumerRegistry::latchFault(const uint8_t refusal, const uint64_t now_us)
{
	openSnapshot();
	latchFaultLocked(refusal);
	_state.last_change_us = now_us;
	closeSnapshot();
}

void Phase5WheelConsumerRegistry::settleProcessIdentity(const uint64_t boot_nonce)
{
	if (boot_nonce == 0) {
		// Nothing to settle, and nothing to forget: an unsettled facility refuses every new owner, so
		// a boot identity that never arrived is a closed door rather than an open one.
		return;
	}

	openSnapshot();

	if (_state.boot_nonce == 0) {
		_state.boot_nonce = boot_nonce;
		_state.process_id = boot_nonce;

	} else if (boot_nonce != _state.boot_nonce) {
		// The object that reports this identity was rebuilt inside this process. Recorded, and
		// deliberately not applied to `process_id`: an identity that changed when a module was rebuilt
		// is exactly the masquerade the plan forbids, because a binding issued before the rebuild
		// would then name a process that no longer exists and every open obligation would become
		// unclosable -- the failure this facility exists to prevent, arrived at by trying to detect it.
		_state.process_rebuilds++;
		_state.boot_nonce = boot_nonce;
	}

	closeSnapshot();
}

uint8_t Phase5WheelConsumerRegistry::reserveVision(const uint8_t owner, const uint64_t flight_session_id,
		const uint64_t now_us, OwnershipBinding &out, bool &allocated)
{
	allocated = false;
	out = OwnershipBinding{};

	openSnapshot();

	uint8_t result = REGISTRY_OK;

	if (_state.fault != 0 || _state.obligation == OBLIGATION_FAULT) {
		result = refuse(REGISTRY_REFUSED_FAULT_LATCHED);

	} else if (_state.process_id == 0) {
		result = refuse(REGISTRY_REFUSED_NO_PROCESS);

	} else if (flight_session_id == 0) {
		// A caller that cannot name the session it is acting for has no standing to claim that
		// session's wheel. The arbiter reaches here only on a session its record already attests, so
		// this is a second lock on the same door rather than a policy of its own.
		result = refuse(REGISTRY_REFUSED_PURPOSE);

	} else if ((_state.obligation == OBLIGATION_POSSIBLY_OWNED || _state.obligation == OBLIGATION_ACTIVE)
		   && _state.binding.owner == owner
		   && _state.binding.flight_session_id == flight_session_id
		   && _state.binding.process_id == _state.process_id
		   && _state.binding.consumer_instance == _state.current_instance
		   && _state.registration == CONSUMER_GRANTABLE) {
		// The reservation this caller is already acting under, re-affirmed. Not a new allocation and
		// not a new token: the heading a consumer may be holding is the one this token names, and
		// giving it a second token would leave the first one unclosable.
		//
		// Re-affirming is deliberately limited to the two states a heading can still be *actuating*
		// in. An `OWED` obligation is one the ledger has already decided must come out of the wheel,
		// and re-affirming it would let the same token carry a heading again with the cleanup that was
		// demanded still unperformed -- the recovery the plan allows is an acknowledgement or a rebuild
		// proof, and neither of those is this call. It falls to the `obligationIsOpen` arm below, which
		// refuses it, so a manager that keeps publishing while a cleanup is owed is refused rather than
		// resumed.
		out = _state.binding;

	} else if (obligationIsOpen()) {
		// Something is open that this caller may not publish over -- another session's residue, an
		// obligation whose consumer has since rebuilt, or one whose owner never reported the heading
		// gone. Refusing is the whole point of the ledger: the obligation is closable by the receipt
		// or the rebuild proof the facility is waiting for, and allocating a new token over it would
		// make the heading it names unclosable.
		result = refuse(REGISTRY_REFUSED_OBLIGATION_OPEN);

	} else if (_state.current_instance == 0 || _state.registration == CONSUMER_ABSENT) {
		result = refuse(REGISTRY_REFUSED_NO_CONSUMER);

	} else if (_state.registration != CONSUMER_GRANTABLE) {
		result = refuse(REGISTRY_REFUSED_CONSUMER_NOT_GRANTABLE);

	} else if (_state.next_token == UINT64_MAX) {
		// A wrapped token counter. Not reachable in a flight and not tolerated anyway: zero means "no
		// obligation" everywhere else here, so a wrap would hand out an ownership nothing could name.
		result = refuse(REGISTRY_REFUSED_CAPACITY);

	} else {
		// A new ownership. The token increments here and nowhere else, so what a consumer sees is
		// monotonic and a token that has been retired can never come back.
		_state.next_token++;
		_state.binding.owner_token = _state.next_token;
		_state.binding.process_id = _state.process_id;
		_state.binding.flight_session_id = flight_session_id;
		_state.binding.consumer_instance = _state.current_instance;
		_state.binding.owner = owner;
		_state.binding_rebuild_seq = _state.rebuild_sequence;
		_state.obligation = OBLIGATION_POSSIBLY_OWNED;
		_state.obligation_started_us = now_us;
		_state.residue_marker = 1;
		_state.allocations++;
		out = _state.binding;
		allocated = true;
	}

	_state.last_change_us = now_us;
	closeSnapshot();

	return result;
}

void Phase5WheelConsumerRegistry::markOwed(const uint64_t now_us)
{
	openSnapshot();

	// Only the two states a reserved heading can be in graduate to owed, and a second call on a
	// heading already owed is deliberately not a restamp: the stamp is when the heading first became
	// something the wheel still had to be told about, and the five call sites that retire the latch
	// each ask on their own cycle.
	if (_state.obligation == OBLIGATION_POSSIBLY_OWNED || _state.obligation == OBLIGATION_ACTIVE) {
		_state.obligation = OBLIGATION_OWED;
		_state.obligation_started_us = now_us;
		_state.last_change_us = now_us;
	}

	closeSnapshot();
}

bool Phase5WheelConsumerRegistry::recordReceipt(const CleanupReceipt &receipt, const uint64_t now_us,
		uint8_t &refusal)
{
	openSnapshot();

	bool closed = false;
	_state.receipt_attempts++;

	if (receipt.owner_token == 0 || receipt.result == CLEANUP_NONE) {
		// Not a receipt at all. `completeCleanup` never produces one of these, so seeing it means the
		// report was assembled by something other than the path this facility hands receipts to.
		refusal = refuse(REGISTRY_REFUSED_TOKEN_MISMATCH);

	} else if (obligationIsOpen()) {
		if (receipt.process_id != _state.process_id) {
			refusal = refuse(REGISTRY_REFUSED_PROCESS_MISMATCH);

		} else if (receipt.owner_token != _state.binding.owner_token) {
			refusal = refuse(REGISTRY_REFUSED_TOKEN_MISMATCH);

		} else if (receipt.owner != _state.binding.owner) {
			refusal = refuse(REGISTRY_REFUSED_TOKEN_MISMATCH);

		} else if (receipt.consumer_instance != _state.binding.consumer_instance) {
			// An instance that is not the one the reservation was made for. A rebuilt consumer's
			// receipt is evidence about the rebuilt consumer, and closing the old obligation on it
			// would be reading the wrong object's word -- which is why the rebuild path is a separate
			// closure. `completeCleanup` will not produce such a receipt in the first place; this is
			// the same refusal one layer out, for a receipt that was assembled by hand or left on the
			// wire by an instance that has since been replaced.
			refusal = refuse(REGISTRY_REFUSED_STALE_INSTANCE);

		} else if (_state.rebuild_sequence != _state.binding_rebuild_seq) {
			// A consumer object has been constructed since this reservation was made, so a receipt
			// naming the instance that held it can no longer be attributed to it. The topic is
			// latest-value: the report may have been written before that object stopped or after it was
			// replaced, and nothing on the wire distinguishes the two. Closing on it would be closing
			// an obligation on the word of an object whose continued existence is exactly what is in
			// doubt -- the rebuild proof is the closure for this case, and it is a separate route on
			// purpose.
			refusal = refuse(REGISTRY_REFUSED_STALE_INSTANCE);

		} else if (receipt.result != CLEANUP_COMPLETED && receipt.result != CLEANUP_NOT_OWED) {
			refusal = refuse(REGISTRY_REFUSED_PURPOSE);

		} else {
			// The obligation closes. Both results close it, and which one it was is kept in the
			// receipt: an instance that held the reserved heading reports the complete clear, and one
			// that was reserved for but never consumed the heading reports that it had nothing to
			// clear. Letting only the first close would hang the ledger forever on a heading the
			// consumer never took -- an obligation no later cycle could discharge.
			if (receipt.result == CLEANUP_COMPLETED) {
				_state.cleanups_completed++;
			}

			_state.last_receipt = receipt;
			_state.receipts_accepted++;
			_state.obligation = OBLIGATION_CLOSED_ACK;
			_state.residue_marker = 0;
			consumeRetiredRecords(_state.binding.owner_token);
			closed = true;
			refusal = REGISTRY_OK;
		}

	} else if (_state.obligation == OBLIGATION_NONE) {
		refusal = refuse(REGISTRY_REFUSED_NO_OBLIGATION);

	} else if ((_state.obligation == OBLIGATION_CLOSED_ACK
		    || _state.obligation == OBLIGATION_CLOSED_BY_REBUILD)
		   && receipt.owner_token == _state.binding.owner_token
		   && receipt.process_id == _state.binding.process_id
		   && receipt.consumer_instance == _state.binding.consumer_instance
		   && receipt.owner == _state.binding.owner) {
		// The same receipt again, after the closure it reports. Nothing changes and nothing re-opens:
		// the ledger recorded this when it happened, and closing it a second time would undo whatever
		// the newer ownership is -- which is what makes the cleanup idempotent from both sides, since
		// the consumer keeps reporting for as long as it believes it still holds the wheel.
		closed = true;
		refusal = REGISTRY_OK;

	} else if (_state.fault != 0) {
		refusal = refuse(REGISTRY_REFUSED_FAULT_LATCHED);

	} else {
		// A token whose obligation is closed and is not the one the ledger still names. Refusing is the
		// only answer that does not attribute this receipt to whatever happens to be open now.
		refusal = refuse(REGISTRY_REFUSED_TOKEN_CLOSED);
	}

	_state.last_change_us = now_us;
	closeSnapshot();

	return closed;
}

bool Phase5WheelConsumerRegistry::offerRebuildProof(const uint64_t now_us, uint8_t &refusal)
{
	openSnapshot();

	bool closed = false;

	if (_state.rebuild_proof.present == 0) {
		refusal = refuse(REGISTRY_REFUSED_NO_OBLIGATION);

	} else if (!obligationIsOpen()) {
		refusal = refuse(REGISTRY_REFUSED_NO_OBLIGATION);

	} else if (_state.rebuild_proof.process_id != _state.process_id) {
		refusal = refuse(REGISTRY_REFUSED_PROCESS_MISMATCH);

	} else if (_state.rebuild_proof.owner_token != _state.binding.owner_token) {
		refusal = refuse(REGISTRY_REFUSED_TOKEN_MISMATCH);

	} else if (_state.rebuild_proof.old_instance != _state.binding.consumer_instance) {
		refusal = refuse(REGISTRY_REFUSED_STALE_INSTANCE);

	} else if (_state.rebuild_proof.new_instance != _state.current_instance
		   || _state.registration != CONSUMER_GRANTABLE) {
		// The proof names a rebuilt instance that is not the one live now, or one that has not become
		// grantable. Either way the clearing it stands for is not a fact about the consumer that would
		// take the wheel next.
		refusal = refuse(REGISTRY_REFUSED_CONSUMER_NOT_GRANTABLE);

	} else {
		// The old obligation closes on the new instance's initialisation, and the binding is *kept*:
		// the new instance cleared the residue, it did not inherit the ownership. Re-binding the token
		// to it would let a heading reserved for one object be reported closed by another.
		_state.obligation = OBLIGATION_CLOSED_BY_REBUILD;
		_state.residue_marker = 0;
		_state.rebuild_proof.present = 0;
		consumeRetiredRecords(_state.binding.owner_token);
		closed = true;
		refusal = REGISTRY_OK;
	}

	_state.last_change_us = now_us;
	closeSnapshot();

	return closed;
}

uint32_t Phase5WheelConsumerRegistry::beginConsumer(const uint64_t now_us)
{
	openSnapshot();

	_state.next_instance++;

	if (_state.next_instance == 0) {
		// The instance counter wrapped. Zero is what "no consumer" means to every other path here, so
		// the increment lands on a number the rest of the facility would read as an absent consumer --
		// which refuses ownership rather than granting it to an unnameable object.
		_state.next_instance = 0;
	}

	// Whether the object this one replaces left anything behind. A consumer that retired says so in
	// its own registration before it goes; one that did not -- a failed initialisation, a destroyed
	// object, a module replaced outright -- is a consumer whose wheel state may still be live, and a
	// new object over it may not be granted the wheel until that is resolved. Recorded rather than
	// acted on here, because what to do about it is the initialisation's decision, not a constructor's.
	if (_state.registration == CONSUMER_GRANTABLE || _state.registration == CONSUMER_INITIALISING) {
		_state.prior_instance_unretired = _state.current_instance;

	} else {
		_state.prior_instance_unretired = 0;
	}

	_state.current_instance = _state.next_instance;
	_state.registration = CONSUMER_INITIALISING;

	// The rebuild sequence counts consumer *objects*, not ownerships: it is the number the manager
	// compares across the two snapshots that bracket a receipt, so it has to move whenever the object
	// behind the number could have.
	_state.rebuild_sequence++;

	_state.last_change_us = now_us;

	const uint32_t instance = _state.current_instance;
	closeSnapshot();

	return instance;
}

bool Phase5WheelConsumerRegistry::consumerInitialised(const uint64_t now_us)
{
	openSnapshot();

	bool grantable = false;

	if (_state.registration != CONSUMER_INITIALISING) {
		// Not this call's business: an object already grantable or already retired is not waiting on
		// an initialisation, and a second call must not re-grant anything or save a second proof.
		grantable = _state.registration == CONSUMER_GRANTABLE;

	} else if (_state.prior_instance_unretired != 0) {
		latchFaultLocked(REGISTRY_REFUSED_STALE_INSTANCE);

	} else {
		grantable = true;
	}

	if (grantable && _state.residue_marker != 0 && obligationIsOpen()) {
		// This object was constructed over Phase 5 residue: the marker says a heading was written into
		// a wheel controller in this process and no closure has been recorded since. The object has
		// just finished initialising and cleared its own state, which is the thing the open obligation
		// was waiting on, so the proof is saved here -- once, and only against a teardown that was
		// proven, because a rebuilt object over a consumer that never stopped proves nothing.
		const uint32_t old_instance = _state.binding.consumer_instance;
		bool teardown_proven = false;

		for (uint32_t i = 0; i < _state.retired_count && i < kMaxRetiredRecords; i++) {
			if (_state.retired[i].consumed == 0
			    && _state.retired[i].teardown_proven != 0
			    && _state.retired[i].process_id == _state.process_id
			    && _state.retired[i].instance == old_instance) {
				teardown_proven = true;
				break;
			}
		}

		if (!teardown_proven) {
			// The instance that owns the reserved heading never said it stopped. A consumer that may
			// still be running can still be writing the wheel, and a new object over it cannot prove
			// the residue gone however carefully it clears its own state.
			latchFaultLocked(REGISTRY_REFUSED_STALE_INSTANCE);
			grantable = false;

		} else if (_state.rebuild_proof.present == 0) {
			_state.rebuild_proof.process_id = _state.process_id;
			_state.rebuild_proof.old_instance = old_instance;
			_state.rebuild_proof.new_instance = _state.current_instance;
			_state.rebuild_proof.owner_token = _state.binding.owner_token;
			_state.rebuild_proof.rebuild_sequence = _state.rebuild_sequence;
			_state.rebuild_proof.present = 1;

		} else if (_state.rebuild_proof.new_instance != _state.current_instance) {
			// A proof is already held, and it names an object that is no longer the live one: this is
			// the second rebuild before the manager read the first. The proof is not overwritten --
			// re-pointing it at whatever object is newest would be re-binding the obligation to a
			// consumer that did not exist when the heading was reserved, which is the attribution
			// error this whole state exists to prevent -- and it is not discarded either, because
			// discarding it would leave the obligation open with nothing left that could close it.
			//
			// What is left is a closure nothing can make truthfully, and the ledger must say so rather
			// than sit silently open: an obligation that no route can discharge while `reserveVision`
			// keeps refusing the wheel is a flight with no nose-wheel steering and no alarm. The latch
			// is the plan's answer for a closure that cannot be proven, and it forbids a new owner.
			latchFaultLocked(REGISTRY_REFUSED_STALE_INSTANCE);
			grantable = false;
		}
	}

	if (grantable) {
		_state.registration = CONSUMER_GRANTABLE;
	}

	_state.last_change_us = now_us;
	closeSnapshot();

	return grantable;
}

void Phase5WheelConsumerRegistry::retireConsumer(const uint64_t now_us)
{
	openSnapshot();

	if (_state.registration == CONSUMER_ABSENT || _state.current_instance == 0
	    || _state.registration == CONSUMER_RETIRED) {
		// Nothing registered, so nothing retired -- and a second call is not a second retirement. An
		// object that failed to register has no identity to revoke, and inventing one would let a
		// later rebuild close an obligation against a teardown that never happened.
		_state.last_change_us = now_us;
		closeSnapshot();
		return;
	}

	const uint32_t instance = _state.current_instance;

	// A teardown proof is only worth the capacity when a rebuild could need it: it exists to close an
	// obligation reserved for *this* instance, and one reserved for anyone else is closed by that
	// instance's own receipt instead.
	if (obligationIsOpen() && _state.binding.consumer_instance == instance) {
		if (_state.retired_count >= kMaxRetiredRecords) {
			// The bounded proof capacity is full of records nothing has consumed. Latching rather than
			// evicting is deliberate: the oldest record may be the only evidence a rebuild closure
			// could rest on, and discarding it to make room for a newer one trades a knowable fault
			// for an unprovable closure.
			latchFaultLocked(REGISTRY_REFUSED_CAPACITY);

		} else {
			RetiredRecord &record = _state.retired[_state.retired_count];
			record.process_id = _state.process_id;
			record.instance = instance;
			record.owner_token = _state.binding.owner_token;
			record.teardown_proven = 1;
			record.consumed = 0;
			_state.retired_count++;
		}
	}

	_state.registration = CONSUMER_RETIRED;
	_state.prior_instance_unretired = 0;
	_state.last_change_us = now_us;

	closeSnapshot();
}

uint8_t Phase5WheelConsumerRegistry::consumeVision(const uint64_t owner_token, const uint64_t now_us)
{
	openSnapshot();

	uint8_t result = REGISTRY_OK;

	if (_state.fault != 0 || _state.obligation == OBLIGATION_FAULT) {
		result = refuse(REGISTRY_REFUSED_FAULT_LATCHED);

	} else if (owner_token == 0 || _state.obligation == OBLIGATION_NONE
		   || _state.binding.owner_token == 0) {
		result = refuse(REGISTRY_REFUSED_NO_OBLIGATION);

	} else if (!obligationIsOpen()) {
		// A token that has already been closed. The heading it named is accounted for; re-opening it
		// would re-arm an ownership the ledger has finished with.
		result = refuse(REGISTRY_REFUSED_TOKEN_CLOSED);

	} else if (owner_token != _state.binding.owner_token) {
		result = refuse(REGISTRY_REFUSED_TOKEN_MISMATCH);

	} else if (_state.binding.process_id != _state.process_id) {
		result = refuse(REGISTRY_REFUSED_PROCESS_MISMATCH);

	} else if (_state.binding.consumer_instance != _state.current_instance
		   || _state.registration != CONSUMER_GRANTABLE) {
		result = refuse(REGISTRY_REFUSED_STALE_INSTANCE);

	} else if (_state.obligation == OBLIGATION_OWED) {
		// The reserved heading is owed back to the wheel: the ledger knows it is still in the
		// controller and has not been told it came out. Consuming it here is what would let an
		// obligation nothing ever closed resume steering -- the token is the one that was reserved, so
		// every identity check above passes and nothing else in this path would stop it. The two
		// closures the plan allows are a receipt from the owning instance and a verified rebuild proof;
		// neither is this call, so the heading is refused until one of them arrives. The plan's own
		// condition is that only `POSSIBLY_OWNED` and `ACTIVE` may be consumed, and this is where that
		// is enforced rather than assumed.
		result = refuse(REGISTRY_REFUSED_OBLIGATION_OPEN);

	} else {
		// The first accepted consumption is what moves the obligation from possibly-owned to active; a
		// repeat on the same token keeps it active, so a steady stream of updates is one ownership and
		// not many. The token is not re-allocated and the reservation is not renewed.
		_state.obligation = OBLIGATION_ACTIVE;
	}

	_state.last_change_us = now_us;
	closeSnapshot();

	return result;
}

CleanupReceipt Phase5WheelConsumerRegistry::completeCleanup(const uint64_t owner_token,
		const uint8_t result)
{
	CleanupReceipt receipt{};

	// A read rather than a write, so no snapshot pair: a caller that reads a half-updated binding
	// builds a receipt the manager refuses, which is the safe direction and cheaper than a lock on the
	// consumer's own cycle.
	if (owner_token == 0 || owner_token != _state.binding.owner_token) {
		return receipt;
	}

	if (!obligationIsOpen() || _state.binding.process_id != _state.process_id) {
		return receipt;
	}

	if (_state.binding.consumer_instance != _state.current_instance) {
		// Not this object's obligation. A rebuilt consumer that cleared its own state did not clear
		// *this* heading, and its word may not stand in for the instance that did own it -- that
		// closure is the rebuild proof's, and it is a separate route on purpose.
		return receipt;
	}

	if (result != CLEANUP_COMPLETED && result != CLEANUP_NOT_OWED) {
		return receipt;
	}

	receipt.owner_token = _state.binding.owner_token;
	receipt.process_id = _state.binding.process_id;
	receipt.consumer_instance = _state.binding.consumer_instance;
	receipt.owner = _state.binding.owner;
	receipt.result = result;

	return receipt;
}

void Phase5WheelConsumerRegistry::consumeRetiredRecords(const uint64_t owner_token)
{
	if (owner_token == 0) {
		return;
	}

	uint32_t kept = 0;

	for (uint32_t i = 0; i < _state.retired_count && i < kMaxRetiredRecords; i++) {
		if (_state.retired[i].owner_token == owner_token) {
			continue;   // this closure is what the record existed for
		}

		if (kept != i) {
			_state.retired[kept] = _state.retired[i];
		}

		kept++;
	}

	for (uint32_t i = kept; i < kMaxRetiredRecords; i++) {
		_state.retired[i] = RetiredRecord{};
	}

	_state.retired_count = kept;

	// A held proof for this token has been overtaken by the closure that just happened. Leaving it
	// standing would have the manager offer it later against an obligation it does not describe.
	if (_state.rebuild_proof.present != 0 && _state.rebuild_proof.owner_token == owner_token) {
		_state.rebuild_proof = RebuildProofRecord{};
	}
}

const char *Phase5WheelConsumerRegistry::registrationToken(const uint8_t registration)
{
	switch (registration) {
	case CONSUMER_ABSENT: return "absent";
	case CONSUMER_INITIALISING: return "initialising";
	case CONSUMER_GRANTABLE: return "grantable";
	case CONSUMER_RETIRED: return "retired";
	default: return "unknown";
	}
}

const char *Phase5WheelConsumerRegistry::obligationToken(const uint8_t obligation)
{
	switch (obligation) {
	case OBLIGATION_NONE: return "none";
	case OBLIGATION_POSSIBLY_OWNED: return "possibly_owned";
	case OBLIGATION_ACTIVE: return "active";
	case OBLIGATION_OWED: return "owed";
	case OBLIGATION_CLOSED_ACK: return "closed_ack";
	case OBLIGATION_CLOSED_BY_REBUILD: return "closed_by_rebuild";
	case OBLIGATION_FAULT: return "fault";
	default: return "unknown";
	}
}

const char *Phase5WheelConsumerRegistry::refusalToken(const uint8_t refusal)
{
	switch (refusal) {
	case REGISTRY_OK: return "ok";
	case REGISTRY_REFUSED_NO_PROCESS: return "no_process";
	case REGISTRY_REFUSED_NO_CONSUMER: return "no_consumer";
	case REGISTRY_REFUSED_CONSUMER_NOT_GRANTABLE: return "consumer_not_grantable";
	case REGISTRY_REFUSED_STALE_INSTANCE: return "stale_instance";
	case REGISTRY_REFUSED_PROCESS_MISMATCH: return "process_mismatch";
	case REGISTRY_REFUSED_OBLIGATION_OPEN: return "obligation_open";
	case REGISTRY_REFUSED_TOKEN_MISMATCH: return "token_mismatch";
	case REGISTRY_REFUSED_TOKEN_CLOSED: return "token_closed";
	case REGISTRY_REFUSED_FAULT_LATCHED: return "fault_latched";
	case REGISTRY_REFUSED_CAPACITY: return "capacity";
	case REGISTRY_REFUSED_NO_OBLIGATION: return "no_obligation";
	case REGISTRY_REFUSED_PURPOSE: return "purpose";
	case REGISTRY_REFUSED_OVERLAP: return "overlap";
	default: return "unknown";
	}
}

void Phase5Rollout::markRegistryOwed(const Inputs &inputs, const uint64_t now_us)
{
	if (inputs.phase5_registry == nullptr) {
		// No facility attached: no ledger, and nothing a heading could have been reserved under. This is
		// the Phase 3 baseline and it is reached on every phase-3 ground roll, which is why the guard is
		// here rather than at the five call sites -- a conditional call is a call that gets forgotten.
		return;
	}

	// Idempotent, so a branch reached on ten consecutive cycles says one thing ten times. It graduates
	// only a reservation that is still possibly-owned or active, and leaves an owed or closed one
	// alone: the stamp is when the heading first became something the wheel had to be told about.
	inputs.phase5_registry->markOwed(now_us);
}

void Phase5Rollout::markRegistryFault(const Inputs &inputs, const uint8_t refusal, const uint64_t now_us)
{
	if (inputs.phase5_registry == nullptr) {
		return;
	}

	// Latched, sticky and operator-led. The refusal is carried rather than a bare flag because the
	// remedy differs: an obligation that could not be cleared is a wheel-consumer problem, and an
	// operator told only "fault" would have nothing to look at.
	inputs.phase5_registry->latchFault(refusal, now_us);
}

void Phase5Rollout::stampPurpose(const Inputs &inputs, Verdict &verdict, const uint8_t purpose)
{
	if (inputs.phase5_registry == nullptr) {
		return;
	}

	// The token is the facility's, read here and never minted here, and it is only named while the
	// ledger actually holds an obligation. A purpose stamped with a token the ledger does not have
	// would ask a consumer to match a cleanup against nothing -- and a consumer that did would clear
	// the wheel on the strength of a reservation that does not exist.
	const uint8_t obligation = inputs.phase5_registry->obligation();

	if (obligation != OBLIGATION_POSSIBLY_OWNED && obligation != OBLIGATION_ACTIVE
	    && obligation != OBLIGATION_OWED) {
		return;
	}

	verdict.frame_purpose = purpose;
	verdict.ownership_token = inputs.phase5_registry->ownerToken();
	verdict.registry_obligation = obligation;
	verdict.registry_fault = inputs.phase5_registry->faulted();
}

void Phase5Rollout::beginReset(State &state, const uint64_t now_us, const uint8_t reason, const bool alarm)
{
	state.latched_vision = false;
	state.neutral_owed = false;
	state.reset_pending = true;
	state.reset_started_us = now_us;
	state.reset_ack_us = 0;
	state.reset_acks = 0;
	state.reset_alarm = alarm;
	state.last_reason = reason;
	state.reset_cycles++;
	// The send budget is deliberately *not* rewound here. A reset epoch is not an obligation: the
	// obligation is the cached heading, it outlives any number of epochs -- an exit, a session change,
	// a stretch with no publish window -- and the budget is a measurement of how much has been sent
	// against it. Rewinding on each epoch would hand every window the full allowance, which is the
	// unbounded sending `kMaxNeutralFrames` exists to stop, and it would make "one obligation, one
	// logical reset" untrue of the one field that is kept per obligation. `countNeutralFrame` starts
	// the window from the obligation's first actual frame, so a genuinely fresh obligation needs no
	// help here: it arrives with both fields already zero. See `State::obligation_started_us`.
}

void Phase5Rollout::countNeutralFrame(State &state, const uint64_t now_us)
{
	// The first frame the obligation actually spends is the one the window is measured from. A cycle
	// the arbiter could not publish on never reaches here, which is what keeps an unpublishable
	// evaluation cycle from costing the controller anything or eating the budget.
	if (state.reset_frames == 0) {
		state.obligation_started_us = now_us;
	}

	if (state.reset_frames < kMaxNeutralFrames) {
		state.reset_frames++;
	}
}

bool Phase5Rollout::neutralWouldBeSent(const WheelPublisher publisher)
{
	return publisher == PUBLISHER_NONE || publisher == PUBLISHER_LANDING;
}

bool Phase5Rollout::advanceResetAcks(const Inputs &inputs, State &state,
				     const bool authoritative)
{
	const uint64_t heartbeat = inputs.wheel_consumer_heartbeat_us;

	// The publish-free proof, and the reason an obligation is not unprovable just because there is no
	// window to publish on. The consumer takes its disabled branch whenever `fixed_wing_runway_control`
	// is older than its own freshness bound -- that branch resets the integrator and clears the cached
	// setpoint without reading anything this arbiter wrote. So a read that *began* when the newest
	// frame on the topic was already older than that bound is proof the cached visual heading is gone,
	// whether or not a neutral was ever delivered.
	//
	// "Began" is the whole difficulty, and it is why this takes two heartbeats rather than one. A
	// heartbeat is stamped at the end of the consumer's cycle; the read it stands for happened at or
	// before that stamp, so a heartbeat that is a second past the topic's newest frame does not prove
	// the *read* was. It arms the proof. A strictly later heartbeat proves a second read happened, and
	// that one began after the first was stamped -- after the bound had already passed -- so that read
	// took the disabled branch. This is the same two-sample argument the acknowledged hold uses, for
	// the same reason: `fixed_wing_runway_control` is latest-value, and a publish is not a read.
	//
	// Evaluated before the hold, and on every cycle rather than only the ones the arbiter owns: the
	// question is about the topic's age, not its content, so an inactive cycle answers it just as well.
	// It is the recovery route for an obligation that has no publish window at all.
	//
	// A zero `last_wheel_publish_us` does *not* arm it. Zero means this module has no record of any
	// frame it published, and the topic's newest frame is then unknown to the only thing asking the
	// question -- a fresh restart, or a manager that has not published since boot. Reading that as
	// "maximally stale" would let a restart manufacture a clearance proof out of nothing, which is the
	// one direction this must never fail in. The proof is simply unavailable, and the obligation is
	// carried or the bound ends it.
	const bool heartbeat_is_stale = heartbeat != 0 && inputs.last_wheel_publish_us != 0
					&& heartbeat > inputs.last_wheel_publish_us
					&& heartbeat - inputs.last_wheel_publish_us >= kRunwayControlFreshnessUs;

	if (heartbeat_is_stale) {
		if (state.stale_heartbeat_us == 0) {
			// Armed, not discharged, and deliberately *held* rather than refreshed. Once the topic is
			// a bound past its newest frame every later heartbeat satisfies the same test, so a branch
			// that stored the newest one each cycle would never leave a heartbeat for the strictly
			// later comparison below to be later than -- the proof would arm forever and never
			// complete. Held, the next distinct heartbeat is by construction a second read.
			state.stale_heartbeat_us = heartbeat;

		} else if (heartbeat > state.stale_heartbeat_us) {
			// The proof is complete, but it is this state's hold the proof ends and not the ledger's
			// obligation. Those are two different questions and the second one has one answer: an
			// obligation is closed by a receipt from the instance that owned the heading or by a verified
			// rebuild proof, and a stale heartbeat is neither. Discharging the hold while the ledger
			// still says an obligation is open would leave this arbiter free to publish a new vision
			// heading under a token `reserveVision` must refuse -- a flight with no nose-wheel steering,
			// refused by a release that only looked complete -- and it would leave the obligation itself
			// with nothing to close it, because the hold that was carrying it is gone.
			//
			// Waiting cannot deadlock: what the consumer waits on is its own lease, which runs out on the
			// same bound this proof is measured against and does not depend on anything here. The proof
			// itself stays armed and complete, so the release happens on the first cycle after the ledger
			// agrees that there is nothing left to close.
			uint8_t obligation = OBLIGATION_NONE;

			if (inputs.phase5_registry != nullptr) {
				obligation = inputs.phase5_registry->obligation();
			}

			const bool ledger_still_owes = obligation == OBLIGATION_POSSIBLY_OWNED
						       || obligation == OBLIGATION_ACTIVE
						       || obligation == OBLIGATION_OWED
						       || obligation == OBLIGATION_FAULT;

			if (!ledger_still_owes) {
				state.latched_vision = false;
				state.neutral_owed = false;
				state.reset_pending = false;
				state.reset_started_us = 0;
				state.reset_ack_us = 0;
				state.reset_acks = 0;
				state.reset_alarm = false;
				state.obligation_started_us = 0;
				state.reset_frames = 0;
				state.stale_heartbeat_us = 0;
				return true;
			}
		}

	} else if (state.stale_heartbeat_us != 0) {
		// The topic is fresh again, so someone published a frame and the interval the arm was
		// accumulated over is over: a read of a topic that is no longer stale is not the read this
		// proof is about. Disarmed rather than kept, so the next stretch of staleness has to earn its
		// own two heartbeats.
		state.stale_heartbeat_us = 0;
	}

	if (!authoritative || !state.reset_pending) {
		return false;
	}

	// Strictly newer than the stamp the reset was published under, and strictly newer than the last
	// heartbeat counted. The second condition is what stops a caller that reads the same sample on
	// two consecutive cycles from spending one read as two.
	if (heartbeat <= state.reset_started_us || heartbeat <= state.reset_ack_us) {
		return false;
	}

	state.reset_ack_us = heartbeat;

	if (++state.reset_acks < kResetAcksNeeded) {
		return false;
	}

	// Consumed. The heading the release was holding out of the controller is gone from it, so the
	// next cycle may hand the wheel back to native or to fresh evidence.
	state.reset_pending = false;
	state.reset_started_us = 0;
	state.reset_ack_us = 0;
	state.reset_acks = 0;
	state.reset_alarm = false;
	state.obligation_started_us = 0;
	state.reset_frames = 0;
	state.stale_heartbeat_us = 0;
	return true;
}

void Phase5Rollout::invalidateResetEpoch(State &state)
{
	// The epoch ends. What it was accumulating is no longer evidence about one continuous neutral:
	// the topic was overwritten, the wheel was taken by someone else, the vehicle left the ground, or
	// the arbiter had no window. The obligation is not discharged by any of that -- it is a fact about
	// the controller's cache, and none of these change the cache -- so the hold resumes on the next
	// safe window, and the next window's proof starts again from a *new* actual neutral publish
	// rather than inheriting reads of an interval that was never continuous.
	state.reset_started_us = 0;
	state.reset_ack_us = 0;
	state.reset_acks = 0;
}

uint64_t Phase5Rollout::stopDwellBound(const uint64_t requested)
{
	// The parameter may only lengthen the verification, never shorten it. Zero is not "disarm
	// immediately", it is an unset parameter; a value below the plan's own 3 s is an attempt to
	// approve a stop on less observation than the plan requires; and an absurd bound is a typo. All
	// three resolve to the plan's value.
	if (requested < kDefaultStopDwellUs || requested > kMaxStopDwellUs) {
		return kDefaultStopDwellUs;
	}

	return requested;
}

float Phase5Rollout::stopSpeedBound(const float requested)
{
	// Same rule as the dwell, in the other direction: a threshold above 0.3 m/s would count motion as
	// a stop. Non-finite and non-positive values are refused for a sharper reason -- the comparison in
	// `evaluate` is `speed < threshold`, which is false against NaN, so an unset threshold would make
	// the dwell never start rather than never approve. Failing towards "not approved" would be
	// acceptable; failing towards "no dwell at all" is not, because it hides the criterion entirely.
	if (!std::isfinite(requested) || requested <= 0.f || requested > kStopSpeedM_s) {
		return kStopSpeedM_s;
	}

	return requested;
}

bool Phase5Rollout::speedSampleFresh(const uint64_t sample_us, const uint64_t now_us,
				     const uint64_t max_age_us)
{
	// Zero first, and on its own: an unstamped sample is the case a caller reaches by not plumbing
	// the field through at all, so it has to be refused explicitly rather than fall out of the
	// arithmetic. `now_us - 0` is a large number, but at a small enough `now_us` it is not larger
	// than the bound, and a sample that was never stamped would then read as fresh for the first
	// half-second of a boot.
	if (sample_us == 0) {
		return false;
	}

	// A future stamp is not a very fresh one. It means the two clocks are not the same clock, so
	// there is no age to compare -- and the subtraction below would wrap to a huge value and read as
	// ancient, which happens to be the safe answer but for a reason that stops being true if the
	// comparison is ever rewritten.
	if (now_us < sample_us) {
		return false;
	}

	return (now_us - sample_us) <= max_age_us;
}

uint8_t Phase5Rollout::releaseReason(const Inputs &inputs, const bool usable_ever_seen)
{
	// Ordered by what the operator would want to hear first: an override is a decision they made, a
	// refusal is the bridge's, and a silence is nobody's.
	if (inputs.manual_override) {
		return REASON_MANUAL_OVERRIDE;
	}

	if (inputs.line_tracking_enabled) {
		return inputs.line_stopped ? REASON_LINE_STOPPED : REASON_LINE_UNAVAILABLE;
	}

	if (inputs.evidence_received) {
		return REASON_EVIDENCE_INVALID;
	}

	// A rollout that never had usable evidence at all has not *lost* anything, and reporting it as an
	// expiry would send the operator looking for a bridge that was never there in the first place.
	if (!usable_ever_seen) {
		return REASON_AWAITING_EVIDENCE;
	}

	return REASON_EVIDENCE_EXPIRED;
}

Phase5Rollout::Verdict Phase5Rollout::evaluate(const Inputs &inputs, const uint64_t now_us, State &state)
{
	// A source switch cannot carry a protected heading into the new source without cleanup.
	if (state.line_mode_active != inputs.line_tracking_enabled) {
		if (state.latched_vision) {
			state.neutral_owed = true;
			markRegistryOwed(inputs, now_us);
		}
		state.latched_vision = false;
		state.evidence_usable_seen = false;
		state.line_mode_active = inputs.line_tracking_enabled;
	}

	// A latch belongs to the session that produced it, and so does the heading it may have left
	// cached in the wheel controller: clearing the latch is not enough, because the cache outlives
	// the decision that wrote it. A session change therefore converts the latch into a reset that is
	// owed, which is spent on the next cycle this arbiter may publish a release on. Detected here
	// rather than demanded of the caller so that a session change cannot be handled correctly in one
	// call site and not another.
	//
	// A reset that is still being held converts the same way, and for a sharper reason: the new
	// session has no way to finish a hold the old one started, because the hold is ended by the
	// consumer's heartbeat and that outlives the session. Dropping it here would carry the old
	// session's cached heading into the new one un-cleared, which is the failure the hold exists to
	// prevent -- so it becomes an obligation the new session owes and spends on its own first
	// publishable cycle.
	//
	// `neutral_owed` is part of that obligation and not a second one, so it is read here with the
	// other two. It is how a cycle that had no window records what it could not spend, and a session
	// change on the cycle after one is an ordinary disarm during the rollout -- reading only the latch
	// and the hold would drop exactly the obligation the exit path exists to preserve, on the one
	// transition that is guaranteed to follow it. The three are one obligation in three positions, so
	// the carry is the disjunction.
	//
	// A latched fault is the one field that survives the transition, and it survives for the reason
	// it exists: disarm and rearm do not restart `FixedwingAttitudeControl`, so the cache the arbiter
	// could not clear is still there in the next session, and the evidence that it could not be
	// cleared is still the newest evidence there is. Forgetting it here would let the next session
	// re-arm visual steering over a heading this one already failed to clear.
	if (inputs.session_key != state.session_key) {
		const bool owed = state.latched_vision || state.neutral_owed || state.reset_pending;
		const bool faulted = state.cleanup_fault;
		// The spend travels with the obligation, for the reason `State::obligation_started_us` gives:
		// how much the controller has already been sent is a fact about the obligation and not about
		// the session that was sending it, and a session boundary is not a reason to hand the arbiter
		// the allowance over again. Disarm does not restart `FixedwingAttitudeControl`, so this is the
		// same cache and the same obligation, still partly kept.
		const uint64_t obligation_started_us = state.obligation_started_us;
		const uint32_t frames = state.reset_frames;
		state = State{};
		state.session_key = inputs.session_key;
		state.line_mode_active = inputs.line_tracking_enabled;
		state.cleanup_fault = faulted;
		state.neutral_owed = owed;

		if (owed) {
			state.obligation_started_us = obligation_started_us;
			state.reset_frames = frames;
		}
	}

	Verdict verdict{};

	// What the facility's ledger holds as this cycle begins, reported for the status topic. Read once,
	// here, rather than at each of the eight returns below: the ledger is a process-global the arbiter
	// only reads, so a value taken at the top is the value every branch below is deciding on.
	if (inputs.phase5_registry != nullptr) {
		verdict.registry_obligation = inputs.phase5_registry->obligation();
		verdict.registry_fault = inputs.phase5_registry->faulted();
	}

	const bool session_active = inputs.enabled && inputs.armed && inputs.auto_enabled
				    && inputs.session_valid && inputs.session_matches;
	verdict.session_active = session_active;

	// Whether anything is owed to the wheel controller at all. `latched_vision` counts: a visual
	// heading that was applied may still be sitting in the controller, and nothing has been shown
	// about it yet -- so it is an obligation whether or not a cycle has been found to spend it on.
	const bool obligation_outstanding = state.latched_vision || state.neutral_owed || state.reset_pending;

	// The send bound, measured on the obligation rather than on the epoch. It counts frames that
	// actually became the topic's content, and time since the first of them, so an evaluation cycle
	// the arbiter had no window on costs neither. `reset_frames > 0` guards the window: an obligation
	// that has never been published has no first publish to measure two seconds from.
	const bool bound_spent = obligation_outstanding
				 && (state.reset_frames >= kMaxNeutralFrames
				     || (state.reset_frames > 0 && now_us > state.obligation_started_us
					 && now_us - state.obligation_started_us >= kMaxNeutralWindowUs));

	if (obligation_outstanding && bound_spent) {
		// The bound is gone with the cache still unproven. Publishing stops here rather than
		// continuing: every further neutral would be sent on the same evidence that has already
		// failed, and a wheel held neutral for the rest of the flight is a failure of its own, not a
		// wait. What is left is the truth -- the arbiter does not know whether a visual heading is
		// still in the controller, and it may not hand the wheel a new one on top of a heading it
		// could not clear.
		//
		// The hold and the owed reset are retired with it, because both are statements that a neutral
		// is on its way to the controller and that is no longer true: there is no neutral coming, and
		// a reader told the wheel is neutral-and-owed would be told the one thing that is not the case
		// here, which is that the clear is in progress. What remains is the fault, which is the whole
		// of the truth. `reset_frames` is deliberately left standing: how much was sent before giving
		// up is the measurement the fault is audited by.
		state.cleanup_fault = true;
		state.latched_vision = false;
		state.neutral_owed = false;
		state.reset_pending = false;
		state.reset_alarm = false;
		invalidateResetEpoch(state);

		// The facility is told, and the refusal it is told with is the one that describes the
		// consequence rather than the cause: an obligation this arbiter could not close is an
		// obligation that blocks the next owner, and the ledger -- not the verdict -- is what a
		// consumer reads before it takes the wheel.
		markRegistryFault(inputs, REGISTRY_REFUSED_OBLIGATION_OPEN, now_us);
	}

	if (!session_active) {
		// The obligation is carried, not dropped, and this is the whole of the correction: leaving a
		// session is not evidence that the wheel controller cleared itself. It used to be treated as
		// if it were, on the reasoning that the controller clears its own cache when the wheel is not
		// enabled for it -- but that branch needs `fixed_wing_runway_control` to have gone *stale*,
		// and a mode that keeps publishing a heading of NAN keeps it fresh. So the obligation stays
		// until something proves the cache is gone, and the proof is sought first: the publish-free
		// disabled-branch proof below needs no window at all.
		//
		// The latch becomes an obligation rather than disappearing with the session it belonged to.
		// The heading it stands for was written into the wheel controller, and the controller does not
		// have sessions. Cleared either way, because it is a statement about this session's visual
		// authority and that has ended -- a later cycle must not read it back as authority to steer.
		const bool was_latched = state.latched_vision;
		state.latched_vision = false;

		if (was_latched && !state.reset_pending) {
			state.neutral_owed = true;
		}

		// The reservation the latch stood for graduates to an obligation the wheel still owes, and this
		// is the branch that needs it most: this is where a session ends while a release is still owed,
		// and the facility has to know, because the arbiter may never get another window to publish a
		// neutral on. Told here rather than only where a reset is published, so the ledger's obligation
		// and the arbiter's latch cannot disagree about whether a heading is still outstanding.
		if (was_latched || state.cleanup_fault) {
			markRegistryOwed(inputs, now_us);
		}

		if (state.cleanup_fault) {
			markRegistryFault(inputs, REGISTRY_REFUSED_OBLIGATION_OPEN, now_us);
		}

		state.evidence_usable_seen = false;
		state.dwell_active = false;
		state.dwell_start_us = 0;
		state.dwell_sample_us = 0;

		// A cycle that published nothing is not part of any interval a consumption proof could be
		// defined over, so whatever the hold had accumulated stops counting here. The obligation and
		// its frame budget are untouched: neither is a fact about this interval.
		invalidateResetEpoch(state);

		advanceResetAcks(inputs, state, false);

		verdict.owner = OWNER_NATIVE;
		verdict.cleanup_suspended = state.neutral_owed || state.reset_pending;
		verdict.cache_unconfirmed = verdict.cleanup_suspended;
		verdict.cleanup_fault = state.cleanup_fault;
		verdict.neutral_frames_sent = state.reset_frames;
		verdict.reset_pending = state.reset_pending;
		verdict.alarm = state.reset_alarm;
		verdict.reason = state.cleanup_fault ? REASON_CACHE_UNCONFIRMED :
				 verdict.cleanup_suspended ? REASON_CLEANUP_SUSPENDED :
				 !inputs.enabled ? REASON_DISABLED :
				 !inputs.armed ? REASON_NOT_ARMED :
				 !inputs.auto_enabled ? REASON_AUTO_DISABLED :
				 !inputs.session_valid ? REASON_SESSION_INVALID : REASON_SESSION_MISMATCH;
		state.last_reason = verdict.reason;
		return verdict;
	}

	// The stop dwell runs on every authoritative cycle, landed or not, because the disarm approval
	// has to be false the moment the vehicle is not on the ground.
	const uint64_t bound = stopDwellBound(inputs.stop_dwell_us);
	const float stop_speed = stopSpeedBound(inputs.stop_speed_m_s);
	// The measurement the dwell is defined on, named once so that the alarm below and the dwell
	// cannot drift apart: both have to mean the same thing by "the evidence is not there".
	// Freshness is part of the measurement, not a separate hurdle: the alarm below and the dwell have
	// to mean the same thing by "the evidence is not there", so the age test lives inside
	// `speed_measured` rather than beside it. A sample that is `valid` but 5 s old is not a
	// measurement of this moment, and a dwell that consumed it would be approving a stop on a
	// vehicle whose estimator had stopped -- which is the case a latest-value topic makes easy to
	// miss, because the invalid-looking case never arises.
	const bool speed_measured = inputs.speed_valid && std::isfinite(inputs.ground_speed_m_s)
				    && speedSampleFresh(inputs.speed_sample_us, now_us);
	const bool speed_settled = inputs.landed && speed_measured && inputs.ground_speed_m_s < stop_speed;

	// A clock that went backwards is not a longer dwell. `now_us` is a monotonic PX4 clock in the
	// firmware, but this type is also driven by host suites and by any future caller, and the
	// subtraction below would underflow into an enormous elapsed time that approves a disarm
	// outright. The dwell is restarted rather than trusted, which is the same direction as every
	// other loss of a valid sample.
	//
	// "Backwards" is relative to the last cycle as well as to the start. Testing only against
	// `dwell_start_us` catches the underflow and misses the subtler one: a clock that steps back by
	// less than the dwell has already run -- 1 s, 4 s, then 3.5 s -- leaves the start where it was
	// and re-reads the elapsed time as 2.5 s, so the dwell keeps credit for half a second the
	// vehicle spent in a different present. The disarm that follows would rest on a settled interval
	// that never happened, which is the same failure as an underflow with a smaller number in it.
	const bool time_regressed = state.dwell_active
				    && (now_us < state.dwell_start_us
					|| (state.dwell_last_us != 0 && now_us < state.dwell_last_us));

	// Continuity, which is a different question from freshness and from the clock. Freshness asks
	// whether this sample is a measurement of now; the two checks above ask whether the times the
	// dwell is measured between are ordered and where the interval began. Neither asks whether the
	// interval was measured *at all*, and the dwell is a claim about an interval: three seconds of
	// continuously settled speed. A schedule that stopped -- the arbiter's own cycle not running, or
	// a speed publisher that went quiet and then came back -- leaves a hole in which no sample was
	// taken, and the sample that ends the hole is entirely fresh. Measured from the far side of it,
	// the elapsed time is credited as settling nobody watched: a valid settled sample at t = 1 s, no
	// evaluation until t = 5 s, a valid settled sample again, and the arbiter reports 4 s of a stop it
	// observed twice, four seconds apart, with the first sample expired after half of one. Commander
	// reads `disarm_ready` and there is nothing between that flag and the disarm.
	//
	// The boundary is the sample's, not the cycle's: a sample stands for the interval from its own
	// stamp up to `kSpeedSampleMaxAgeUs` past it -- the same bound `speedSampleFresh` applies, so the
	// two cannot mean different things by "the evidence reaches this far" -- and the dwell may only be
	// charged for a stretch in which each sample's interval meets the next one's. Written as an
	// addition on the recorded side rather than a subtraction on the current one so that a stamp which
	// moved backwards cannot wrap into a hole that is not there, and inclusive to match
	// `speedSampleFresh`, whose bound this is. A sample the estimator republishes unchanged on
	// consecutive cycles -- the ordinary case when it publishes more slowly than the arbiter runs --
	// meets its own interval and keeps the chain unbroken.
	//
	// The walk has a direction as well as a width. A sample whose stamp is *below* the one the dwell
	// recorded is not the next sample in the interval, it is a sample from before it: the evidence went
	// back in time, so the stretch the dwell has been charged for is not the stretch this sample covers,
	// and `state.dwell_sample_us` would move backwards with it and let the following cycles be charged
	// against an interval that never existed. Written as its own test rather than folded into the
	// addition above, because the two are different facts about different stamps -- this one compares
	// the new sample against the recorded one, and the addition compares the recorded one against the
	// current cycle -- and it is spelled `<` and not `!=` so that an unchanged stamp, which is a sample
	// that did not move rather than one that moved back, stays what it is above: the ordinary republish
	// that keeps the chain unbroken. It restarts the interval exactly as a break does, for the same
	// reason: the credit accumulated over a stretch this evidence does not cover is given up.
	const bool sample_time_regressed = state.dwell_active
					   && inputs.speed_sample_us < state.dwell_sample_us;
	const bool chain_holds = state.dwell_active && !sample_time_regressed
				 && inputs.speed_sample_us <= state.dwell_sample_us + kSpeedSampleMaxAgeUs;

	if (speed_settled && !time_regressed) {
		if (!chain_holds) {
			// Either the dwell was not running, which is the ordinary start, or it was and the
			// evidence does not reach across to this cycle: the interval begins here, and the time it
			// can be measured on is zero until the bound has been run out on a chain that holds. Not a
			// pause -- the credit accumulated across the hole is given up, which is what makes the
			// approval a statement about an interval rather than about two instants.
			state.dwell_active = true;
			state.dwell_start_us = now_us;
		}

		state.dwell_sample_us = inputs.speed_sample_us;

	} else {
		// Every way of losing a valid settled sample restarts the dwell rather than pausing it: a
		// stale sample, a rise above the threshold, leaving the ground, an interval no sample covers.
		// A paused dwell would approve a stop on the strength of measurements that were never taken.
		state.dwell_active = false;
		state.dwell_start_us = 0;
		state.dwell_sample_us = 0;
	}

	// The cycle just decided, recorded whether or not the dwell is running: what the next cycle
	// compares against is the last present this arbiter saw, and an inactive dwell that skipped the
	// record would leave the comparison against a cycle from before a gap.
	state.dwell_last_us = now_us;

	const uint64_t dwell_elapsed = state.dwell_active ? (now_us - state.dwell_start_us) : 0;
	verdict.stop_dwell_elapsed_us = dwell_elapsed;
	verdict.disarm_ready = state.dwell_active && dwell_elapsed >= bound;
	verdict.defer_disarm = inputs.landed && !verdict.disarm_ready;

	// The deferral above suppresses Commander's own landing auto-disarm. While the sample that the
	// only route out of that suppression is measured on is invalid, the suppression has no way to
	// end, and nothing else in the flight stack says so -- the status topic is a log field, and
	// Commander reads the deferral and drops everything else. Spec criterion 6 requires this case to
	// reach the operator, so it is a condition of the verdict rather than a silence.
	//
	// Keyed on the *loss of the measurement*, not on the criterion being unmet. A rollout still
	// rolling above the threshold is being measured and is simply not a stop yet; alarming on that
	// would fire on every ordinary rollout and make the alarm meaningless. Invalid here means the
	// sample is absent or unusable, which is a state no amount of waiting resolves.
	//
	// Deliberately does not release the deferral: see the header. The remedy is the operator, not a
	// timer.
	verdict.stop_evidence_alarm = verdict.defer_disarm && !speed_measured;

	// LAND's wheel frame is already PX4-owned during approach. Prepare only the captured
	// PX4 heading there, so wheel contact does not wait for the low-speed landed detector.
	// A missing/invalid line can still run the same token-bound cleanup inside this window.
	const bool prelanding_line_window = inputs.line_tracking_enabled && inputs.line_prelanding_window
		&& inputs.prelanding_neutral && inputs.publisher == PUBLISHER_LANDING && !inputs.manual_override;
	if (!inputs.landed && !prelanding_line_window) {
		verdict.authoritative = false;
		// Pre-landed is native territory: the arbiter is not the authority, and the stock landing
		// publish is left exactly as it was. Dropping the latch here is not the same as clearing the
		// cache it may have written -- `landed` bounces, and a heading latched on the way through
		// touchdown would still be sitting in the wheel controller the next time the vehicle reports
		// itself down. The obligation is carried instead, and spent on the first cycle this arbiter
		// is allowed to publish a release on.
		const bool was_latched = state.latched_vision;
		state.latched_vision = false;

		if (was_latched && !state.reset_pending) {
			state.neutral_owed = true;
		}

		// The same graduation as on the inactive branch, for the same reason: a heading that went into
		// the wheel controller and is now owed a cleanup is owed it whatever the vehicle is doing, and
		// `landed` bounces. The ledger has to hold the obligation the arbiter is carrying, or a
		// consumer would read a ledger with nothing open and conclude there was nothing to clear.
		if (was_latched) {
			markRegistryOwed(inputs, now_us);
		}

		// Leaving the ground ends the interval a hold was accumulating over: a proof that the
		// controller read the neutral has to be about one continuous stretch of the wheel controller
		// seeing it, and this cycle is not part of that stretch. The obligation survives. So does the
		// budget -- see `kMaxNeutralFrames` -- because a rollout that keeps being interrupted has not
		// thereby earned more attempts.
		invalidateResetEpoch(state);
		advanceResetAcks(inputs, state, false);

		state.last_reason = REASON_NOT_LANDED;
		verdict.owner = OWNER_NATIVE;
		verdict.reason = REASON_NOT_LANDED;
		verdict.cleanup_suspended = state.neutral_owed || state.reset_pending;
		verdict.cache_unconfirmed = verdict.cleanup_suspended;
		verdict.cleanup_fault = state.cleanup_fault;
		verdict.neutral_frames_sent = state.reset_frames;
		verdict.reset_pending = state.reset_pending;
		verdict.alarm = state.reset_alarm;
		// Native LAND's NAN heading retains the yaw captured when wheel control enabled.
		// Hold the existing neutral reset throughout the pre-contact LAND window instead:
		// this clears the cache/integrator without granting visual steering or closing any
		// outstanding registry cleanup obligation. Takeoff and manual yaw stay untouched.
		if (inputs.prelanding_neutral && inputs.publisher == PUBLISHER_LANDING
		    && !inputs.manual_override) {
			verdict.authoritative = true;
			verdict.owner = OWNER_PRELAND_NEUTRAL;
			verdict.reason = REASON_PRELAND_NEUTRAL;
			verdict.wheel_enabled = false;
			verdict.wheel_neutral = true;
			verdict.wheel_heading_rad = NAN;
			state.last_reason = verdict.reason;
		}
		return verdict;
	}

	// Live landed rollout, or the dedicated PX4-only final LAND heading window. Stop/dwell
	// above still uses the real landed flag; vision cannot enter the prelanding window.
	verdict.authoritative = true;

	// Spend the consumer's heartbeat, if there is one, before anything is decided. The heartbeat
	// count runs only on an authoritative cycle: it is evidence that a *read* happened, and a read
	// only says something about the reset if the reset is what the topic carried -- which is what
	// this branch is, since this is the one the arbiter's content is published on. Counting it on a
	// cycle this arbiter does not own would let a landing controller's own publish stand in for the
	// reset. The publish-free disabled-branch proof inside it is spent on every cycle regardless,
	// because that one is about the topic's age rather than its content.
	advanceResetAcks(inputs, state, true);

	// A latched send-bound fault outranks every decision below. The arbiter has spent its whole
	// budget failing to establish that the cached heading is gone, so it publishes the stock native
	// frame and nothing else -- no neutral (the budget for it is gone), no visual heading (there is no
	// evidence that the last one was cleared), and no re-attempt. Everything below is skipped, the
	// disarm approval included: that one is a statement about the vehicle's motion, and continuing to
	// arbitrate a wheel the arbiter can no longer reason about would put a heading back on a
	// controller whose state is unknown.
	if (state.cleanup_fault) {
		state.last_reason = REASON_CACHE_UNCONFIRMED;
		verdict.owner = OWNER_NATIVE;
		verdict.reason = REASON_CACHE_UNCONFIRMED;
		verdict.wheel_enabled = true;
		verdict.wheel_neutral = false;
		verdict.wheel_heading_rad = NAN;
		// Not suspended: suspension is "owed, and waiting for a window to publish on", and there is no
		// longer anything waiting. Reporting both would tell an operator the arbiter is still trying.
		verdict.cleanup_suspended = false;
		verdict.cache_unconfirmed = true;
		verdict.cleanup_fault = true;
		verdict.neutral_frames_sent = state.reset_frames;
		verdict.reset_pending = false;
		verdict.alarm = state.reset_alarm;
		return verdict;
	}

	// Whether a neutral issued on this cycle would actually reach the wheel. The hold below is
	// defined on what the controller was *handed*, so a cycle whose publisher carries its own wheel
	// fields cannot continue the hold -- the interval it was proving is over, and the topic now holds
	// someone else's frame. The obligation is not discharged by that; it is re-attempted on the next
	// cycle that can carry it, and its proof starts again from a new actual publish. The budget is
	// spent either way, so a mode that keeps publishing its own frame cannot buy the arbiter more
	// attempts.
	const bool neutral_sent = neutralWouldBeSent(inputs.publisher);

	if (state.reset_pending && !neutral_sent) {
		invalidateResetEpoch(state);
	}

	// The hold outranks everything below, including a reset that another cycle owed and including
	// fresh evidence. While it lasts the wheel stays neutral -- which is where the reset put it -- so
	// the topic cannot be read without carrying the clear, and the controller cannot be handed a
	// heading it has not yet been talked out of. It is a hold rather than a wait: nothing here
	// measures time, and no rate of the consumer's can end it early. See `kResetAcksNeeded`.
	if (state.reset_pending) {
		verdict.owner = OWNER_NEUTRAL_RESET;
		verdict.reason = state.last_reason;
		applyNeutralWheel(verdict);
		verdict.reset_pending = true;
		verdict.cache_unconfirmed = true;
		verdict.cleanup_suspended = !neutral_sent;
		verdict.neutral_frames_sent = state.reset_frames;
		// The alarm the release was published with, reported for as long as the release lasts. A
		// carried cleanup never alarmed, and a lost heading keeps alarming until the wheel is free.
		verdict.alarm = state.reset_alarm;
		// A hold that could not be published this cycle is a suspension, not a hold: the wheel was
		// handed someone else's frame, so it is not neutral right now and the operator has to be able
		// to see that the clear is in abeyance rather than in progress.
		if (neutral_sent) {
			countNeutralFrame(state, now_us);
		}

		markRegistryOwed(inputs, now_us);
		stampPurpose(inputs, verdict, PURPOSE_PHASE5_CLEANUP);
		return verdict;
	}

	const float guidance_heading = inputs.line_tracking_enabled ? inputs.line_heading_rad_ned : inputs.evidence_heading_rad_ned;
	const bool evidence_usable = inputs.line_tracking_enabled ?
		(inputs.line_guidance_valid && std::isfinite(guidance_heading)
		 && guidance_heading > -kHeadingLimit_rad && guidance_heading <= kHeadingLimit_rad) :
		inputs.evidence_fresh && inputs.evidence_valid
				     && inputs.evidence_session_matches
				     && std::isfinite(inputs.evidence_heading_rad_ned)
				     && inputs.evidence_heading_rad_ned > -kHeadingLimit_rad
				     && inputs.evidence_heading_rad_ned <= kHeadingLimit_rad;

	if (evidence_usable) {
		state.evidence_usable_seen = true;
	}

	// The facility's say on whether this cycle may take the wheel visually at all, asked before
	// anything is latched rather than after: a heading latched and then refused would be an ownership
	// the ledger does not know about, and the reservation is what makes the heading attributable to a
	// live consumer object instead of to the arbiter's own word for it.
	//
	// Two questions, and the plan keeps them apart on purpose. *Allocating* a new owner needs there to
	// be no unclosed obligation, so a new heading can never be published over one whose heading may
	// still be in the wheel. *Emitting* an already-reserved heading needs the existing reservation to
	// match this session, this owner, this process and the live consumer instance -- and specifically
	// does not need the ledger to be empty, which is what makes a second frame of one ownership
	// possible at all. `reserveVision` is that whole rule; nothing here restates any part of it.
	bool vision_granted = true;

	if (evidence_usable && !inputs.manual_override && inputs.phase5_registry != nullptr) {
		OwnershipBinding binding{};
		bool allocated = false;
		const uint8_t refusal = inputs.phase5_registry->reserveVision(
						static_cast<uint8_t>(inputs.line_tracking_enabled ? OWNER_PX4_LINE : OWNER_VISION), inputs.session_key, now_us, binding, allocated);
		vision_granted = refusal == REGISTRY_OK;
		verdict.registry_obligation = inputs.phase5_registry->obligation();
		verdict.registry_fault = inputs.phase5_registry->faulted();

		if (vision_granted) {
			verdict.frame_purpose = inputs.line_tracking_enabled ? PURPOSE_PHASE5_LINE : PURPOSE_PHASE5_VISION;
			verdict.ownership_token = binding.owner_token;
			verdict.ownership_allocated = allocated;

		} else {
			// The evidence may be perfectly good and the wheel is still not handed to it. Reported as
			// its own reason rather than folded into "the evidence was rejected": the remedy is the
			// wheel-consumer module, not the camera, and an operator sent to look at the camera would
			// be sent to the wrong place. Nothing is latched, so no heading is claimed and no
			// obligation is created by a refusal.
			verdict.ownership_refused = true;
			verdict.ownership_refusal = refusal;
			state.last_reason = REASON_OWNERSHIP_REFUSED;
		}
	}

	// A reset carried out of an earlier cycle outranks this cycle's evidence. The reset clears a
	// cached heading *and* the wheel controller's integrator, both written by a previous visual
	// cycle; a fresh heading would replace the cache but leave the integrator, so admitting the
	// evidence here would skip the very cleanup the obligation exists to perform. The plan says new
	// evidence must not skip an unfinished cleanup, so the obligation is spent on its own cycle --
	// and, like every reset, held until the controller is seen to have read it -- before the evidence
	// takes the wheel. Reached only when the evidence is usable and the operator has not taken the
	// yaw axis: in every other case the release below already spends it, because there the cycle is a
	// release whether or not anything was owed.
	//
	// The alarm is left clear. It is documented as "usable evidence was lost", and here nothing was
	// lost -- fresh evidence is in hand and actuates one cycle later; the reason token is what tells
	// the operator a carried reset was spent.
	if (evidence_usable && !inputs.manual_override && state.neutral_owed) {
		beginReset(state, now_us, REASON_CLEANUP_OWED, false);
		verdict.owner = OWNER_NEUTRAL_RESET;
		verdict.reason = REASON_CLEANUP_OWED;
		applyNeutralWheel(verdict);
		verdict.neutral_reset_issued = true;
		verdict.reset_pending = true;
		verdict.cache_unconfirmed = true;
		// One obligation, one logical reset -- counted here and on no later cycle. A neutral that did
		// not reach the wheel spends none of the send budget and continues nothing; the reset it began
		// is re-published on the next cycle that can carry it.
		if (neutral_sent) {
			countNeutralFrame(state, now_us);
		}

		verdict.neutral_frames_sent = state.reset_frames;
		verdict.cleanup_suspended = !neutral_sent;
		verdict.alarm = false;
		// The obligation the ledger is carrying is graduated to "owed" and named on the verdict, so the
		// consumer can clear the wheel on its own initiative. That last part is what covers the cycles
		// the arbiter has no window to publish a neutral on: `cleanup_suspended` says the release did
		// not reach the topic, and the purpose and token say what the consumer should do about it.
		markRegistryOwed(inputs, now_us);
		stampPurpose(inputs, verdict, PURPOSE_PHASE5_CLEANUP);
		return verdict;
	}

	if (evidence_usable && !inputs.manual_override && vision_granted) {
		state.latched_vision = true;
		// A finite heading is going back into the controller's cache, so whatever the disabled-branch
		// proof had armed is about a cache that is no longer the one in question. Left set, it would
		// discharge the *new* obligation on a read that happened before this heading existed.
		state.stale_heartbeat_us = 0;
		// And this is where an obligation is *born*, which is why the send budget is started here and
		// not in `beginReset`. A heading that goes into the cache is the thing that has to come out
		// again; the epochs that follow -- releases, exits, session changes -- are all the same
		// obligation being worked on, and they share the one allowance. A heading applied over one
		// that was never cleared is a new entry, so it gets a new allowance, which is the reading that
		// keeps the budget a bound on sending rather than on elapsed flight.
		state.obligation_started_us = 0;
		state.reset_frames = 0;
		state.last_reason = inputs.line_tracking_enabled ? REASON_LINE_ACTIVE : REASON_VISION_ACTIVE;
		verdict.owner = inputs.line_tracking_enabled ? OWNER_PX4_LINE : OWNER_VISION;
		verdict.reason = state.last_reason;
		verdict.wheel_enabled = true;
		verdict.wheel_neutral = false;
		verdict.wheel_heading_rad = guidance_heading;
		verdict.vision_authority = !inputs.line_tracking_enabled;
		verdict.alarm = false;
		return verdict;
	}

	if (state.latched_vision || state.neutral_owed) {
		// The release. Publishing NAN here instead would preserve the cached visual heading, so this
		// cycle carries the one field that clears it -- and so does every cycle until the controller
		// has been seen to read it, which is what the hold above does. The native NAN publish that
		// captures the current yaw is the first cycle after the hold ends.
		beginReset(state, now_us, releaseReason(inputs, state.evidence_usable_seen),
			   !(inputs.line_tracking_enabled && inputs.line_stopped));
		verdict.owner = OWNER_NEUTRAL_RESET;
		verdict.reason = state.last_reason;
		applyNeutralWheel(verdict);
		verdict.neutral_reset_issued = true;
		verdict.reset_pending = true;
		verdict.cache_unconfirmed = true;

		if (neutral_sent) {
			countNeutralFrame(state, now_us);
		}

		verdict.neutral_frames_sent = state.reset_frames;
		verdict.cleanup_suspended = !neutral_sent;
		verdict.alarm = !(inputs.line_tracking_enabled && inputs.line_stopped);
		markRegistryOwed(inputs, now_us);
		stampPurpose(inputs, verdict, PURPOSE_PHASE5_CLEANUP);
		return verdict;
	}

	if (!vision_granted) {
		// Refused by the facility, with nothing owed and nothing latched: the wheel stays native for
		// the cycle. Not an alarm -- nothing was lost and the evidence is still arriving -- but the
		// reason names the door that shut, and the verdict carries which one it was. Native here is not
		// the fallback: it is the correct owner, because a heading no live consumer can be attributed
		// the wheel for is a heading nothing would be able to take back out again.
		state.last_reason = REASON_OWNERSHIP_REFUSED;
		verdict.owner = OWNER_NATIVE;
		verdict.reason = REASON_OWNERSHIP_REFUSED;
		verdict.wheel_enabled = true;
		verdict.wheel_neutral = false;
		verdict.wheel_heading_rad = NAN;
		verdict.alarm = state.evidence_usable_seen && !(inputs.line_tracking_enabled && inputs.line_stopped);
		return verdict;
	}

	// Native rollout. Native is not a failure, so a rollout that never had usable evidence is not an
	// alarm; one that had it and lost it is, for as long as the loss lasts.
	state.last_reason = releaseReason(inputs, state.evidence_usable_seen);
	verdict.owner = OWNER_NATIVE;
	verdict.reason = state.last_reason;
	verdict.wheel_enabled = true;
	verdict.wheel_neutral = false;
	verdict.wheel_heading_rad = NAN;
	verdict.alarm = state.evidence_usable_seen && !(inputs.line_tracking_enabled && inputs.line_stopped);
	return verdict;
}

bool Phase5Rollout::arbiterOwnsWheelContent(const Verdict &verdict, const WheelPublisher publisher)
{
	// The verdict's own willingness, qualified by whether the controller about to publish carries it.
	// The two are one question only in the rollout window; the landing controllers apply the verdict
	// into their own frame, so for them the answer is the verdict's, and the takeoff controllers
	// publish wheel fields of their own without ever reading it, so for them the answer is no
	// whatever the verdict says. `PUBLISHER_ELSEWHERE` publishes nothing at all.
	//
	// Spelled as the two publishers that do carry it rather than as the two that do not, so a
	// publisher added later is refused until it is deliberately taught to apply the verdict.
	return verdict.authoritative
	       && (publisher == PUBLISHER_NONE || publisher == PUBLISHER_LANDING);
}

bool Phase5Rollout::wheelPublishAllowed(const Verdict &verdict, const WheelPublisher publisher)
{
	// "Nobody else published" and "the arbiter is the authority" are both required, and neither
	// implies the other: pre-landed the verdict is not authoritative while a controller still
	// publishes, and through a takeoff ground roll the verdict *is* authoritative because the land
	// detector forces `landed` true, while the takeoff controller is the one publishing.
	//
	// Written as ownership plus the window: in the window the two are the same condition, and stating
	// it that way is what keeps this gate and the ownership the caller reports from drifting apart.
	return publisher == PUBLISHER_NONE && arbiterOwnsWheelContent(verdict, publisher);
}

const char *Phase5Rollout::ownerToken(const Owner owner)
{
	switch (owner) {
	case OWNER_PRELAND_NEUTRAL:
		return "preland_neutral";

	case OWNER_PX4_LINE:
		return "px4_locked_line";

	case OWNER_NATIVE:
		return "native";

	case OWNER_VISION:
		return "vision";

	case OWNER_NEUTRAL_RESET:
		return "neutral_reset";
	}

	return "unknown";
}

const char *Phase5Rollout::reasonToken(const uint8_t reason)
{
	switch (reason) {
	case REASON_NONE:
		return "none";

	case REASON_DISABLED:
		return "disabled";

	case REASON_NOT_ARMED:
		return "not_armed";

	case REASON_AUTO_DISABLED:
		return "auto_disabled";

	case REASON_SESSION_INVALID:
		return "session_invalid";

	case REASON_SESSION_MISMATCH:
		return "session_mismatch";

	case REASON_LINE_ACTIVE:
		return "px4_line_active";
	case REASON_LINE_UNAVAILABLE:
		return "px4_line_unavailable";
	case REASON_LINE_STOPPED:
		return "px4_line_stopped";

	case REASON_PRELAND_NEUTRAL:
		return "preland_neutral";

	case REASON_NOT_LANDED:
		return "not_landed";

	case REASON_VISION_ACTIVE:
		return "vision_active";

	case REASON_MANUAL_OVERRIDE:
		return "manual_override";

	case REASON_EVIDENCE_INVALID:
		return "evidence_invalid";

	case REASON_EVIDENCE_EXPIRED:
		return "evidence_expired";

	case REASON_AWAITING_EVIDENCE:
		return "awaiting_evidence";

	case REASON_CLEANUP_OWED:
		return "cleanup_owed";

	case REASON_CLEANUP_SUSPENDED:
		return "cleanup_suspended";

	case REASON_CACHE_UNCONFIRMED:
		return "cache_unconfirmed";
	}

	return "unknown";
}

const char *Phase5Rollout::reasonText(const uint8_t reason)
{
	switch (reason) {
	case REASON_NONE:
		return "no Phase 5 rollout condition";

	case REASON_DISABLED:
		return "Phase 5 rollout arbitration is disabled; native landing steering is in force";

	case REASON_NOT_ARMED:
		return "the vehicle is not armed; nothing is arbitrated";

	case REASON_AUTO_DISABLED:
		return "no automatic landing controller is running; nothing is arbitrated";

	case REASON_SESSION_INVALID:
		return "the landing session record no longer attests this flight; native steering is in force";

	case REASON_SESSION_MISMATCH:
		return "the landing session is not the one the visual evidence is bound to; native steering is in force";

	case REASON_NOT_LANDED:
		return "the vehicle is not landed; native PX4 owns the wheel";

	case REASON_VISION_ACTIVE:
		return "fresh valid visual heading evidence is steering the rollout";

	case REASON_MANUAL_OVERRIDE:
		return "the operator took the yaw axis; the cached visual heading was released";

	case REASON_EVIDENCE_INVALID:
		return "post-landing heading evidence was rejected; the cached visual heading was released";

	case REASON_EVIDENCE_EXPIRED:
		return "post-landing heading evidence expired; the cached visual heading was released";

	case REASON_AWAITING_EVIDENCE:
		return "post-landing: no usable heading evidence has arrived; native rollout steering is in force";

	case REASON_CLEANUP_OWED:
		return "a wheel reset owed by an earlier visual cycle was spent before new evidence could take the wheel";

	case REASON_CLEANUP_SUSPENDED:
		return "a cached visual heading has not been cleared and this cycle had no window to clear it on; "
		       "native steering is in force and the cleanup is still owed";

	case REASON_CACHE_UNCONFIRMED:
		return "a cached visual heading could not be proven cleared; visual steering is refused until an "
		       "operator resolves it";
	}

	return "unknown Phase 5 rollout condition";
}

} // namespace runwaytakeoff
