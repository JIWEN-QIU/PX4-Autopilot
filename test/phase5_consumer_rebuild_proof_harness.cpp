/****************************************************************************
 *
 *   Phase 5 consumer-rebuild closure harness.
 *
 *   `phase5_reserved_vision_harness.cpp` covers the reservation and consumption protocol: how a
 *   heading is reserved, attributed, consumed and reported. This harness covers the other half of the
 *   same ledger -- what happens when the object that held the heading is *destroyed* while the
 *   obligation it created is still open.
 *
 *   The question has one right answer and several plausible wrong ones. A receipt cannot close an
 *   obligation whose consumer has been replaced: the topic is latest-value, so a report naming the old
 *   instance may have been written before that object stopped or after it was replaced, and nothing on
 *   the wire distinguishes the two. The right answer is a terminal state of its own --
 *   `CLOSED_BY_REBUILD` -- reached only from an independently verifiable proof that the old instance
 *   stopped and the new one cleared the residue, and reached *without* re-binding the old token to
 *   the new object. This harness executes that, and the states that must stay shut when the proof
 *   cannot be made.
 *
 *   What the scenarios are shaped to reach:
 *
 *     * a chain of rebuilds, so the instance number, the token and the rebuild sequence are asserted
 *       to be monotonic across many objects rather than across one;
 *     * a rebuild while the cleanup is in flight (`OWED`), which is when a consumer is most likely to
 *       be replaced and when a receipt is most tempting to accept;
 *     * all three wrong closures refused on their own terms: the old instance's receipt, the new
 *       instance's own receipt, and a receipt for the old instance produced by the new object;
 *     * the two ways a proof cannot be made -- an instance that never retired, and a second rebuild
 *       before the first proof was read -- each asserted to keep the fault and the unclosed obligation
 *       rather than to close them by refusing or by re-binding the token;
 *     * the proof's own capacity, asserted to be reclaimed by the closures that use it.
 *
 *   One scenario per process, as in the reserved-vision harness: the facility is one per process, and
 *   a process is the only honest model of a fresh flight.
 *
 ****************************************************************************/

#include <cstdint>
#include <cstdio>
#include <cinttypes>
#include <string>

#include "Phase5Rollout.h"

namespace
{

using runwaytakeoff::Phase5WheelConsumerRegistry;
using runwaytakeoff::phase5WheelConsumerRegistry;
using runwaytakeoff::OwnershipBinding;
using runwaytakeoff::CleanupReceipt;

constexpr uint64_t kSessionA = 0x5a5a0001ull;
constexpr uint64_t kBootNonce = 0x1122334455667788ull;
constexpr uint64_t kOtherBootNonce = 0x1122334455667789ull;
constexpr uint64_t kStartUs = 1'000'000;
constexpr uint64_t kCycleUs = 20'000;
constexpr uint8_t kVisionOwner = 1;   // Phase5Rollout::OWNER_VISION

int g_checks = 0;
int g_failures = 0;

void check(const char *name, bool passed, const char *detail = "")
{
	g_checks++;

	if (!passed) {
		g_failures++;
	}

	std::fprintf(stdout, "CHECK %s %s%s%s\n", name, passed ? "PASS" : "FAIL",
		     (detail[0] != '\0') ? " " : "", detail);
}

void checkInteger(const char *name, long long actual, long long expected)
{
	char detail[96];
	std::snprintf(detail, sizeof(detail), "expected=%lld actual=%lld", expected, actual);
	check(name, actual == expected, detail);
}

void checkObligation(const char *name, uint8_t actual, uint8_t expected)
{
	char detail[96];
	std::snprintf(detail, sizeof(detail), "expected=%s actual=%s",
		      Phase5WheelConsumerRegistry::obligationToken(expected),
		      Phase5WheelConsumerRegistry::obligationToken(actual));
	check(name, actual == expected, detail);
}

void checkRefusal(const char *name, uint8_t actual, uint8_t expected)
{
	char detail[128];
	std::snprintf(detail, sizeof(detail), "expected=%s actual=%s",
		      Phase5WheelConsumerRegistry::refusalToken(expected),
		      Phase5WheelConsumerRegistry::refusalToken(actual));
	check(name, actual == expected, detail);
}

Phase5WheelConsumerRegistry &registry()
{
	return phase5WheelConsumerRegistry();
}

// One consumer object: constructed, initialised, and grantable. The sequence the two production
// objects perform, in the order they perform it, so that every scenario starts from a live consumer
// rather than from a hand-written registration.
struct Consumer {
	uint32_t instance{0};
	bool grantable{false};
	uint64_t now_us{0};

	Consumer &start(uint64_t at_us)
	{
		now_us = at_us;
		instance = registry().beginConsumer(now_us);
		grantable = registry().consumerInitialised(now_us);
		return *this;
	}

	uint32_t retire(uint64_t at_us)
	{
		now_us = at_us;
		registry().retireConsumer(now_us);
		return instance;
	}
};

// Reserve and consume one ownership, the two calls the manager and the consumer make.
struct Ownership {
	uint64_t token{0};
	bool allocated{false};
	uint8_t reserve_refusal{runwaytakeoff::REGISTRY_OK};

	Ownership &take(uint64_t session, uint64_t now_us)
	{
		OwnershipBinding binding{};
		reserve_refusal = registry().reserveVision(kVisionOwner, session, now_us, binding, allocated);
		token = binding.owner_token;
		return *this;
	}
};

// =================================================================================================
// 1. A chain of rebuilds: every round closes by proof, and nothing about the ledger drifts
// =================================================================================================
//
// One rebuild is easy to get right by accident. Three in a row is where an instance counter that is
// reused, a token that is allowed to move on a closure, or a proof record that is never released all
// become visible as a drift rather than as a single wrong value.
void scenarioRebuildChainClosesEveryRoundByProof()
{
	registry().settleProcessIdentity(kBootNonce);
	Consumer consumer{};
	consumer.start(kStartUs);
	checkInteger("the_first_consumer_is_the_first_instance", consumer.instance, 1);

	uint64_t now = kStartUs;
	uint64_t previous_token = 0;
	uint32_t previous_instance = consumer.instance;
	uint32_t previous_rebuild_sequence = registry().rebuildSequence();

	for (int round = 1; round <= 3; round++) {
		now += kCycleUs;

		const Ownership ownership = Ownership{}.take(kSessionA, now);
		checkRefusal(round == 1 ? "the_first_round_reserves" : "the_next_round_reserves",
			     ownership.reserve_refusal, runwaytakeoff::REGISTRY_OK);
		check("the_round_allocated_a_new_owner", ownership.allocated);

		char name[64];
		std::snprintf(name, sizeof(name), "round_%d_takes_the_next_token", round);
		checkInteger(name, static_cast<long long>(ownership.token),
			     static_cast<long long>(previous_token + 1));

		if (round > 1) {
			std::snprintf(name, sizeof(name), "round_%d_token_is_strictly_greater", round);
			check(name, ownership.token > previous_token);
		}

		previous_token = ownership.token;

		checkRefusal("the_round_heading_is_consumed", registry().consumeVision(ownership.token, now),
			     runwaytakeoff::REGISTRY_OK);
		checkObligation("the_round_heading_is_active", registry().obligation(),
				runwaytakeoff::OBLIGATION_ACTIVE);

		// The consumer stops, having owned the heading, and a new object takes its place.
		consumer.retire(now);
		now += kCycleUs;
		consumer.start(now);

		std::snprintf(name, sizeof(name), "round_%d_rebuild_takes_the_next_instance", round);
		checkInteger(name, consumer.instance, static_cast<long long>(previous_instance + 1));
		check("the_rebuilt_consumer_is_grantable", consumer.grantable);
		checkInteger("the_rebuild_advanced_the_object_sequence", registry().rebuildSequence(),
			     static_cast<long long>(previous_rebuild_sequence + 1));

		previous_instance = consumer.instance;
		previous_rebuild_sequence = registry().rebuildSequence();

		check("the_rebuild_proof_is_held_for_the_manager", registry().rebuildProofHeld());
		checkInteger("the_proof_names_the_old_instance",
			     static_cast<long long>(registry().rebuildProofOldInstance()),
			     static_cast<long long>(previous_instance - 1));
		checkInteger("the_proof_names_the_live_instance",
			     static_cast<long long>(registry().rebuildProofNewInstance()),
			     static_cast<long long>(consumer.instance));
		checkInteger("the_proof_names_the_reserved_token",
			     static_cast<long long>(registry().rebuildProofToken()),
			     static_cast<long long>(ownership.token));

		uint8_t refusal = runwaytakeoff::REGISTRY_OK;
		check("the_proof_closes_the_round_obligation", registry().offerRebuildProof(now, refusal));
		checkRefusal("the_closure_reports_success", refusal, runwaytakeoff::REGISTRY_OK);
		checkObligation("the_closure_is_by_rebuild", registry().obligation(),
				runwaytakeoff::OBLIGATION_CLOSED_BY_REBUILD);
		check("the_proof_is_released_by_its_own_closure", !registry().rebuildProofHeld());

		// The teardown record the proof rested on is consumed by the closure, so a flight with more
		// rebuilds than the table has slots does not run out of them for want of reuse.
		checkInteger("the_teardown_record_was_reclaimed", registry().retiredCount(), 0);
	}

	checkInteger("three_rounds_allocated_three_tokens", registry().allocations(), 3);
	checkInteger("three_rounds_closed_without_a_receipt", registry().cleanupsCompleted(), 0);
	checkInteger("three_rounds_latched_no_fault", registry().faulted() ? 1 : 0, 0);
	checkInteger("the_live_instance_is_the_last_rebuild",
		     static_cast<long long>(registry().consumerInstance()),
		     static_cast<long long>(previous_instance));
}

// =================================================================================================
// 2. A rebuild while the cleanup is in flight closes by proof, and the old receipt cannot
// =================================================================================================
//
// `OWED` is the state a rebuild is most dangerous in: the heading is known to still be in the wheel,
// and the instance that put it there is gone. The genuine receipt below is one the ledger would have
// accepted had it been read in time; it is refused here because the rebuild came first, and the proof
// closes the obligation anyway.
void scenarioRebuildDuringCleanupHoldClosesByProof()
{
	registry().settleProcessIdentity(kBootNonce);
	Consumer consumer{};
	consumer.start(kStartUs);

	uint64_t now = kStartUs + kCycleUs;
	const Ownership ownership = Ownership{}.take(kSessionA, now);
	registry().consumeVision(ownership.token, now);

	// The arbiter retires the latch: the reserved heading has to come out of the wheel.
	registry().markOwed(now);
	checkObligation("the_heading_is_owed", registry().obligation(), runwaytakeoff::OBLIGATION_OWED);

	// The consumer runs the complete clear and builds its receipt. This is a genuine receipt from the
	// owning instance, produced while that instance was live.
	const CleanupReceipt genuine = registry().completeCleanup(ownership.token,
				      runwaytakeoff::CLEANUP_COMPLETED);
	checkInteger("the_live_instance_produced_a_receipt",
		     static_cast<long long>(genuine.owner_token), static_cast<long long>(ownership.token));

	// The consumer is destroyed before the manager reads that receipt.
	consumer.retire(now);
	now += kCycleUs;
	consumer.start(now);
	check("the_rebuilt_consumer_is_grantable", consumer.grantable);

	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	check("the_stale_receipt_closes_nothing", !registry().recordReceipt(genuine, now, refusal));
	checkRefusal("the_stale_receipt_is_refused_as_stale", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_STALE_INSTANCE);
	checkObligation("the_receipt_left_the_obligation_owed", registry().obligation(),
			runwaytakeoff::OBLIGATION_OWED);

	// The proof is the closure that is true here, and it closes a heading that was owed -- the proof
	// says the residue is gone, which is exactly the condition the obligation was waiting on.
	check("the_proof_closes_the_owed_obligation", registry().offerRebuildProof(now, refusal));
	checkObligation("the_owed_heading_closed_by_rebuild", registry().obligation(),
			runwaytakeoff::OBLIGATION_CLOSED_BY_REBUILD);

	// Afterwards the same receipt is recognised as being about this obligation -- which is now
	// closed -- so the answer is "already recorded" rather than a second closure. What makes that
	// safe is what does *not* happen: nothing is recounted, nothing re-opens, and the route on record
	// is still the rebuild's rather than the receipt's.
	check("the_matching_receipt_reports_the_obligation_already_closed",
	      registry().recordReceipt(genuine, now, refusal));
	checkInteger("no_receipt_was_ever_counted_as_a_closure", registry().receiptsAccepted(), 0);
	checkObligation("the_route_on_record_is_still_the_rebuild", registry().obligation(),
			runwaytakeoff::OBLIGATION_CLOSED_BY_REBUILD);
}

// =================================================================================================
// 3. The new instance cannot answer for the old obligation, with a receipt or without one
// =================================================================================================
//
// The wrong closure this scenario refuses is the subtle one: not an old report arriving late, but the
// *new* object -- which has genuinely cleared its own Phase 5 state -- reporting that the old heading
// is gone. It cannot know that. Its clear is about the state it found, and the heading that is owed
// was written by an object it replaced.
void scenarioNewInstanceCannotCloseWithAReceipt()
{
	registry().settleProcessIdentity(kBootNonce);
	Consumer consumer{};
	consumer.start(kStartUs);
	const uint32_t old_instance = consumer.instance;

	uint64_t now = kStartUs + kCycleUs;
	const Ownership ownership = Ownership{}.take(kSessionA, now);
	registry().consumeVision(ownership.token, now);

	consumer.retire(now);
	now += kCycleUs;
	consumer.start(now);
	const uint32_t new_instance = consumer.instance;
	checkInteger("the_rebuild_took_the_next_instance", new_instance, old_instance + 1);

	// The facility will not build a receipt for this object under the old token: the binding names the
	// instance that held the reservation, and that is not this one.
	const CleanupReceipt from_new_object = registry().completeCleanup(ownership.token,
					  runwaytakeoff::CLEANUP_COMPLETED);
	checkInteger("the_new_instance_gets_no_receipt_for_the_old_token",
		     static_cast<long long>(from_new_object.owner_token), 0);
	checkInteger("the_new_instance_receipt_names_no_instance", from_new_object.consumer_instance, 0);

	// A receipt assembled by hand, naming the new instance, is refused on its instance -- the manager
	// may be reading a topic written by an object whose identity is exactly what is in doubt.
	CleanupReceipt forged{};
	forged.owner_token = ownership.token;
	forged.process_id = registry().processId();
	forged.consumer_instance = new_instance;
	forged.owner = kVisionOwner;
	forged.result = runwaytakeoff::CLEANUP_COMPLETED;

	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	check("the_relabelled_receipt_closes_nothing", !registry().recordReceipt(forged, now, refusal));
	checkRefusal("the_relabelled_receipt_is_refused_as_stale", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_STALE_INSTANCE);

	// The obligation is where it was, and the proof is what closes it.
	checkObligation("the_obligation_is_untouched_by_both", registry().obligation(),
			runwaytakeoff::OBLIGATION_ACTIVE);
	check("the_proof_is_the_closure", registry().offerRebuildProof(now, refusal));
	checkObligation("the_obligation_closed_by_rebuild", registry().obligation(),
			runwaytakeoff::OBLIGATION_CLOSED_BY_REBUILD);
}

// =================================================================================================
// 4. The token is kept, never re-bound, and never handed out again
// =================================================================================================
//
// "Never re-bind" is a claim about two moments: while the closed obligation still holds the slot, and
// after a new ownership has taken it. Both are asserted, because a re-bind that only happened on the
// next allocation would be invisible in the first.
void scenarioTheClosedBindingIsNeverRebound()
{
	registry().settleProcessIdentity(kBootNonce);
	Consumer consumer{};
	consumer.start(kStartUs);
	const uint32_t old_instance = consumer.instance;

	uint64_t now = kStartUs + kCycleUs;
	const Ownership first = Ownership{}.take(kSessionA, now);
	registry().consumeVision(first.token, now);

	consumer.retire(now);
	now += kCycleUs;
	consumer.start(now);
	const uint32_t new_instance = consumer.instance;

	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	check("the_proof_closes_the_first_obligation", registry().offerRebuildProof(now, refusal));

	// The closed binding still names the object the heading was reserved for. That is what makes the
	// closure reportable: the ledger can say which ownership was accounted for.
	checkInteger("the_closed_binding_keeps_the_reserved_token",
		     static_cast<long long>(registry().binding().owner_token),
		     static_cast<long long>(first.token));
	checkInteger("the_closed_binding_keeps_the_old_instance", registry().binding().consumer_instance,
		     old_instance);
	checkInteger("the_live_instance_is_still_the_rebuild", registry().consumerInstance(),
		     new_instance);
	checkObligation("the_closed_state_is_terminal", registry().obligation(),
			runwaytakeoff::OBLIGATION_CLOSED_BY_REBUILD);

	// The old token cannot be consumed again, and the new object cannot take it: consumption requires
	// the binding's instance to be the live one, which a rebuild ended.
	checkRefusal("the_closed_token_cannot_be_consumed_again",
		     registry().consumeVision(first.token, now), runwaytakeoff::REGISTRY_REFUSED_TOKEN_CLOSED);

	// A new ownership takes a strictly greater token, and it names the object that is live now --
	// which is how the new ownership is attributable while the old one is still reported as the old
	// instance's.
	now += kCycleUs;
	const Ownership second = Ownership{}.take(kSessionA, now);
	checkRefusal("the_new_ownership_is_reserved", second.reserve_refusal, runwaytakeoff::REGISTRY_OK);
	check("the_new_ownership_was_an_allocation", second.allocated);
	checkInteger("the_new_ownership_took_the_next_token",
		     static_cast<long long>(second.token), static_cast<long long>(first.token + 1));
	checkInteger("the_new_ownership_names_the_live_instance",
		     registry().binding().consumer_instance, new_instance);

	// And now the old token is not a closed token to this ledger any more: the single slot is taken by
	// the new ownership, so the answer is a mismatch rather than a closure -- which is the safe
	// direction, and it is why a receipt for the old token arriving after this point cannot be read as
	// being about anything.
	checkRefusal("the_old_token_is_no_longer_even_a_closed_token",
		     registry().consumeVision(first.token, now), runwaytakeoff::REGISTRY_REFUSED_TOKEN_MISMATCH);
	checkRefusal("the_new_token_is_consumable", registry().consumeVision(second.token, now),
		     runwaytakeoff::REGISTRY_OK);
}

// =================================================================================================
// 5. An instance that never retired keeps the fault, and saves no proof
// =================================================================================================
//
// The consumer that vanishes without revoking its identity is the case the plan treats as unprovable:
// an object that may still be running can still be writing the wheel. The new object's clear says
// nothing about it, so no proof is saved and the facility latches rather than closing anything.
void scenarioUnretiredInstanceLatchesAndProvesNothing()
{
	registry().settleProcessIdentity(kBootNonce);
	Consumer consumer{};
	consumer.start(kStartUs);

	uint64_t now = kStartUs + kCycleUs;
	const Ownership ownership = Ownership{}.take(kSessionA, now);
	registry().consumeVision(ownership.token, now);

	const CleanupReceipt genuine = registry().completeCleanup(ownership.token,
				      runwaytakeoff::CLEANUP_COMPLETED);

	// No retirement: the object is replaced outright, as a module reload or a destroyed instance would.
	now += kCycleUs;
	const uint32_t orphaned = consumer.instance;
	consumer.start(now);
	const uint32_t replacement = consumer.instance;

	check("the_object_over_an_unretired_one_is_not_grantable", !consumer.grantable);
	checkInteger("the_unretired_instance_was_recorded", registry().priorInstanceUnretired(), orphaned);
	checkInteger("the_fault_latched", registry().faulted() ? 1 : 0, 1);
	checkRefusal("the_fault_names_the_stale_instance", registry().faultReason(),
		     runwaytakeoff::REGISTRY_REFUSED_STALE_INSTANCE);
	check("no_proof_was_saved", !registry().rebuildProofHeld());
	checkInteger("the_replacement_did_not_become_grantable", registry().registration(),
		     runwaytakeoff::CONSUMER_INITIALISING);

	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	OwnershipBinding binding{};
	bool allocated = false;

	// Everything that could close or re-open is shut: no new owner, no consumption, no proof, and the
	// genuine receipt is refused by the latch. The receipt never reaches its own staleness test -- the
	// obligation is the fault state rather than an open one, so the route that would have compared its
	// instance is not entered at all. The latch is the outer answer, and it is the right one here: the
	// heading was never proven gone, and no receipt can prove it.
	checkRefusal("a_new_owner_is_refused_after_the_fault",
		     registry().reserveVision(kVisionOwner, kSessionA, now, binding, allocated),
		     runwaytakeoff::REGISTRY_REFUSED_FAULT_LATCHED);
	check("the_fault_allocated_nothing", !allocated);
	checkInteger("the_fault_minted_no_token", registry().allocations(), 1);
	checkRefusal("consumption_is_refused_after_the_fault",
		     registry().consumeVision(ownership.token, now), runwaytakeoff::REGISTRY_REFUSED_FAULT_LATCHED);
	check("the_proof_route_closes_nothing", !registry().offerRebuildProof(now, refusal));
	checkRefusal("the_proof_route_is_refused_after_the_fault", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_NO_OBLIGATION);
	check("the_genuine_receipt_closes_nothing", !registry().recordReceipt(genuine, now, refusal));
	checkRefusal("the_genuine_receipt_is_refused_by_the_latch", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_FAULT_LATCHED);

	// The obligation is the terminal fault state, not a closed one: nothing about the heading was
	// proven, and the ledger says so rather than forgetting it.
	checkObligation("the_obligation_cannot_be_closed", registry().obligation(),
			runwaytakeoff::OBLIGATION_FAULT);
	checkInteger("the_replacement_is_still_the_live_instance", registry().consumerInstance(), replacement);
	checkInteger("no_receipt_was_accepted", registry().receiptsAccepted(), 0);
}

// =================================================================================================
// 6. A second rebuild before the proof is read keeps the fault
// =================================================================================================
//
// The proof is saved once and is not overwritten, so a second rebuild arriving before the manager has
// read the first leaves the facility holding a proof about an object that is no longer live. That is
// not closeable -- and the scenario asserts the safe direction rather than pretending otherwise: the
// obligation stays shut, the fault stands, and the proof is still on the ledger for the status topic
// to report. The alternative -- accepting a proof about a replaced object -- would be exactly the
// attribution error the whole facility exists to prevent.
void scenarioSecondRebuildBeforeTheProofIsReadKeepsTheFault()
{
	registry().settleProcessIdentity(kBootNonce);
	Consumer consumer{};
	consumer.start(kStartUs);

	uint64_t now = kStartUs + kCycleUs;
	const Ownership ownership = Ownership{}.take(kSessionA, now);
	registry().consumeVision(ownership.token, now);

	consumer.retire(now);
	now += kCycleUs;
	consumer.start(now);
	check("the_first_rebuild_is_grantable", consumer.grantable);
	check("the_first_proof_is_held", registry().rebuildProofHeld());

	const uint32_t proof_old = registry().rebuildProofOldInstance();
	const uint32_t proof_new = registry().rebuildProofNewInstance();

	// A second rebuild before the manager read the proof. The object being replaced did retire, so
	// the failure here is not an unretired instance -- it is that the proof on the ledger names the
	// object that has just been replaced.
	consumer.retire(now);
	now += kCycleUs;
	consumer.start(now);

	check("the_second_rebuild_is_not_grantable", !consumer.grantable);
	checkInteger("the_second_rebuild_latched_the_fault", registry().faulted() ? 1 : 0, 1);
	checkInteger("the_proof_was_not_overwritten", registry().rebuildProofOldInstance(), proof_old);
	checkInteger("the_proof_still_names_its_own_new_instance", registry().rebuildProofNewInstance(),
		     proof_new);
	check("the_unconsumed_proof_is_still_held", registry().rebuildProofHeld());

	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	check("the_stale_proof_closes_nothing", !registry().offerRebuildProof(now, refusal));
	checkRefusal("the_stale_proof_is_refused_as_no_obligation", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_NO_OBLIGATION);

	OwnershipBinding binding{};
	bool allocated = false;
	checkRefusal("the_fault_refuses_a_new_owner",
		     registry().reserveVision(kVisionOwner, kSessionA, now, binding, allocated),
		     runwaytakeoff::REGISTRY_REFUSED_FAULT_LATCHED);
	check("the_refusal_allocated_nothing", !allocated);
	checkInteger("the_ledger_minted_no_second_token", registry().allocations(), 1);
	checkObligation("the_obligation_stays_shut", registry().obligation(),
			runwaytakeoff::OBLIGATION_FAULT);
}

// =================================================================================================
// 7. Rebuilds with nothing owed move the object sequence and nothing else
// =================================================================================================
//
// A module reload with no obligation open is the benign case, and it is asserted to stay benign: the
// object sequence moves -- the manager compares it across a receipt and has to see a rebuild -- while
// no teardown record is written, no proof is saved and no token is minted.
void scenarioRebuildsWithoutOwnershipStayBenign()
{
	registry().settleProcessIdentity(kBootNonce);
	Consumer consumer{};
	consumer.start(kStartUs);

	uint64_t now = kStartUs;
	uint32_t previous_sequence = registry().rebuildSequence();
	uint32_t previous_instance = consumer.instance;

	for (int round = 1; round <= 3; round++) {
		consumer.retire(now);
		now += kCycleUs;
		consumer.start(now);

		char name[64];
		std::snprintf(name, sizeof(name), "benign_round_%d_is_grantable", round);
		check(name, consumer.grantable);
		std::snprintf(name, sizeof(name), "benign_round_%d_takes_the_next_instance", round);
		checkInteger(name, consumer.instance, static_cast<long long>(previous_instance + 1));
		std::snprintf(name, sizeof(name), "benign_round_%d_advances_the_object_sequence", round);
		checkInteger(name, registry().rebuildSequence(),
			     static_cast<long long>(previous_sequence + 1));

		previous_instance = consumer.instance;
		previous_sequence = registry().rebuildSequence();

		checkInteger("a_benign_rebuild_writes_no_teardown_record", registry().retiredCount(), 0);
		check("a_benign_rebuild_saves_no_proof", !registry().rebuildProofHeld());
		checkInteger("a_benign_rebuild_marks_no_residue", registry().residueMarked() ? 1 : 0, 0);
	}

	// And the first ownership of this process still takes the first token and names the live object.
	now += kCycleUs;
	const Ownership ownership = Ownership{}.take(kSessionA, now);
	checkRefusal("the_first_ownership_is_still_available", ownership.reserve_refusal,
		     runwaytakeoff::REGISTRY_OK);
	checkInteger("the_first_ownership_is_the_first_token",
		     static_cast<long long>(ownership.token), 1);
	checkInteger("the_first_ownership_names_the_live_instance",
		     registry().binding().consumer_instance, previous_instance);
	checkRefusal("the_first_ownership_is_consumable", registry().consumeVision(ownership.token, now),
		     runwaytakeoff::REGISTRY_OK);
}

// =================================================================================================
// 8. A module rebuild does not reopen a latched ledger, and does not become a new process
// =================================================================================================
//
// The plan forbids a module rebuild from masquerading as a process restart, in both directions: it
// must not hand out a new process identity, and it must not clear anything. Asserted here against a
// latched facility, because that is where a mistaken reset would be most tempting.
void scenarioModuleRebuildDoesNotReopenALatchedLedger()
{
	registry().settleProcessIdentity(kBootNonce);
	Consumer consumer{};
	consumer.start(kStartUs);

	uint64_t now = kStartUs + kCycleUs;
	const Ownership ownership = Ownership{}.take(kSessionA, now);
	registry().consumeVision(ownership.token, now);

	// Latch through a real path: a replacement over an object that never retired.
	now += kCycleUs;
	consumer.start(now);
	checkInteger("the_facility_latched", registry().faulted() ? 1 : 0, 1);

	const uint64_t process_id = registry().processId();

	// The boot identity is reported again, differently: a module that generates it was rebuilt.
	registry().settleProcessIdentity(kOtherBootNonce);

	checkInteger("the_process_identity_did_not_change",
		     static_cast<long long>(registry().processId()), static_cast<long long>(process_id));
	checkInteger("the_module_rebuild_was_recorded", registry().processRebuilds(), 1);
	checkInteger("the_reported_identity_was_updated",
		     static_cast<long long>(registry().bootNonce()),
		     static_cast<long long>(kOtherBootNonce));
	checkInteger("the_fault_survived_the_module_rebuild", registry().faulted() ? 1 : 0, 1);

	// Nothing is re-granted by the rebuild.
	OwnershipBinding binding{};
	bool allocated = false;
	checkRefusal("the_module_rebuild_granted_no_owner",
		     registry().reserveVision(kVisionOwner, kSessionA, now, binding, allocated),
		     runwaytakeoff::REGISTRY_REFUSED_FAULT_LATCHED);
	checkRefusal("the_module_rebuild_reopened_no_consumption",
		     registry().consumeVision(ownership.token, now), runwaytakeoff::REGISTRY_REFUSED_FAULT_LATCHED);
	checkInteger("the_token_sequence_did_not_restart", registry().allocations(), 1);
	checkObligation("the_obligation_is_still_the_fault", registry().obligation(),
			runwaytakeoff::OBLIGATION_FAULT);

	// A zero identity settles nothing, as in a process that came up before the boot identity arrived.
	registry().settleProcessIdentity(0);
	checkInteger("a_zero_identity_changed_nothing",
		     static_cast<long long>(registry().processId()), static_cast<long long>(process_id));
	checkInteger("a_zero_identity_recorded_no_rebuild", registry().processRebuilds(), 1);
}

struct Scenario {
	const char *name;
	void (*run)();
};

constexpr Scenario kScenarios[] = {
	{"rebuild_chain_closes_every_round_by_proof", scenarioRebuildChainClosesEveryRoundByProof},
	{"rebuild_during_cleanup_hold_closes_by_proof", scenarioRebuildDuringCleanupHoldClosesByProof},
	{"new_instance_cannot_close_with_a_receipt", scenarioNewInstanceCannotCloseWithAReceipt},
	{"the_closed_binding_is_never_rebound", scenarioTheClosedBindingIsNeverRebound},
	{"unretired_instance_latches_and_proves_nothing", scenarioUnretiredInstanceLatchesAndProvesNothing},
	{"second_rebuild_before_the_proof_is_read", scenarioSecondRebuildBeforeTheProofIsReadKeepsTheFault},
	{"rebuilds_without_ownership_stay_benign", scenarioRebuildsWithoutOwnershipStayBenign},
	{"module_rebuild_does_not_reopen_a_latched_ledger", scenarioModuleRebuildDoesNotReopenALatchedLedger},
};

constexpr int kScenarioCount = static_cast<int>(sizeof(kScenarios) / sizeof(kScenarios[0]));

} // namespace

int main(int argc, char **argv)
{
	if (argc < 2 || std::string(argv[1]) == "list") {
		std::fprintf(stdout, "PHASE5_CONSUMER_REBUILD_PROOF v1 scenarios=%d\n", kScenarioCount);

		for (int i = 0; i < kScenarioCount; ++i) {
			std::fprintf(stdout, "SCENARIO %s\n", kScenarios[i].name);
		}

		return 0;
	}

	const std::string wanted = argv[1];

	for (int i = 0; i < kScenarioCount; ++i) {
		if (wanted == kScenarios[i].name) {
			std::fprintf(stdout, "SCENARIO_BEGIN %s\n", kScenarios[i].name);
			kScenarios[i].run();
			std::fprintf(stdout, "SUMMARY scenario=%s checks=%d failures=%d\n", kScenarios[i].name,
				     g_checks, g_failures);
			return g_failures == 0 ? 0 : 1;
		}
	}

	std::fprintf(stderr, "unknown scenario '%s'\n", argv[1]);
	return 2;
}
