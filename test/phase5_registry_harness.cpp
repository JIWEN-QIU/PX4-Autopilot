/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

// The Phase 5 wheel-consumer registration facility, executed on the host.
//
// Which consumer an obligation belongs to, what happens when the object behind it is replaced, and
// what a receipt is allowed to close are the parts of Phase 5 a reader is least able to check by
// inspection -- they are rules about identity and lifetime, and a plausible-looking implementation of
// them is wrong in ways nothing on the wire reveals. So they are driven here rather than only read
// out of the modules that use them.
//
// The harness links the production arbiter source and nothing else: no PX4 headers, no uORB, no
// scheduler, no threads. A scenario is a sequence of calls on a facility the scenario owns, so nothing
// hidden happens between them and a failure points at one rule.
//
// It is compiled by two suites, and the group argument selects which half runs:
//   `phase5_reserved_vision_production_test.py`  -- reservation, consumption and receipt scenarios
//   `phase5_consumer_rebuild_proof_test.py`      -- object rebuild and full restart scenarios
// `all` runs both.

#include "Phase5Rollout.h"

#include <cstdio>
#include <cstring>

using namespace runwaytakeoff;

namespace
{

int g_checks = 0;
int g_failures = 0;
const char *g_group = "all";

void check(const char *name, const bool ok)
{
	g_checks++;

	if (!ok) {
		g_failures++;
		std::printf("FAIL %s\n", name);

	} else {
		std::printf("ok   %s\n", name);
	}
}

bool inGroup(const char *group)
{
	return std::strcmp(g_group, "all") == 0 || std::strcmp(g_group, group) == 0;
}

// The facility takes the owner as a plain `uint8_t`, and the harness names it from the arbiter's own
// enumeration rather than with a literal, so that a renumbering on either side is a compile error
// here instead of a silently wrong scenario.
constexpr uint8_t kOwnerVision = static_cast<uint8_t>(Phase5Rollout::OWNER_VISION);
constexpr uint8_t kOwnerReset = static_cast<uint8_t>(Phase5Rollout::OWNER_NEUTRAL_RESET);

constexpr uint64_t kSession = 0x5100'0000'0000'0001ull;
constexpr uint64_t kOtherSession = 0x5100'0000'0000'0002ull;
constexpr uint64_t kBootNonce = 0x5eed'0000'0000'0001ull;

// A facility with a settled process identity and one registered, grantable consumer: the state every
// scenario starts from unless the scenario is specifically about arriving at it.
struct Fixture {
	Phase5WheelConsumerRegistry registry{};
	uint64_t now{1'000'000};

	explicit Fixture(const uint64_t boot_nonce = kBootNonce)
	{
		registry.settleProcessIdentity(boot_nonce);
		registry.beginConsumer(now);
		registry.consumerInitialised(now);
	}

	uint64_t tick()
	{
		now += 1'000;
		return now;
	}

	uint8_t reserve(OwnershipBinding &binding, bool &allocated, const uint8_t owner = kOwnerVision,
			const uint64_t session = kSession)
	{
		return registry.reserveVision(owner, session, tick(), binding, allocated);
	}
};

// A receipt round trip driven the way the two modules drive it: the consumer asks the facility for the
// receipt on the token it holds, and the manager records what it read back.
bool cleanupRoundTrip(Fixture *fixture, const uint64_t token, const uint8_t result)
{
	const CleanupReceipt receipt = fixture->registry.completeCleanup(token, result);

	if (receipt.result != result) {
		return false;
	}

	uint8_t refusal = REGISTRY_OK;
	return fixture->registry.recordReceipt(receipt, fixture->tick(), refusal);
}

// -------------------------------------------------------------------------------------------------
// Reservation, consumption and receipts
// -------------------------------------------------------------------------------------------------

void scenario_identity_and_registration()
{
	{
		Phase5WheelConsumerRegistry fresh{};
		OwnershipBinding binding{};
		bool allocated = true;
		const uint8_t result = fresh.reserveVision(kOwnerVision, kSession, 10'000, binding, allocated);

		check("reserve_without_a_process_identity_is_refused",
		      result == REGISTRY_REFUSED_NO_PROCESS && !allocated && binding.owner_token == 0);
		check("a_fresh_facility_holds_no_consumer_no_obligation_and_no_token",
		      fresh.registration() == CONSUMER_ABSENT && fresh.obligation() == OBLIGATION_NONE
		      && fresh.allocations() == 0 && fresh.processId() == 0
		      && fresh.consumerInstance() == 0 && fresh.ownerToken() == 0);
	}

	{
		Phase5WheelConsumerRegistry settled{};
		settled.settleProcessIdentity(kBootNonce);
		settled.settleProcessIdentity(kBootNonce);

		check("the_process_identity_is_settled_once",
		      settled.processId() == kBootNonce && settled.bootNonce() == kBootNonce
		      && settled.processRebuilds() == 0);

		// A different boot identity inside the same process is the module that reports it having been
		// rebuilt -- which the plan requires not to look like a restart.
		settled.settleProcessIdentity(kBootNonce + 1);

		check("a_later_different_boot_identity_is_a_module_rebuild_and_not_a_new_process",
		      settled.processId() == kBootNonce && settled.bootNonce() == kBootNonce + 1
		      && settled.processRebuilds() == 1);

		settled.settleProcessIdentity(0);

		check("a_zero_boot_identity_settles_nothing_and_forgets_nothing",
		      settled.processId() == kBootNonce && settled.bootNonce() == kBootNonce + 1);
	}

	{
		Phase5WheelConsumerRegistry settled{};
		settled.settleProcessIdentity(kBootNonce);
		OwnershipBinding binding{};
		bool allocated = false;

		check("reserve_without_a_registered_consumer_is_refused",
		      settled.reserveVision(kOwnerVision, kSession, 20'000, binding, allocated)
		      == REGISTRY_REFUSED_NO_CONSUMER);

		settled.beginConsumer(20'000);

		check("a_constructed_consumer_is_not_grantable_before_it_has_initialised",
		      settled.snapshot().registration == CONSUMER_INITIALISING
		      && settled.reserveVision(kOwnerVision, kSession, 20'000, binding, allocated)
		      == REGISTRY_REFUSED_CONSUMER_NOT_GRANTABLE);

		check("initialisation_makes_the_registration_grantable",
		      settled.consumerInitialised(20'000)
		      && settled.snapshot().registration == CONSUMER_GRANTABLE);
	}

	{
		Fixture fixture{};

		check("the_first_consumer_takes_instance_one",
		      fixture.registry.consumerInstance() == 1 && fixture.registry.rebuildSequence() == 1);

		fixture.registry.retireConsumer(fixture.tick());
		check("a_retired_consumer_is_recorded_as_retired",
		      fixture.registry.registration() == CONSUMER_RETIRED);

		OwnershipBinding binding{};
		bool allocated = false;

		check("a_retired_consumer_may_not_be_granted_ownership",
		      fixture.registry.reserveVision(kOwnerVision, kSession, fixture.tick(), binding, allocated)
		      == REGISTRY_REFUSED_CONSUMER_NOT_GRANTABLE);

		const uint32_t second = fixture.registry.beginConsumer(fixture.tick());

		check("the_instance_sequence_is_monotonic_across_rebuilds",
		      second == 2 && fixture.registry.rebuildSequence() == 2);
	}
}

void scenario_reservation()
{
	{
		Fixture fixture{};
		OwnershipBinding binding{};
		bool allocated = false;

		const uint8_t result = fixture.reserve(binding, allocated);

		check("the_first_reserved_frame_allocates_a_token",
		      result == REGISTRY_OK && allocated && binding.owner_token == 1
		      && fixture.registry.ownerToken() == 1
		      && fixture.registry.obligation() == OBLIGATION_POSSIBLY_OWNED);

		check("a_reservation_names_the_process_and_the_live_instance_rather_than_the_callers_claim",
		      binding.process_id == fixture.registry.processId()
		      && binding.consumer_instance == fixture.registry.consumerInstance()
		      && binding.flight_session_id == kSession
		      && binding.owner == kOwnerVision);

		check("a_reservation_marks_that_phase5_residue_may_exist",
		      fixture.registry.residueMarked() && fixture.registry.allocations() == 1);

		OwnershipBinding again{};
		bool reallocated = true;
		const uint8_t reaffirm = fixture.reserve(again, reallocated);

		check("a_repeat_frame_reaffirms_the_same_token_without_allocating",
		      reaffirm == REGISTRY_OK && !reallocated && again.owner_token == 1
		      && fixture.registry.allocations() == 1
		      && fixture.registry.obligation() == OBLIGATION_POSSIBLY_OWNED);

		OwnershipBinding other{};
		bool other_allocated = false;

		check("another_session_may_not_publish_over_an_open_obligation",
		      fixture.registry.reserveVision(kOwnerVision, kOtherSession, fixture.tick(), other,
				      other_allocated) == REGISTRY_REFUSED_OBLIGATION_OPEN);

		check("another_owner_may_not_publish_over_an_open_obligation",
		      fixture.registry.reserveVision(kOwnerReset, kSession, fixture.tick(), other,
				      other_allocated) == REGISTRY_REFUSED_OBLIGATION_OPEN);

		check("a_session_of_zero_is_refused_as_a_purpose_claim",
		      fixture.registry.reserveVision(kOwnerVision, 0, fixture.tick(), other, other_allocated)
		      == REGISTRY_REFUSED_PURPOSE);

		check("a_refused_reservation_does_not_move_the_obligation_or_the_token",
		      fixture.registry.obligation() == OBLIGATION_POSSIBLY_OWNED
		      && fixture.registry.ownerToken() == 1 && fixture.registry.allocations() == 1
		      && other.owner_token == 0 && !other_allocated);
	}

	{
		Fixture fixture{};
		OwnershipBinding binding{};
		bool allocated = false;
		fixture.reserve(binding, allocated);

		fixture.registry.latchFault(REGISTRY_REFUSED_CAPACITY, fixture.tick());
		OwnershipBinding after{};
		bool after_allocated = true;

		check("a_latched_fault_refuses_a_new_owner",
		      fixture.registry.reserveVision(kOwnerVision, kSession, fixture.tick(), after,
				      after_allocated) == REGISTRY_REFUSED_FAULT_LATCHED
		      && fixture.registry.faulted()
		      && fixture.registry.faultReason() == REGISTRY_REFUSED_CAPACITY
		      && !after_allocated);

		// The latch is the whole point: what it records is that Phase 5 could not establish its own
		// residue was gone, and nothing observed afterwards changes what was already true.
		const CleanupReceipt receipt =
			fixture.registry.completeCleanup(binding.owner_token, CLEANUP_COMPLETED);
		uint8_t refusal = REGISTRY_OK;
		fixture.registry.recordReceipt(receipt, fixture.tick(), refusal);

		check("a_latched_fault_survives_every_later_observation",
		      fixture.registry.faulted()
		      && fixture.registry.reserveVision(kOwnerVision, kSession, fixture.tick(), after,
				      after_allocated) == REGISTRY_REFUSED_FAULT_LATCHED);
	}

	{
		Fixture fixture{};
		OwnershipBinding binding{};
		bool allocated = false;
		fixture.reserve(binding, allocated);

		check("a_reservation_that_was_never_consumed_still_closes",
		      cleanupRoundTrip(&fixture, binding.owner_token, CLEANUP_NOT_OWED)
		      && fixture.registry.obligation() == OBLIGATION_CLOSED_ACK);

		OwnershipBinding next{};
		bool next_allocated = false;
		const uint8_t result = fixture.reserve(next, next_allocated);

		check("a_new_token_is_allocated_only_after_the_previous_obligation_closes",
		      result == REGISTRY_OK && next_allocated && next.owner_token == 2
		      && fixture.registry.allocations() == 2
		      && fixture.registry.obligation() == OBLIGATION_POSSIBLY_OWNED);
	}
}

void scenario_consumption()
{
	{
		Fixture fixture{};
		OwnershipBinding binding{};
		bool allocated = false;
		fixture.reserve(binding, allocated);

		check("the_first_consumption_moves_a_reservation_to_active",
		      fixture.registry.consumeVision(binding.owner_token, fixture.tick()) == REGISTRY_OK
		      && fixture.registry.obligation() == OBLIGATION_ACTIVE);

		check("a_repeat_consumption_on_the_same_token_keeps_it_active_and_allocates_nothing",
		      fixture.registry.consumeVision(binding.owner_token, fixture.tick()) == REGISTRY_OK
		      && fixture.registry.obligation() == OBLIGATION_ACTIVE
		      && fixture.registry.allocations() == 1
		      && fixture.registry.ownerToken() == binding.owner_token);

		check("a_foreign_token_is_refused_and_leaves_the_obligation_alone",
		      fixture.registry.consumeVision(binding.owner_token + 7, fixture.tick())
		      == REGISTRY_REFUSED_TOKEN_MISMATCH
		      && fixture.registry.obligation() == OBLIGATION_ACTIVE
		      && fixture.registry.ownerToken() == binding.owner_token);
	}

	{
		Fixture fixture{};
		OwnershipBinding binding{};
		bool allocated = false;
		fixture.reserve(binding, allocated);
		cleanupRoundTrip(&fixture, binding.owner_token, CLEANUP_COMPLETED);

		check("a_closed_token_cannot_be_consumed_again",
		      fixture.registry.consumeVision(binding.owner_token, fixture.tick())
		      == REGISTRY_REFUSED_TOKEN_CLOSED
		      && fixture.registry.obligation() == OBLIGATION_CLOSED_ACK);
	}

	{
		Fixture fixture{};

		check("consumption_with_no_obligation_at_all_is_refused",
		      fixture.registry.consumeVision(1, fixture.tick())
		      == REGISTRY_REFUSED_NO_OBLIGATION);
	}
}

void scenario_receipts()
{
	{
		Fixture fixture{};
		OwnershipBinding binding{};
		bool allocated = false;
		fixture.reserve(binding, allocated);
		fixture.registry.consumeVision(binding.owner_token, fixture.tick());

		const CleanupReceipt receipt =
			fixture.registry.completeCleanup(binding.owner_token, CLEANUP_COMPLETED);

		check("a_receipt_is_filled_from_the_facilitys_own_binding",
		      receipt.owner_token == binding.owner_token
		      && receipt.process_id == fixture.registry.processId()
		      && receipt.consumer_instance == fixture.registry.consumerInstance()
		      && receipt.owner == kOwnerVision && receipt.result == CLEANUP_COMPLETED);

		uint8_t refusal = REGISTRY_OK;

		check("the_owning_instances_receipt_closes_the_obligation",
		      fixture.registry.recordReceipt(receipt, fixture.tick(), refusal)
		      && fixture.registry.obligation() == OBLIGATION_CLOSED_ACK
		      && fixture.registry.cleanupsCompleted() == 1
		      && fixture.registry.receiptsAccepted() == 1
		      && !fixture.registry.residueMarked());

		const uint32_t accepted = fixture.registry.receiptsAccepted();

		check("a_repeat_receipt_is_idempotent",
		      fixture.registry.recordReceipt(receipt, fixture.tick(), refusal)
		      && fixture.registry.obligation() == OBLIGATION_CLOSED_ACK
		      && fixture.registry.receiptsAccepted() == accepted
		      && fixture.registry.cleanupsCompleted() == 1);
	}

	{
		Fixture fixture{};
		OwnershipBinding binding{};
		bool allocated = false;
		fixture.reserve(binding, allocated);

		// A reservation the consumer never took the heading for. It still has to be closable, or the
		// ledger would hang forever on a heading nothing ever held.
		const CleanupReceipt receipt =
			fixture.registry.completeCleanup(binding.owner_token, CLEANUP_NOT_OWED);
		uint8_t refusal = REGISTRY_OK;

		check("a_reservation_that_was_never_consumed_closes_as_not_owed",
		      receipt.result == CLEANUP_NOT_OWED
		      && fixture.registry.recordReceipt(receipt, fixture.tick(), refusal)
		      && fixture.registry.obligation() == OBLIGATION_CLOSED_ACK
		      && fixture.registry.cleanupsCompleted() == 0);
	}

	{
		Fixture fixture{};
		OwnershipBinding binding{};
		bool allocated = false;
		fixture.reserve(binding, allocated);

		const CleanupReceipt receipt =
			fixture.registry.completeCleanup(binding.owner_token, CLEANUP_COMPLETED);
		uint8_t refusal = REGISTRY_OK;

		CleanupReceipt foreign_process = receipt;
		foreign_process.process_id = receipt.process_id + 1;

		check("a_receipt_from_another_process_is_refused",
		      !fixture.registry.recordReceipt(foreign_process, fixture.tick(), refusal)
		      && refusal == REGISTRY_REFUSED_PROCESS_MISMATCH
		      && fixture.registry.obligation() == OBLIGATION_POSSIBLY_OWNED);

		CleanupReceipt foreign_token = receipt;
		foreign_token.owner_token = receipt.owner_token + 3;

		check("a_receipt_for_a_foreign_token_is_refused",
		      !fixture.registry.recordReceipt(foreign_token, fixture.tick(), refusal)
		      && refusal == REGISTRY_REFUSED_TOKEN_MISMATCH);

		const CleanupReceipt empty{};

		check("a_receipt_that_reports_nothing_is_not_a_receipt",
		      !fixture.registry.recordReceipt(empty, fixture.tick(), refusal)
		      && refusal == REGISTRY_REFUSED_TOKEN_MISMATCH);

		check("a_refused_receipt_leaves_the_obligation_and_its_token_exactly_as_they_were",
		      fixture.registry.obligation() == OBLIGATION_POSSIBLY_OWNED
		      && fixture.registry.ownerToken() == binding.owner_token
		      && fixture.registry.receiptsAccepted() == 0
		      && fixture.registry.residueMarked());
	}

	{
		Fixture fixture{};
		OwnershipBinding first{};
		bool allocated = false;
		fixture.reserve(first, allocated);
		cleanupRoundTrip(&fixture, first.owner_token, CLEANUP_COMPLETED);
		const CleanupReceipt first_receipt = fixture.registry.lastReceipt();

		OwnershipBinding second{};
		bool second_allocated = false;
		fixture.reserve(second, second_allocated);
		cleanupRoundTrip(&fixture, second.owner_token, CLEANUP_COMPLETED);

		uint8_t refusal = REGISTRY_OK;

		check("a_receipt_for_an_older_closure_is_refused_rather_than_reattributed",
		      !fixture.registry.recordReceipt(first_receipt, fixture.tick(), refusal)
		      && refusal == REGISTRY_REFUSED_TOKEN_CLOSED
		      && fixture.registry.ownerToken() == second.owner_token
		      && fixture.registry.obligation() == OBLIGATION_CLOSED_ACK);
	}
}

void scenario_mark_owed()
{
	Fixture fixture{};
	OwnershipBinding binding{};
	bool allocated = false;
	fixture.reserve(binding, allocated);

	fixture.registry.markOwed(fixture.tick());
	const uint64_t stamped = fixture.registry.obligationStartedUs();

	check("mark_owed_moves_an_open_obligation_to_owed",
	      fixture.registry.obligation() == OBLIGATION_OWED);

	fixture.registry.markOwed(fixture.tick() + 5'000'000);

	check("mark_owed_is_idempotent_and_is_not_a_restamp",
	      fixture.registry.obligation() == OBLIGATION_OWED
	      && fixture.registry.obligationStartedUs() == stamped
	      && fixture.registry.ownerToken() == binding.owner_token);

	uint8_t refusal = REGISTRY_OK;
	const CleanupReceipt receipt =
		fixture.registry.completeCleanup(binding.owner_token, CLEANUP_COMPLETED);

	check("an_owed_obligation_still_closes_on_a_matching_receipt",
	      fixture.registry.recordReceipt(receipt, fixture.tick(), refusal)
	      && fixture.registry.obligation() == OBLIGATION_CLOSED_ACK);
}

// -------------------------------------------------------------------------------------------------
// Object rebuilds and process restarts
// -------------------------------------------------------------------------------------------------

void scenario_rebuild()
{
	{
		// A consumer constructed over one that never retired. Nothing can prove where the old object's
		// wheel state went, so the new object may not be granted the wheel however carefully it clears
		// its own -- and the fault is the operator's to resolve.
		Fixture fixture{};
		OwnershipBinding binding{};
		bool allocated = false;
		fixture.reserve(binding, allocated);

		const uint32_t second = fixture.registry.beginConsumer(fixture.tick());

		check("a_consumer_replacing_one_that_never_retired_is_reported",
		      second == 2 && fixture.registry.priorInstanceUnretired() == 1);

		check("a_consumer_over_an_unretired_predecessor_may_not_be_granted_the_wheel",
		      !fixture.registry.consumerInitialised(fixture.tick())
		      && fixture.registry.faulted()
		      && fixture.registry.faultReason() == REGISTRY_REFUSED_STALE_INSTANCE
		      && fixture.registry.registration() != CONSUMER_GRANTABLE);

		check("the_unclosed_obligation_is_still_named_after_the_latch",
		      fixture.registry.ownerToken() == binding.owner_token
		      && fixture.registry.obligation() == OBLIGATION_FAULT);

		OwnershipBinding refused{};
		bool refused_allocated = true;

		check("an_unproven_rebuild_forbids_every_new_owner",
		      fixture.registry.reserveVision(kOwnerVision, kSession, fixture.tick(), refused,
				      refused_allocated) == REGISTRY_REFUSED_FAULT_LATCHED
		      && !refused_allocated);
	}

	{
		// The rebuild the plan does allow: the old object retired, the new one cleared the residue, and
		// the closure is the proof rather than a receipt read across the rebuild.
		Fixture fixture{};
		OwnershipBinding binding{};
		bool allocated = false;
		fixture.reserve(binding, allocated);

		const uint32_t old_instance = fixture.registry.consumerInstance();
		fixture.registry.retireConsumer(fixture.tick());

		check("a_retirement_proves_the_old_instance_stopped",
		      fixture.registry.registration() == CONSUMER_RETIRED
		      && fixture.registry.priorInstanceUnretired() == 0
		      && fixture.registry.obligation() == OBLIGATION_POSSIBLY_OWNED);

		fixture.registry.retireConsumer(fixture.tick());

		check("a_second_retirement_is_not_a_second_retirement",
		      fixture.registry.registration() == CONSUMER_RETIRED
		      && !fixture.registry.faulted());

		// A receipt naming the instance that held the reservation, arriving after the object was
		// replaced. It cannot be attributed: the topic is latest-value, so nothing distinguishes a
		// report written before that object stopped from one written after it was replaced.
		CleanupReceipt late{};
		late.owner_token = binding.owner_token;
		late.process_id = fixture.registry.processId();
		late.consumer_instance = old_instance;
		late.owner = kOwnerVision;
		late.result = CLEANUP_COMPLETED;
		uint8_t refusal = REGISTRY_OK;

		fixture.registry.beginConsumer(fixture.tick());

		check("a_receipt_from_before_a_rebuild_cannot_close_the_obligation",
		      !fixture.registry.recordReceipt(late, fixture.tick(), refusal)
		      && refusal == REGISTRY_REFUSED_STALE_INSTANCE
		      && fixture.registry.obligation() == OBLIGATION_POSSIBLY_OWNED);

		fixture.registry.consumerInitialised(fixture.tick());

		check("a_rebuild_over_a_proven_teardown_saves_a_proof",
		      fixture.registry.rebuildProofHeld()
		      && fixture.registry.rebuildProofOldInstance() == old_instance
		      && fixture.registry.rebuildProofNewInstance() == fixture.registry.consumerInstance()
		      && fixture.registry.rebuildProofToken() == binding.owner_token
		      && fixture.registry.registration() == CONSUMER_GRANTABLE);

		check("a_rebuilt_instance_cannot_consume_the_token_reserved_for_its_predecessor",
		      fixture.registry.consumeVision(binding.owner_token, fixture.tick())
		      == REGISTRY_REFUSED_STALE_INSTANCE);

		check("a_rebuilt_instance_cannot_produce_a_receipt_for_its_predecessors_token",
		      fixture.registry.completeCleanup(binding.owner_token, CLEANUP_COMPLETED).result
		      == CLEANUP_NONE);

		check("the_rebuild_proof_closes_the_old_obligation_as_its_own_terminal_state",
		      fixture.registry.offerRebuildProof(fixture.tick(), refusal)
		      && fixture.registry.obligation() == OBLIGATION_CLOSED_BY_REBUILD
		      && !fixture.registry.rebuildProofHeld()
		      && !fixture.registry.residueMarked());

		check("the_closure_does_not_rebind_the_old_token_to_the_new_instance",
		      fixture.registry.ownerToken() == binding.owner_token
		      && fixture.registry.binding().consumer_instance == old_instance
		      && fixture.registry.binding().owner == kOwnerVision);

		OwnershipBinding fresh{};
		bool fresh_allocated = false;

		check("a_fresh_ownership_after_a_rebuild_closure_gets_its_own_token_and_instance",
		      fixture.registry.reserveVision(kOwnerVision, kSession, fixture.tick(), fresh,
				      fresh_allocated) == REGISTRY_OK
		      && fresh_allocated && fresh.owner_token == binding.owner_token + 1
		      && fresh.consumer_instance == fixture.registry.consumerInstance());
	}

	{
		// A rebuild with nothing open. There is no residue for a proof to be about, so nothing is
		// saved and the new object is grantable on its own initialisation alone.
		Fixture fixture{};
		fixture.registry.retireConsumer(fixture.tick());
		fixture.registry.beginConsumer(fixture.tick());

		check("a_rebuild_that_never_owned_phase5_saves_no_proof",
		      fixture.registry.consumerInitialised(fixture.tick())
		      && !fixture.registry.rebuildProofHeld()
		      && fixture.registry.registration() == CONSUMER_GRANTABLE
		      && !fixture.registry.faulted());

		uint8_t refusal = REGISTRY_OK;

		check("offering_a_proof_that_was_never_saved_is_refused",
		      !fixture.registry.offerRebuildProof(fixture.tick(), refusal)
		      && refusal == REGISTRY_REFUSED_NO_OBLIGATION);
	}

	{
		// A full process restart is a fresh facility by construction. It comes up holding nothing, so
		// it can inherit nothing -- which is why no restart detection is needed to be safe.
		Fixture before{};
		OwnershipBinding binding{};
		bool allocated = false;
		before.reserve(binding, allocated);

		Phase5WheelConsumerRegistry after_restart{};

		check("a_process_restart_starts_with_no_process_identity",
		      after_restart.processId() == 0 && after_restart.registration() == CONSUMER_ABSENT
		      && after_restart.obligation() == OBLIGATION_NONE
		      && after_restart.ownerToken() == 0 && after_restart.consumerInstance() == 0
		      && after_restart.allocations() == 0);

		OwnershipBinding refused{};
		bool refused_allocated = true;

		check("a_process_restart_cannot_inherit_the_previous_processs_ownership",
		      after_restart.reserveVision(kOwnerVision, kSession, 30'000, refused, refused_allocated)
		      == REGISTRY_REFUSED_NO_PROCESS
		      && !refused_allocated);

		// And a token from the previous process closes nothing in the new one, even after the new
		// process has settled its own identity and registered its own consumer.
		after_restart.settleProcessIdentity(kBootNonce + 99);
		after_restart.beginConsumer(30'000);
		after_restart.consumerInitialised(30'000);

		CleanupReceipt stale{};
		stale.owner_token = binding.owner_token;
		stale.process_id = before.registry.processId();
		stale.consumer_instance = binding.consumer_instance;
		stale.owner = kOwnerVision;
		stale.result = CLEANUP_COMPLETED;
		uint8_t refusal = REGISTRY_OK;

		check("a_receipt_from_the_previous_process_closes_nothing",
		      !after_restart.recordReceipt(stale, 30'000, refusal)
		      && refusal == REGISTRY_REFUSED_NO_OBLIGATION
		      && after_restart.obligation() == OBLIGATION_NONE);
	}
}

} // namespace

int main(int argc, char **argv)
{
	if (argc > 1) {
		g_group = argv[1];
	}

	// The manager's side of the contract: what a reservation means, what a consumer may take, and what
	// a receipt is allowed to close.
	if (inGroup("vision")) {
		scenario_identity_and_registration();
		scenario_reservation();
		scenario_consumption();
		scenario_receipts();
		scenario_mark_owed();
	}

	// The lifetime side: the object behind the wheel controller being replaced, and the process being
	// restarted, which are the two ways an identity can stop meaning what it meant.
	if (inGroup("rebuild")) {
		scenario_rebuild();
	}

	std::printf("SUMMARY checks=%d failures=%d\n", g_checks, g_failures);
	return g_failures == 0 ? 0 : 1;
}
