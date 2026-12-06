/****************************************************************************
 *
 *   Phase 5 reserved-vision and consumer-rebuild harness.
 *
 *   The Phase 5 ownership work answers one question before it answers anything else: *which* wheel
 *   consumer is a heading attributed to. `Phase5Rollout` decides that a reserved heading may drive
 *   the wheel, `FixedwingAttitudeControl` is the object that applies it and clears it, and neither
 *   can see the other; the registration facility in `Phase5Rollout.cpp` is the identity they agree
 *   through. This harness executes that facility and the arbiter together, against the real sources,
 *   and asserts the protocol rather than reading it.
 *
 *   Three rules make the assertions mean what they say:
 *
 *     * **The facility under test is the production one.** Nothing here reimplements a rule: the
 *       binary links `Phase5Rollout.cpp` (arbiter *and* facility) and, for the complete-clear claims,
 *       the real `fw_wheel_controller.cpp`. The scenarios call `reserveVision`, `consumeVision`,
 *       `completeCleanup`, `recordReceipt`, `offerRebuildProof`, `beginConsumer`,
 *       `consumerInitialised`, `retireConsumer` and `settleProcessIdentity` exactly as the two
 *       production objects do.
 *
 *     * **One scenario per process.** The facility is one per process by design, which makes a fresh
 *       process the only honest model of a fresh flight and the only place a restart can be observed
 *       at all: `restart_inherits_nothing` asserts that a facility that has just come up refuses
 *       everything and holds nothing. The driver runs this binary once per scenario name.
 *
 *     * **The arbiter is cross-checked against the ledger on every cycle.** Whenever a verdict names
 *       a token it must be the ledger's token and not one the arbiter minted, an allocation must be
 *       counted exactly once, and a refusal must claim no purpose. Those invariants are accumulated
 *       per scenario so that a scenario which stops exercising them is visible rather than silent.
 *
 *   The two questions the plan keeps apart are both covered, and they are why the suite is shaped
 *   this way: allocating a *new* owner requires nothing to be open, while consuming an *already
 *   reserved* heading requires the open obligation to match item by item and specifically does not
 *   require the ledger to be empty. Folding them together refuses the first frame after every
 *   reservation -- the one frame the reservation exists for.
 *
 ****************************************************************************/

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cinttypes>
#include <string>

#include "Phase5Rollout.h"
#include "fw_wheel_controller.h"

namespace
{

using runwaytakeoff::Phase5Rollout;
using runwaytakeoff::Phase5WheelConsumerRegistry;
using runwaytakeoff::phase5WheelConsumerRegistry;

using Verdict = Phase5Rollout::Verdict;
using Inputs = Phase5Rollout::Inputs;
using State = Phase5Rollout::State;
using WheelPublisher = Phase5Rollout::WheelPublisher;
using OwnershipBinding = runwaytakeoff::OwnershipBinding;
using CleanupReceipt = runwaytakeoff::CleanupReceipt;
using RegistrationSnapshot = runwaytakeoff::RegistrationSnapshot;

// The flight these scenarios are rollouts of, and the power-on identity the facility is settled
// with. Both are arbitrary; what matters is that they are not zero, because zero is what "no session"
// and "no process" mean to the facility.
constexpr uint64_t kSessionA = 0x5a5a0001ull;
constexpr uint64_t kSessionB = 0x5a5a0002ull;
constexpr uint64_t kBootNonce = 0x1122334455667788ull;
constexpr uint64_t kOtherBootNonce = 0x1122334455667789ull;

// 50 Hz, the rate every controller reached through the mode dispatch runs at.
constexpr uint32_t kCycleUs = 20'000;
constexpr uint64_t kStartUs = 1'000'000;

// The `owner` value the arbiter reserves with. The cross-checks below rely on a receipt being filled
// from the ledger's binding rather than from anything a caller supplies.
constexpr uint8_t kArbiterOwner = static_cast<uint8_t>(Phase5Rollout::OWNER_VISION);

int g_checks = 0;
int g_failures = 0;

void check(const char *name, bool passed, const char *detail = "")
{
	std::fprintf(stdout, "CHECK %s %s%s%s\n", name, passed ? "PASS" : "FAIL",
		     detail[0] != '\0' ? " " : "", detail);

	g_checks++;

	if (!passed) {
		g_failures++;
	}
}

void checkInteger(const char *name, long long actual, long long expected)
{
	char detail[128];
	std::snprintf(detail, sizeof(detail), "expected=%lld actual=%lld", expected, actual);
	check(name, actual == expected, detail);
}

void checkRefusal(const char *name, uint8_t actual, uint8_t expected)
{
	char detail[192];
	std::snprintf(detail, sizeof(detail), "expected=%s actual=%s",
		      Phase5WheelConsumerRegistry::refusalToken(expected),
		      Phase5WheelConsumerRegistry::refusalToken(actual));
	check(name, actual == expected, detail);
}

void checkObligation(const char *name, uint8_t actual, uint8_t expected)
{
	char detail[192];
	std::snprintf(detail, sizeof(detail), "expected=%s actual=%s",
		      Phase5WheelConsumerRegistry::obligationToken(expected),
		      Phase5WheelConsumerRegistry::obligationToken(actual));
	check(name, actual == expected, detail);
}

Phase5WheelConsumerRegistry &registry()
{
	return phase5WheelConsumerRegistry();
}

// The registration handshake the production pair performs: the consumer object is constructed, then
// reports that it finished initialising and its Phase 5 residue is clear. Only after both may it be
// granted ownership, which is why every scenario that expects a reservation starts here.
uint32_t registerConsumer(uint64_t now_us)
{
	const uint32_t instance = registry().beginConsumer(now_us);
	const bool grantable = registry().consumerInitialised(now_us);
	check("consumer_registers_grantable", grantable);
	return instance;
}

// The manager's and consumer's shared driver for the arbiter. `Inputs` is filled in the order the
// mode manager fills it, and the two heartbeat inputs are produced here so that a scenario can model
// a consumer that reads every cycle, one that has stopped, and a manager with no publish window.
struct Rig {
	State state{};
	Inputs in{};
	uint64_t now_us{kStartUs};
	uint64_t last_pub_us{kStartUs};
	uint64_t beat_us{0};
	uint32_t cycle{0};
	Verdict last{};

	// A consumer publishing `landing_gear_wheel` every cycle, and the arbiter's own content reaching
	// `fixed_wing_runway_control` every cycle. Both are the healthy case.
	bool beat{true};
	bool stall_pub{false};

	// The ledger cross-check accumulated over the scenario. Violations are printed as they are found,
	// so a failure names the cycle rather than only the count.
	//
	// The allocation count is read immediately before each evaluation rather than carried across
	// scenarios: the ledger is one per process, so a scenario that builds a second `Rig` over a
	// ledger which already minted a token would otherwise read its own step against a baseline of
	// zero. What is asserted is the delta one evaluation caused, which is the claim the arbiter makes.
	bool invariants_ok{true};
	uint32_t allocations_before_step{0};

	Rig()
	{
		in.enabled = true;
		in.armed = true;
		in.auto_enabled = true;
		in.session_valid = true;
		in.session_matches = true;
		in.session_key = kSessionA;
		in.landed = true;
		in.evidence_received = true;
		in.evidence_fresh = true;
		in.evidence_valid = true;
		in.evidence_session_matches = true;
		in.evidence_heading_rad_ned = 0.1f;
		in.speed_valid = true;
		in.ground_speed_m_s = 8.f;
		in.phase5_registry = &registry();
	}

	void note(const char *what)
	{
		std::fprintf(stdout, "VIOLATION cycle=%u %s\n", cycle, what);
		invariants_ok = false;
	}

	// Four invariants, each one a way the arbiter could claim something the ledger does not hold.
	void observe()
	{
		Phase5WheelConsumerRegistry &r = registry();

		if (last.frame_purpose != runwaytakeoff::PURPOSE_LEGACY) {
			if (last.ownership_token == 0) {
				note("a purpose was claimed with no token");
			}

			if (last.ownership_token != r.binding().owner_token) {
				note("the stamped token is not the ledger's token");
			}
		}

		// The ledger mints a token if and only if the cycle says it allocated one. Both directions
		// matter: an arbiter that reported an allocation it did not make would be describing an
		// ownership nothing holds, and one that minted a token without reporting it would leave a
		// reservation the consumer is never told about.
		const uint32_t expected_allocations = allocations_before_step + (last.ownership_allocated ? 1u : 0u);

		if (r.allocations() != expected_allocations) {
			note("the allocation count did not move with the reported allocation");
		}

		if (last.ownership_allocated) {
			if (last.ownership_token != r.binding().owner_token) {
				note("the allocated token is not the ledger's token");
			}

			if (last.frame_purpose != runwaytakeoff::PURPOSE_PHASE5_VISION) {
				note("a new owner was allocated on a frame that is not a vision frame");
			}
		}

		if (last.ownership_refused) {
			if (last.frame_purpose != runwaytakeoff::PURPOSE_LEGACY) {
				note("a refused cycle still claimed a purpose");
			}

			if (last.ownership_refusal == runwaytakeoff::REGISTRY_OK) {
				note("a refusal carried no refusal code");
			}
		}
	}

	const Verdict &step()
	{
		allocations_before_step = registry().allocations();

		if (beat) {
			beat_us = now_us;
		}

		if (!stall_pub) {
			last_pub_us = now_us;
		}

		in.wheel_consumer_heartbeat_us = beat_us;
		in.last_wheel_publish_us = last_pub_us;

		last = Phase5Rollout::evaluate(in, now_us, state);
		observe();

		now_us += kCycleUs;
		cycle++;

		return last;
	}

	const Verdict &run(int cycles)
	{
		for (int i = 0; i < cycles; ++i) {
			step();
		}

		return last;
	}
};

// =================================================================================================
// 1. The first frame after the reservation
// =================================================================================================
//
// The reservation is made before the first VISION publish, and the very next consumption is the frame
// it exists for. A protocol that required the ledger to be empty in order to consume would refuse
// this frame and never reach ACTIVE, so this scenario is the one that proves the two gates separate.
void scenarioFirstFrameAfterReservation()
{
	registry().settleProcessIdentity(kBootNonce);
	const uint32_t instance = registerConsumer(kStartUs);
	checkInteger("first_frame_consumer_instance_is_the_first", instance, 1);

	Rig rig{};
	const Verdict &first = rig.step();

	check("first_frame_claims_a_vision_purpose",
	      first.frame_purpose == runwaytakeoff::PURPOSE_PHASE5_VISION);
	check("first_frame_allocates_the_owner", first.ownership_allocated);
	check("first_frame_is_not_a_refusal", !first.ownership_refused);
	checkInteger("first_frame_token_is_the_first_token", static_cast<long long>(first.ownership_token), 1);
	checkObligation("first_frame_leaves_the_reservation_possibly_owned", registry().obligation(),
			runwaytakeoff::OBLIGATION_POSSIBLY_OWNED);
	checkInteger("first_frame_allocated_once", registry().allocations(), 1);
	checkInteger("first_frame_token_is_attributed_to_the_live_instance",
		     static_cast<long long>(registry().binding().consumer_instance), instance);

	// The consumer applies the reserved heading. This is the transition the reservation was for.
	checkRefusal("reserved_heading_is_consumed", registry().consumeVision(first.ownership_token, rig.now_us),
		     runwaytakeoff::REGISTRY_OK);
	checkObligation("consumption_moves_the_obligation_to_active", registry().obligation(),
			runwaytakeoff::OBLIGATION_ACTIVE);

	check("ledger_invariants_hold", rig.invariants_ok);
}

// =================================================================================================
// 2. A stream of updates under one token is one ownership
// =================================================================================================
void scenarioSameTokenUpdateIsOneOwnership()
{
	registry().settleProcessIdentity(kBootNonce);
	registerConsumer(kStartUs);

	Rig rig{};
	const uint64_t token = rig.step().ownership_token;
	checkRefusal("same_token_first_consume", registry().consumeVision(token, rig.now_us),
		     runwaytakeoff::REGISTRY_OK);

	// Further frames of the same ownership: the token must not move, a new owner must not be
	// allocated, and the obligation must stay active.
	const Verdict &later = rig.run(5);
	checkInteger("same_token_update_keeps_the_token", static_cast<long long>(later.ownership_token),
		     static_cast<long long>(token));
	check("same_token_update_is_not_an_allocation", !later.ownership_allocated);
	check("same_token_update_is_not_a_refusal", !later.ownership_refused);
	checkInteger("same_token_update_allocates_nothing", registry().allocations(), 1);
	checkObligation("same_token_update_stays_active", registry().obligation(),
			runwaytakeoff::OBLIGATION_ACTIVE);
	checkRefusal("same_token_update_is_consumable_again", registry().consumeVision(token, rig.now_us),
		     runwaytakeoff::REGISTRY_OK);
	checkObligation("repeated_consumption_is_still_one_ownership", registry().obligation(),
			runwaytakeoff::OBLIGATION_ACTIVE);
	checkInteger("repeated_consumption_allocates_nothing", registry().allocations(), 1);
	checkInteger("repeated_consumption_is_not_a_second_reservation",
		     static_cast<long long>(registry().binding().owner_token), static_cast<long long>(token));

	check("ledger_invariants_hold", rig.invariants_ok);
}

// =================================================================================================
// 3. A foreign token and a closed token are both refused
// =================================================================================================
void scenarioForeignAndClosedTokensRefused()
{
	registry().settleProcessIdentity(kBootNonce);
	registerConsumer(kStartUs);

	Rig rig{};
	const uint64_t token = rig.step().ownership_token;

	checkRefusal("foreign_token_is_refused", registry().consumeVision(token + 1, rig.now_us),
		     runwaytakeoff::REGISTRY_REFUSED_TOKEN_MISMATCH);
	checkRefusal("zero_token_is_refused", registry().consumeVision(0, rig.now_us),
		     runwaytakeoff::REGISTRY_REFUSED_NO_OBLIGATION);
	checkObligation("refusals_do_not_move_the_obligation", registry().obligation(),
			runwaytakeoff::OBLIGATION_POSSIBLY_OWNED);

	checkRefusal("reserved_token_is_consumed", registry().consumeVision(token, rig.now_us),
		     runwaytakeoff::REGISTRY_OK);

	const CleanupReceipt receipt = registry().completeCleanup(token, runwaytakeoff::CLEANUP_COMPLETED);
	checkInteger("cleanup_receipt_names_the_reserved_token",
		     static_cast<long long>(receipt.owner_token), static_cast<long long>(token));
	checkInteger("cleanup_receipt_is_completed", receipt.result, runwaytakeoff::CLEANUP_COMPLETED);

	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	check("cleanup_receipt_closes_the_obligation", registry().recordReceipt(receipt, rig.now_us, refusal));
	checkRefusal("cleanup_receipt_is_accepted", refusal, runwaytakeoff::REGISTRY_OK);
	checkObligation("closure_is_a_terminal_state", registry().obligation(),
			runwaytakeoff::OBLIGATION_CLOSED_ACK);

	checkRefusal("closed_token_is_refused", registry().consumeVision(token, rig.now_us),
		     runwaytakeoff::REGISTRY_REFUSED_TOKEN_CLOSED);
	checkInteger("a_closed_obligation_produces_no_second_receipt",
		     registry().completeCleanup(token, runwaytakeoff::CLEANUP_COMPLETED).result,
		     runwaytakeoff::CLEANUP_NONE);

	check("ledger_invariants_hold", rig.invariants_ok);
}

// =================================================================================================
// 4. A new owner is refused over an open obligation while the reserved heading keeps working
// =================================================================================================
//
// The R5 crux, asserted as a pair on one ledger state: that state refuses a *new* owner and accepts a
// consumption of the *existing* reservation. Either half alone would be satisfied by a protocol that
// had folded the two gates into one.
void scenarioAllocationRefusedButUpdateAccepted()
{
	registry().settleProcessIdentity(kBootNonce);
	registerConsumer(kStartUs);

	Rig rig{};
	const uint64_t reserved = rig.step().ownership_token;
	checkRefusal("reserved_heading_is_consumed", registry().consumeVision(reserved, rig.now_us),
		     runwaytakeoff::REGISTRY_OK);

	const uint64_t now = rig.now_us;
	OwnershipBinding binding{};
	bool allocated = true;

	// A reservation is re-affirmed on every later frame of the same ownership. Re-affirming is
	// therefore the ordinary arrival path, and it is neither an allocation nor a new token.
	checkRefusal("the_same_caller_reaffirms_its_reservation",
		     registry().reserveVision(kArbiterOwner, kSessionA, now, binding, allocated),
		     runwaytakeoff::REGISTRY_OK);
	check("reaffirmation_is_not_an_allocation", !allocated);
	checkInteger("reaffirmation_keeps_the_token", static_cast<long long>(binding.owner_token),
		     static_cast<long long>(reserved));

	// A caller that cannot name the session it is acting for has no standing here, and the refusal
	// lands before the re-affirmation test -- so this is the same caller being turned away, not a
	// stranger. It is the second lock on the door the arbiter already walks through: the arbiter
	// reaches this call only on a session its own record attests.
	checkRefusal("a_sessionless_caller_is_refused",
		     registry().reserveVision(kArbiterOwner, 0, now, binding, allocated),
		     runwaytakeoff::REGISTRY_REFUSED_PURPOSE);
	checkInteger("the_sessionless_refusal_allocated_nothing", registry().allocations(), 1);

	// A different owner over the same open obligation: this is the new-ownership question, and the
	// answer is no, because a token allocated over a heading never proven cleared would make the
	// reserved one unclosable.
	checkRefusal("a_different_owner_is_refused_over_the_open_obligation",
		     registry().reserveVision(static_cast<uint8_t>(Phase5Rollout::OWNER_NEUTRAL_RESET), kSessionA,
					      now, binding, allocated),
		     runwaytakeoff::REGISTRY_REFUSED_OBLIGATION_OPEN);

	// A different session over the same open obligation: refused for the same reason, since another
	// flight has no standing to publish over this one's residue.
	checkRefusal("another_session_is_refused_over_the_open_obligation",
		     registry().reserveVision(kArbiterOwner, kSessionB, now, binding, allocated),
		     runwaytakeoff::REGISTRY_REFUSED_OBLIGATION_OPEN);

	// And the reserved heading itself is still consumable while all of that is true. This is the half
	// a single folded gate would have broken.
	checkRefusal("the_reserved_heading_is_still_consumable", registry().consumeVision(reserved, rig.now_us),
		     runwaytakeoff::REGISTRY_OK);
	checkInteger("the_ledger_minted_no_second_token", registry().allocations(), 1);
	checkObligation("the_obligation_is_unchanged_by_the_refusals", registry().obligation(),
			runwaytakeoff::OBLIGATION_ACTIVE);

	// The arbiter's own next cycle keeps the same token and is neither an allocation nor a refusal.
	const Verdict &next = rig.run(3);
	checkInteger("arbiter_keeps_the_token_under_an_open_obligation",
		     static_cast<long long>(next.ownership_token), static_cast<long long>(reserved));
	check("arbiter_does_not_reallocate", !next.ownership_allocated);
	check("arbiter_is_not_refused", !next.ownership_refused);
	checkInteger("arbiter_still_names_the_vision_purpose", next.frame_purpose,
		     runwaytakeoff::PURPOSE_PHASE5_VISION);

	check("ledger_invariants_hold", rig.invariants_ok);
}

// =================================================================================================
// 5. The receipt closes the obligation, and reporting it again changes nothing
// =================================================================================================
void scenarioReceiptClosesAndRepeats()
{
	registry().settleProcessIdentity(kBootNonce);
	registerConsumer(kStartUs);

	Rig rig{};
	const uint64_t token = rig.step().ownership_token;
	registry().consumeVision(token, rig.now_us);

	const CleanupReceipt receipt = registry().completeCleanup(token, runwaytakeoff::CLEANUP_COMPLETED);
	checkInteger("receipt_names_this_process", static_cast<long long>(receipt.process_id),
		     static_cast<long long>(registry().processId()));
	checkInteger("receipt_names_this_instance", receipt.consumer_instance, registry().consumerInstance());
	checkInteger("receipt_names_the_reserved_owner", receipt.owner, kArbiterOwner);

	// The manager reads the registration around the receipt. A pair taken with no ledger change
	// between them has to compare equal -- that is what "the instance it matched against did not
	// change underneath it" means -- and a pair taken across a change has to compare unequal, so that
	// a reader which read while the ledger moved is told to read again rather than to trust a half.
	const RegistrationSnapshot quiet_a = registry().snapshot();
	const RegistrationSnapshot quiet_b = registry().snapshot();
	check("an_unchanged_registration_reads_back_the_same",
	      runwaytakeoff::registrationUnchanged(quiet_a, quiet_b));

	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	check("receipt_closes_the_obligation", registry().recordReceipt(receipt, rig.now_us, refusal));

	const RegistrationSnapshot after = registry().snapshot();
	check("a_ledger_write_moves_the_registration_sequence", after.sequence != quiet_b.sequence);
	check("a_pair_across_a_write_is_not_reported_as_unchanged",
	      !runwaytakeoff::registrationUnchanged(quiet_b, after));
	checkInteger("receipt_attempts_counted", registry().receiptAttempts(), 1);
	checkInteger("receipts_accepted_counted", registry().receiptsAccepted(), 1);
	checkInteger("completed_cleanups_counted", registry().cleanupsCompleted(), 1);
	checkObligation("obligation_closed_by_acknowledgement", registry().obligation(),
			runwaytakeoff::OBLIGATION_CLOSED_ACK);

	// The consumer keeps reporting for as long as it believes it still holds the wheel. A repeat of
	// the same receipt is idempotent: the same success, and nothing changes.
	check("repeated_receipt_reports_success", registry().recordReceipt(receipt, rig.now_us, refusal));
	checkRefusal("repeated_receipt_is_accepted", refusal, runwaytakeoff::REGISTRY_OK);
	checkInteger("repeated_receipt_is_not_counted_twice", registry().receiptsAccepted(), 1);
	checkInteger("repeated_receipt_does_not_recount_the_cleanup", registry().cleanupsCompleted(), 1);
	checkObligation("repeated_receipt_does_not_reopen", registry().obligation(),
			runwaytakeoff::OBLIGATION_CLOSED_ACK);
	checkInteger("repeated_receipt_keeps_the_binding",
		     static_cast<long long>(registry().binding().owner_token), static_cast<long long>(token));

	check("ledger_invariants_hold", rig.invariants_ok);
}

// =================================================================================================
// 6. An old receipt cannot close a new obligation
// =================================================================================================
void scenarioOldReceiptCannotCloseNewObligation()
{
	registry().settleProcessIdentity(kBootNonce);
	registerConsumer(kStartUs);

	const uint64_t now = kStartUs;
	OwnershipBinding binding{};
	bool allocated = false;

	checkRefusal("first_ownership_reserved",
		     registry().reserveVision(kArbiterOwner, kSessionA, now, binding, allocated),
		     runwaytakeoff::REGISTRY_OK);
	const uint64_t first_token = binding.owner_token;
	check("first_ownership_was_allocated", allocated);
	registry().consumeVision(first_token, now);
	const CleanupReceipt first_receipt =
		registry().completeCleanup(first_token, runwaytakeoff::CLEANUP_COMPLETED);

	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	check("first_ownership_closed", registry().recordReceipt(first_receipt, now, refusal));

	// A closure is terminal, so the next ownership may be granted. Its token is a new one, and that
	// monotonicity is the whole reason an old report cannot be attributed to it.
	checkRefusal("second_ownership_reserved_after_the_closure",
		     registry().reserveVision(kArbiterOwner, kSessionA, now, binding, allocated),
		     runwaytakeoff::REGISTRY_OK);
	check("second_ownership_was_allocated", allocated);
	const uint64_t second_token = binding.owner_token;
	checkInteger("the_token_sequence_is_monotonic", static_cast<long long>(second_token),
		     static_cast<long long>(first_token + 1));
	checkInteger("two_allocations_recorded", registry().allocations(), 2);

	// The old receipt, arriving while a different obligation is open, is refused and changes nothing.
	check("the_old_receipt_does_not_close_the_new_obligation",
	      !registry().recordReceipt(first_receipt, now, refusal));
	checkRefusal("the_old_receipt_is_refused_on_its_token", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_TOKEN_MISMATCH);
	checkObligation("the_new_obligation_is_still_open", registry().obligation(),
			runwaytakeoff::OBLIGATION_POSSIBLY_OWNED);
	checkRefusal("the_old_token_is_no_longer_consumable", registry().consumeVision(first_token, now),
		     runwaytakeoff::REGISTRY_REFUSED_TOKEN_MISMATCH);
	checkRefusal("the_new_token_is_consumable", registry().consumeVision(second_token, now),
		     runwaytakeoff::REGISTRY_OK);
}

// =================================================================================================
// 7. A receipt that names another object or another process is refused on its face
// =================================================================================================
void scenarioForeignReceiptRefused()
{
	registry().settleProcessIdentity(kBootNonce);
	const uint32_t instance = registerConsumer(kStartUs);

	Rig rig{};
	const uint64_t token = rig.step().ownership_token;
	registry().consumeVision(token, rig.now_us);

	const CleanupReceipt genuine = registry().completeCleanup(token, runwaytakeoff::CLEANUP_COMPLETED);
	uint8_t refusal = runwaytakeoff::REGISTRY_OK;

	// Each forgery below is refused for the field it corrupts, and none of them closes the obligation.
	CleanupReceipt forged = genuine;
	forged.process_id = registry().processId() + 1;
	check("another_process_is_refused", !registry().recordReceipt(forged, rig.now_us, refusal));
	checkRefusal("another_process_is_named_as_such", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_PROCESS_MISMATCH);

	forged = genuine;
	forged.owner_token = token + 1;
	check("another_token_is_refused", !registry().recordReceipt(forged, rig.now_us, refusal));
	checkRefusal("another_token_is_named_as_such", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_TOKEN_MISMATCH);

	forged = genuine;
	forged.owner = static_cast<uint8_t>(Phase5Rollout::OWNER_NEUTRAL_RESET);
	check("another_owner_is_refused", !registry().recordReceipt(forged, rig.now_us, refusal));
	checkRefusal("another_owner_is_named_as_a_token_mismatch", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_TOKEN_MISMATCH);

	forged = genuine;
	forged.consumer_instance = instance + 1;
	check("another_instance_is_refused", !registry().recordReceipt(forged, rig.now_us, refusal));
	checkRefusal("another_instance_is_named_as_stale", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_STALE_INSTANCE);

	// A report that is not a receipt at all: `completeCleanup` never produces one of these, so seeing
	// it means it was assembled by something other than the path that hands receipts out.
	forged = genuine;
	forged.result = runwaytakeoff::CLEANUP_NONE;
	check("a_non_receipt_is_refused", !registry().recordReceipt(forged, rig.now_us, refusal));
	checkRefusal("a_non_receipt_is_named_as_a_token_mismatch", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_TOKEN_MISMATCH);

	forged = genuine;
	forged.owner_token = 0;
	check("a_tokenless_receipt_is_refused", !registry().recordReceipt(forged, rig.now_us, refusal));

	// A report that carries a result the path never produces. The enum has three members: one is
	// caught above as a non-receipt and the other two close an obligation, so a value outside it can
	// only have been written by something that is not this facility. It is refused for claiming a
	// purpose the ledger does not recognise rather than being read as the nearest member.
	forged = genuine;
	forged.result = static_cast<runwaytakeoff::CleanupResult>(3);
	check("an_impossible_result_is_refused", !registry().recordReceipt(forged, rig.now_us, refusal));
	checkRefusal("an_impossible_result_is_named_as_a_purpose_refusal", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_PURPOSE);

	checkObligation("no_forgery_closed_the_obligation", registry().obligation(),
			runwaytakeoff::OBLIGATION_ACTIVE);
	checkInteger("no_forgery_was_accepted", registry().receiptsAccepted(), 0);

	check("the_genuine_receipt_still_closes", registry().recordReceipt(genuine, rig.now_us, refusal));
	checkInteger("the_genuine_receipt_is_the_one_accepted", registry().receiptsAccepted(), 1);
	checkObligation("the_obligation_closed_on_the_genuine_receipt", registry().obligation(),
			runwaytakeoff::OBLIGATION_CLOSED_ACK);
}

// =================================================================================================
// 8. After a rebuild the old receipt is refused and only a rebuild proof closes it (R1)
// =================================================================================================
void scenarioOldReceiptRefusedAfterRebuild()
{
	registry().settleProcessIdentity(kBootNonce);
	const uint32_t old_instance = registerConsumer(kStartUs);

	Rig rig{};
	const uint64_t token = rig.step().ownership_token;
	registry().consumeVision(token, rig.now_us);

	// The receipt the old instance produced, captured before it went away. This is the report a
	// latest-value topic can still be carrying when the manager next reads it.
	const CleanupReceipt old_receipt =
		registry().completeCleanup(token, runwaytakeoff::CLEANUP_COMPLETED);
	checkInteger("old_receipt_belongs_to_the_old_instance", old_receipt.consumer_instance, old_instance);

	registry().retireConsumer(rig.now_us);
	const uint32_t new_instance = registry().beginConsumer(rig.now_us);
	checkInteger("rebuild_takes_the_next_instance", new_instance, old_instance + 1);
	checkInteger("rebuild_is_not_grantable_until_it_initialises", registry().registration(),
		     runwaytakeoff::CONSUMER_INITIALISING);

	uint8_t refusal = runwaytakeoff::REGISTRY_OK;

	// Read first, initialise second -- the manager running early. There is no proof yet, so nothing
	// closes and the obligation is untouched.
	check("a_proof_before_initialisation_closes_nothing",
	      !registry().offerRebuildProof(rig.now_us, refusal));
	checkRefusal("a_premature_proof_is_refused_as_no_obligation", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_NO_OBLIGATION);
	checkObligation("the_obligation_survives_the_premature_proof", registry().obligation(),
			runwaytakeoff::OBLIGATION_ACTIVE);

	check("the_rebuilt_consumer_initialises_grantable", registry().consumerInitialised(rig.now_us));
	checkInteger("the_rebuild_proof_names_the_old_instance",
		     static_cast<long long>(registry().rebuildProofOldInstance()),
		     static_cast<long long>(old_instance));
	checkInteger("the_rebuild_proof_names_the_new_instance",
		     static_cast<long long>(registry().rebuildProofNewInstance()),
		     static_cast<long long>(new_instance));
	checkInteger("the_rebuild_proof_names_the_old_token",
		     static_cast<long long>(registry().rebuildProofToken()), static_cast<long long>(token));

	// The old receipt cannot close the obligation, however well it matches the token it was minted
	// for: the instance it names is not the live one, and the rebuild sequence has moved.
	check("the_old_receipt_is_refused_after_the_rebuild",
	      !registry().recordReceipt(old_receipt, rig.now_us, refusal));
	checkRefusal("the_old_receipt_is_refused_as_stale", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_STALE_INSTANCE);
	checkObligation("the_old_receipt_did_not_close", registry().obligation(),
			runwaytakeoff::OBLIGATION_ACTIVE);

	// Nor may a receipt relabelled with the new instance pass itself off as the old one's word: the
	// rebuild sequence the reservation was made under has moved, and that is checked as well.
	CleanupReceipt relabelled = old_receipt;
	relabelled.consumer_instance = new_instance;
	check("a_relabelled_receipt_is_refused", !registry().recordReceipt(relabelled, rig.now_us, refusal));
	checkRefusal("a_relabelled_receipt_is_refused_as_stale", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_STALE_INSTANCE);
	checkObligation("a_relabelled_receipt_did_not_close", registry().obligation(),
			runwaytakeoff::OBLIGATION_ACTIVE);

	// The rebuild proof closes it, and it is a *different* terminal state from an acknowledgement.
	check("the_rebuild_proof_closes_the_obligation",
	      registry().offerRebuildProof(rig.now_us, refusal));
	checkRefusal("the_rebuild_proof_is_accepted", refusal, runwaytakeoff::REGISTRY_OK);
	checkObligation("closure_is_by_rebuild", registry().obligation(),
			runwaytakeoff::OBLIGATION_CLOSED_BY_REBUILD);

	// The binding is kept and it still names the old instance: the new object cleared the residue, it
	// did not inherit the ownership, and re-binding the token to it would let a heading reserved for
	// one object be reported closed by another.
	checkInteger("the_token_is_not_rebound_to_the_new_instance",
		     static_cast<long long>(registry().binding().consumer_instance),
		     static_cast<long long>(old_instance));
	checkInteger("the_binding_keeps_the_reserved_token",
		     static_cast<long long>(registry().binding().owner_token), static_cast<long long>(token));
	checkInteger("the_proof_is_released_by_its_own_closure", registry().retiredCount(), 0);
	checkInteger("the_new_instance_is_the_live_one", registry().consumerInstance(), new_instance);

	check("ledger_invariants_hold", rig.invariants_ok);
}

// =================================================================================================
// 9. The consumer cleans up on its own initiative and the manager matches it afterwards
// =================================================================================================
void scenarioConsumerSelfCleanFirst()
{
	registry().settleProcessIdentity(kBootNonce);
	registerConsumer(kStartUs);

	Rig rig{};
	const uint64_t token = rig.step().ownership_token;
	registry().consumeVision(token, rig.now_us);

	// The obligation is owed -- the arbiter has published a cleanup -- and the consumer reaches its
	// own decision before the manager reads anything. It may only clean the token it was reserved,
	// which is what makes the manager's later match possible at all.
	registry().markOwed(rig.now_us);
	checkObligation("the_obligation_is_owed", registry().obligation(), runwaytakeoff::OBLIGATION_OWED);

	const CleanupReceipt self_clean =
		registry().completeCleanup(token, runwaytakeoff::CLEANUP_COMPLETED);
	checkInteger("a_self_cleaned_receipt_names_the_reserved_token",
		     static_cast<long long>(self_clean.owner_token), static_cast<long long>(token));

	// The manager, running late, matches on the same token idempotently. Nothing predicts a future
	// token and nothing re-interprets an old receipt: it is the reservation's own token.
	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	check("the_late_manager_matches_the_self_clean",
	      registry().recordReceipt(self_clean, rig.now_us, refusal));
	checkRefusal("the_late_match_is_accepted", refusal, runwaytakeoff::REGISTRY_OK);
	checkObligation("a_self_clean_closes_the_same_way", registry().obligation(),
			runwaytakeoff::OBLIGATION_CLOSED_ACK);

	// A consumer that was reserved for but never consumed the heading reports that it had nothing to
	// clear, and that closes the obligation too -- otherwise a heading never taken would hang the
	// ledger forever.
	const uint64_t now = rig.now_us;
	OwnershipBinding binding{};
	bool allocated = false;
	checkRefusal("a_second_ownership_reserved",
		     registry().reserveVision(kArbiterOwner, kSessionA, now, binding, allocated),
		     runwaytakeoff::REGISTRY_OK);
	const CleanupReceipt not_owed =
		registry().completeCleanup(binding.owner_token, runwaytakeoff::CLEANUP_NOT_OWED);
	checkInteger("nothing_owed_is_still_a_receipt", not_owed.result, runwaytakeoff::CLEANUP_NOT_OWED);
	check("nothing_owed_closes_the_obligation", registry().recordReceipt(not_owed, now, refusal));
	checkInteger("nothing_owed_is_not_counted_as_a_completed_cleanup",
		     registry().cleanupsCompleted(), 1);

	check("ledger_invariants_hold", rig.invariants_ok);
}

// =================================================================================================
// 10. A delayed consumer, cleanup frames it never reads, and a window the arbiter never gets
// =================================================================================================
void scenarioManagerDelayAndDroppedCleanupFrames()
{
	registry().settleProcessIdentity(kBootNonce);
	registerConsumer(kStartUs);

	Rig rig{};
	const uint64_t token = rig.step().ownership_token;
	registry().consumeVision(token, rig.now_us);
	checkObligation("the_heading_was_taken", registry().obligation(), runwaytakeoff::OBLIGATION_ACTIVE);

	// The evidence is lost. The cleanup frame the arbiter publishes names the reservation's own
	// token, which is the token the consumer may clear under and the manager may match on.
	rig.in.evidence_fresh = false;
	const Verdict &release = rig.step();
	checkInteger("the_release_names_the_cleanup_purpose", release.frame_purpose,
		     runwaytakeoff::PURPOSE_PHASE5_CLEANUP);
	checkInteger("the_release_names_the_reserved_token",
		     static_cast<long long>(release.ownership_token), static_cast<long long>(token));
	check("the_release_issues_one_logical_reset", release.neutral_reset_issued);

	// The consumer has stopped reading, so none of the frames is consumed. The hold stands, the
	// frames are counted against the bounded allowance, and the ledger does not move at all: a frame
	// nobody read is not a consumption.
	const uint64_t ledger_change_after_release = registry().lastChangeUs();
	rig.beat = false;
	rig.run(30);
	checkObligation("unread_frames_leave_the_obligation_owed", registry().obligation(),
			runwaytakeoff::OBLIGATION_OWED);
	checkInteger("unread_frames_do_not_move_the_token",
		     static_cast<long long>(registry().binding().owner_token), static_cast<long long>(token));
	checkInteger("unread_frames_allocate_nothing", registry().allocations(), 1);
	checkInteger("a_missed_read_does_not_touch_the_ledger",
		     static_cast<long long>(registry().lastChangeUs()),
		     static_cast<long long>(ledger_change_after_release));
	check("the_hold_is_still_running", rig.last.reset_pending);
	check("the_cache_is_still_unconfirmed", rig.last.cache_unconfirmed);
	check("the_frames_are_counted_against_the_allowance",
	      rig.last.neutral_frames_sent > 0 && rig.last.neutral_frames_sent <
	      Phase5Rollout::kMaxNeutralFrames);

	// Now another publisher is carrying its own wheel frame -- the takeoff controller's, not the
	// arbiter's -- so this cycle has no window and the cleanup is not delivered at all. That is the
	// overwrite case: the frame the arbiter would have published is someone else's, and a frame that
	// was overwritten is no more a consumption than one nobody read. The allowance is spent either
	// way, so a mode that keeps publishing its own frame cannot buy the arbiter more attempts.
	// The count is read from the arbiter's own state rather than from the verdict, because the hold
	// branch reports `neutral_frames_sent` before it counts the cycle's frame: a one-cycle lag that
	// the differential suite pins as pre-existing behaviour on the shared fields, and which would
	// therefore be a defect to "fix" here.
	const uint32_t frames_before = rig.state.reset_frames;
	rig.in.publisher = Phase5Rollout::PUBLISHER_TAKEOFF;
	rig.run(10);
	check("an_overwritten_cleanup_is_reported_as_suspended", rig.last.cleanup_suspended);
	checkInteger("an_overwritten_cleanup_sends_nothing", rig.state.reset_frames, frames_before);
	checkInteger("an_overwritten_cleanup_reports_its_uncounted_frames",
		     rig.last.neutral_frames_sent, frames_before);
	checkInteger("an_overwritten_cleanup_moves_no_token",
		     static_cast<long long>(registry().binding().owner_token), static_cast<long long>(token));
	checkObligation("an_overwritten_cleanup_leaves_the_obligation_owed", registry().obligation(),
			runwaytakeoff::OBLIGATION_OWED);

	// The consumer comes back on a window the arbiter actually has, and the hold ends on its reads.
	// The obligation is still the same one and the receipt is still the reservation's token.
	rig.in.publisher = Phase5Rollout::PUBLISHER_NONE;
	rig.beat = true;
	rig.run(10);
	check("the_hold_ends_on_the_consumers_reads", !rig.last.reset_pending);

	const CleanupReceipt late = registry().completeCleanup(token, runwaytakeoff::CLEANUP_COMPLETED);
	checkInteger("a_delayed_consumer_still_receipts_the_reserved_token",
		     static_cast<long long>(late.owner_token), static_cast<long long>(token));

	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	check("the_delayed_receipt_closes_the_obligation",
	      registry().recordReceipt(late, rig.now_us, refusal));
	checkObligation("the_delayed_closure_is_terminal", registry().obligation(),
			runwaytakeoff::OBLIGATION_CLOSED_ACK);
	checkInteger("the_delay_allocated_nothing_extra", registry().allocations(), 1);

	// Fresh evidence after the closure allocates the next ownership on its first cycle: the token
	// increments only on a new ownership, never on a repeat, and every later frame of that ownership
	// re-affirms it rather than allocating again.
	rig.in.evidence_fresh = true;
	const Verdict &reacquired = rig.step();
	check("reacquisition_allocates_a_new_owner", reacquired.ownership_allocated);
	checkInteger("the_next_ownership_takes_the_next_token",
		     static_cast<long long>(reacquired.ownership_token), static_cast<long long>(token + 1));
	const Verdict &held = rig.run(2);
	check("the_reacquired_ownership_is_not_reallocated", !held.ownership_allocated);
	checkInteger("the_reacquired_token_does_not_move",
		     static_cast<long long>(held.ownership_token), static_cast<long long>(token + 1));

	check("ledger_invariants_hold", rig.invariants_ok);
}

// =================================================================================================
// 11. A cleanup nobody reads reaches the send cap, latches, and refuses a new owner
// =================================================================================================
void scenarioSendCapLatchesAndRefusesNewOwner()
{
	registry().settleProcessIdentity(kBootNonce);
	registerConsumer(kStartUs);

	Rig rig{};
	const uint64_t token = rig.step().ownership_token;
	registry().consumeVision(token, rig.now_us);

	// The heading is in the wheel and the consumer is gone. The arbiter spends its whole allowance
	// failing to establish that the cache is gone.
	rig.in.evidence_fresh = false;
	rig.beat = false;
	rig.run(150);

	check("the_send_cap_latches_a_cleanup_fault", rig.last.cleanup_fault);
	checkInteger("the_cap_was_spent_exactly_once",
		     static_cast<long long>(rig.last.neutral_frames_sent),
		     static_cast<long long>(Phase5Rollout::kMaxNeutralFrames));
	checkInteger("the_arbiter_names_the_unconfirmed_cache", rig.last.reason,
		     Phase5Rollout::REASON_CACHE_UNCONFIRMED);
	checkInteger("the_arbiter_hands_the_wheel_back_to_native", rig.last.owner,
		     Phase5Rollout::OWNER_NATIVE);
	check("the_faulted_verdict_publishes_no_heading", std::isnan(rig.last.wheel_heading_rad));
	check("the_faulted_verdict_is_not_reported_as_suspended", !rig.last.cleanup_suspended);
	check("the_fault_is_visible_on_the_verdict", rig.last.registry_fault);
	checkInteger("the_ledger_is_reported_as_faulted", rig.last.registry_obligation,
		     runwaytakeoff::OBLIGATION_FAULT);
	check("the_fault_is_latched_in_the_facility", registry().faulted());
	checkInteger("the_fault_names_what_it_blocks", registry().faultReason(),
		     runwaytakeoff::REGISTRY_REFUSED_OBLIGATION_OPEN);

	// With the facility latched, no new owner may be granted, nothing may be consumed, and no receipt
	// may close it. This is the bounded-failure consequence the plan requires: reaching the cap
	// without a reliable closure forbids a new Phase 5 owner rather than starting another attempt.
	OwnershipBinding binding{};
	bool allocated = false;
	checkRefusal("a_latched_facility_refuses_a_new_owner",
		     registry().reserveVision(kArbiterOwner, kSessionA, rig.now_us, binding, allocated),
		     runwaytakeoff::REGISTRY_REFUSED_FAULT_LATCHED);
	check("a_latched_facility_allocates_nothing", !allocated);
	checkRefusal("a_latched_facility_refuses_a_consumption",
		     registry().consumeVision(token, rig.now_us),
		     runwaytakeoff::REGISTRY_REFUSED_FAULT_LATCHED);
	checkInteger("a_latched_facility_produces_no_receipt",
		     registry().completeCleanup(token, runwaytakeoff::CLEANUP_COMPLETED).result,
		     runwaytakeoff::CLEANUP_NONE);

	CleanupReceipt stale{};
	stale.owner_token = token;
	stale.process_id = registry().processId();
	stale.consumer_instance = registry().consumerInstance();
	stale.owner = kArbiterOwner;
	stale.result = runwaytakeoff::CLEANUP_COMPLETED;
	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	check("a_latched_facility_refuses_a_receipt",
	      !registry().recordReceipt(stale, rig.now_us, refusal));
	checkRefusal("a_latched_facility_names_the_latch", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_FAULT_LATCHED);
	checkObligation("a_latched_facility_stays_faulted", registry().obligation(),
			runwaytakeoff::OBLIGATION_FAULT);
	checkInteger("the_latched_ledger_minted_no_token", registry().allocations(), 1);
}

// =================================================================================================
// 12. The rebuild proof closes in both orders, manager-first and consumer-first
// =================================================================================================
void scenarioRebuildProofBothOrders()
{
	registry().settleProcessIdentity(kBootNonce);
	registerConsumer(kStartUs);

	Rig rig{};
	uint8_t refusal = runwaytakeoff::REGISTRY_OK;

	// --- order A: the manager reads first, the new consumer initialises second -------------------
	const uint64_t token = rig.step().ownership_token;
	registry().consumeVision(token, rig.now_us);
	registry().retireConsumer(rig.now_us);
	const uint32_t rebuilt = registry().beginConsumer(rig.now_us);
	check("a_proof_before_initialisation_closes_nothing",
	      !registry().offerRebuildProof(rig.now_us, refusal));
	checkObligation("the_obligation_survives_until_initialisation", registry().obligation(),
			runwaytakeoff::OBLIGATION_ACTIVE);
	check("the_rebuilt_consumer_initialises_grantable", registry().consumerInitialised(rig.now_us));
	check("the_proof_closes_after_initialisation", registry().offerRebuildProof(rig.now_us, refusal));
	checkObligation("closure_is_by_rebuild", registry().obligation(),
			runwaytakeoff::OBLIGATION_CLOSED_BY_REBUILD);
	checkInteger("the_rebuilt_instance_is_the_live_one", registry().consumerInstance(), rebuilt);
	check("the_proof_is_released_by_its_own_closure", !registry().rebuildProofHeld());

	// --- order B: the consumer initialises first, the manager reads second -------------------------
	Rig rig_b{};
	rig_b.now_us = rig.now_us + 1000;
	const uint64_t second_token = rig_b.step().ownership_token;
	checkInteger("the_second_ownership_takes_the_next_token", static_cast<long long>(second_token),
		     static_cast<long long>(token + 1));
	registry().consumeVision(second_token, rig_b.now_us);
	registry().retireConsumer(rig_b.now_us);
	registry().beginConsumer(rig_b.now_us);
	check("the_second_rebuild_initialises_grantable", registry().consumerInitialised(rig_b.now_us));
	check("the_second_proof_is_held_for_the_manager", registry().rebuildProofHeld());
	check("the_second_proof_closes_after_initialisation",
	      registry().offerRebuildProof(rig_b.now_us, refusal));
	checkObligation("the_second_closure_is_by_rebuild", registry().obligation(),
			runwaytakeoff::OBLIGATION_CLOSED_BY_REBUILD);
	checkInteger("the_second_proof_names_the_second_token",
		     static_cast<long long>(registry().rebuildProofToken()),
		     static_cast<long long>(second_token));
	checkInteger("the_second_proof_names_the_old_instance",
		     static_cast<long long>(registry().rebuildProofOldInstance()),
		     static_cast<long long>(rebuilt));
	checkInteger("the_second_proof_names_the_new_instance_after_it",
		     static_cast<long long>(registry().rebuildProofNewInstance()),
		     static_cast<long long>(registry().consumerInstance()));

	// After either closure, the closed binding still names the token that was reserved, and
	// establishing a new owner still requires fresh evidence: the closure says the old heading is
	// gone, not that a new one is in hand.
	checkInteger("the_closed_binding_still_names_the_reserved_token",
		     static_cast<long long>(registry().binding().owner_token),
		     static_cast<long long>(second_token));
	checkRefusal("a_closed_token_cannot_be_consumed_again",
		     registry().consumeVision(second_token, rig_b.now_us),
		     runwaytakeoff::REGISTRY_REFUSED_TOKEN_CLOSED);
}

// =================================================================================================
// 13. A rebuild that cannot prove the old instance gone keeps the obligation and latches
// =================================================================================================
void scenarioMissingTeardownProofKeepsObligation()
{
	registry().settleProcessIdentity(kBootNonce);
	const uint32_t old_instance = registerConsumer(kStartUs);

	Rig rig{};
	const uint64_t token = rig.step().ownership_token;
	registry().consumeVision(token, rig.now_us);
	const CleanupReceipt old_receipt =
		registry().completeCleanup(token, runwaytakeoff::CLEANUP_COMPLETED);

	// The old object was replaced without ever retiring: it may still be running and still writing
	// the wheel, so a new object over it cannot prove the residue gone however carefully it clears
	// its own state.
	const uint32_t new_instance = registry().beginConsumer(rig.now_us);
	checkInteger("the_unretired_rebuild_takes_the_next_instance", new_instance, old_instance + 1);
	checkInteger("the_unretired_instance_is_remembered",
		     static_cast<long long>(registry().priorInstanceUnretired()),
		     static_cast<long long>(old_instance));

	check("a_failed_initialisation_is_not_grantable", !registry().consumerInitialised(rig.now_us));
	check("the_unproven_teardown_latches_the_facility", registry().faulted());
	checkInteger("the_fault_names_the_stale_instance", registry().faultReason(),
		     runwaytakeoff::REGISTRY_REFUSED_STALE_INSTANCE);
	checkObligation("the_obligation_stays_open_as_a_fault", registry().obligation(),
			runwaytakeoff::OBLIGATION_FAULT);
	checkInteger("a_failed_initialisation_is_not_grantable_twice",
		     registry().registration(), runwaytakeoff::CONSUMER_INITIALISING);

	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	check("no_rebuild_proof_is_saved", !registry().offerRebuildProof(rig.now_us, refusal));
	check("the_old_receipt_cannot_close_a_latched_obligation",
	      !registry().recordReceipt(old_receipt, rig.now_us, refusal));
	checkRefusal("the_latched_receipt_is_refused_as_latched", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_FAULT_LATCHED);

	OwnershipBinding binding{};
	bool allocated = false;
	checkRefusal("no_new_owner_is_granted_after_the_fault",
		     registry().reserveVision(kArbiterOwner, kSessionA, rig.now_us, binding, allocated),
		     runwaytakeoff::REGISTRY_REFUSED_FAULT_LATCHED);

	// The arbiter must not be able to claim a heading either. Its own release has to be spent first:
	// the latch it is already carrying outranks the facility's refusal for as long as the hold lasts,
	// and only after that does the refusal become the reason the wheel is left to native steering.
	rig.beat = true;
	rig.run(40);
	check("the_arbiter_is_refused_by_the_latched_facility", rig.last.ownership_refused);
	checkRefusal("the_arbiter_names_the_refusal", rig.last.ownership_refusal,
		     runwaytakeoff::REGISTRY_REFUSED_FAULT_LATCHED);
	checkInteger("the_refused_cycle_is_reported_as_ownership_refused", rig.last.reason,
		     Phase5Rollout::REASON_OWNERSHIP_REFUSED);
	checkInteger("the_refused_cycle_claims_no_purpose", rig.last.frame_purpose,
		     runwaytakeoff::PURPOSE_LEGACY);
	checkInteger("the_refused_cycle_keeps_the_native_owner", rig.last.owner,
		     Phase5Rollout::OWNER_NATIVE);
	checkInteger("the_arbiter_defaults_to_a_finite_heading_source", rig.last.wheel_enabled, 1);

	check("ledger_invariants_hold", rig.invariants_ok);
}

// =================================================================================================
// 14. A rebuild that never owned Phase 5 is grantable and has nothing to prove
// =================================================================================================
void scenarioRebuildThatNeverOwnedIsGrantable()
{
	registry().settleProcessIdentity(kBootNonce);
	registerConsumer(kStartUs);

	// No reservation was ever made. A consumer object being replaced over an empty ledger is the
	// ordinary module restart, and nothing about it may be refused.
	registry().retireConsumer(kStartUs);
	const uint32_t instance = registry().beginConsumer(kStartUs);
	check("an_unowned_rebuild_initialises_grantable", registry().consumerInitialised(kStartUs));
	checkInteger("an_unowned_rebuild_is_the_live_consumer", registry().consumerInstance(), instance);
	check("an_unowned_rebuild_saves_no_proof", !registry().rebuildProofHeld());
	checkInteger("an_unowned_rebuild_holds_nothing", registry().retiredCount(), 0);

	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	check("an_unowned_rebuild_has_nothing_to_close",
	      !registry().offerRebuildProof(kStartUs, refusal));
	checkRefusal("an_unowned_rebuild_is_refused_as_no_obligation", refusal,
		     runwaytakeoff::REGISTRY_REFUSED_NO_OBLIGATION);

	// Ownership is available to it, which is the point: refusing here would ground the wheel after
	// every ordinary restart.
	OwnershipBinding binding{};
	bool allocated = false;
	checkRefusal("an_unowned_rebuild_may_take_ownership",
		     registry().reserveVision(kArbiterOwner, kSessionA, kStartUs, binding, allocated),
		     runwaytakeoff::REGISTRY_OK);
	check("the_new_ownership_was_allocated", allocated);

	// The retired record is reclaimed by the closure rather than accumulating: the proof capacity is
	// bounded, so a facility that leaked records would latch a fault on a flight that had done
	// nothing wrong.
	registry().consumeVision(binding.owner_token, kStartUs);
	const CleanupReceipt receipt =
		registry().completeCleanup(binding.owner_token, runwaytakeoff::CLEANUP_COMPLETED);
	check("the_new_ownership_is_closed", registry().recordReceipt(receipt, kStartUs, refusal));
	checkInteger("the_proof_capacity_is_reclaimed", registry().retiredCount(), 0);
}

// =================================================================================================
// 15. The process identity is settled once, and a module rebuild is not a restart
// =================================================================================================
void scenarioProcessIdentitySettledOnce()
{
	// Nothing is settled yet, so there is no process for a binding to name and no owner to grant.
	OwnershipBinding binding{};
	bool allocated = true;
	checkRefusal("an_unsettled_facility_refuses_a_new_owner",
		     registry().reserveVision(kArbiterOwner, kSessionA, kStartUs, binding, allocated),
		     runwaytakeoff::REGISTRY_REFUSED_NO_PROCESS);
	checkInteger("an_unsettled_facility_has_no_identity",
		     static_cast<long long>(registry().processId()), 0);

	registry().settleProcessIdentity(kBootNonce);
	checkInteger("the_first_boot_identity_is_settled",
		     static_cast<long long>(registry().processId()), static_cast<long long>(kBootNonce));

	// A settled facility with no consumer object yet. The door that is shut here is the module rather
	// than the process, and the two are reported apart because their remedies are different.
	checkRefusal("a_settled_facility_without_a_consumer_refuses_a_new_owner",
		     registry().reserveVision(kArbiterOwner, kSessionA, kStartUs, binding, allocated),
		     runwaytakeoff::REGISTRY_REFUSED_NO_CONSUMER);

	// And a consumer that has been constructed but has not finished initialising is not grantable:
	// ownership handed to an object that may still be clearing its own state is ownership handed to
	// an object that cannot yet prove the residue gone.
	const uint32_t instance = registry().beginConsumer(kStartUs);
	checkInteger("the_initialising_consumer_takes_an_instance", instance, 1);
	checkRefusal("an_initialising_consumer_is_not_grantable",
		     registry().reserveVision(kArbiterOwner, kSessionA, kStartUs, binding, allocated),
		     runwaytakeoff::REGISTRY_REFUSED_CONSUMER_NOT_GRANTABLE);
	check("the_consumer_finishes_initialising", registry().consumerInitialised(kStartUs));

	checkRefusal("a_settled_facility_grants_an_owner",
		     registry().reserveVision(kArbiterOwner, kSessionA, kStartUs, binding, allocated),
		     runwaytakeoff::REGISTRY_OK);
	const uint64_t token = binding.owner_token;

	// A different boot identity after that is a rebuild of the module that reports it. It is recorded
	// as such and deliberately *not* applied: an identity that changed when a module was rebuilt
	// would orphan every open obligation, which is the failure this facility exists to prevent.
	registry().settleProcessIdentity(kOtherBootNonce);
	checkInteger("a_reported_identity_change_does_not_change_the_process",
		     static_cast<long long>(registry().processId()), static_cast<long long>(kBootNonce));
	checkInteger("a_reported_identity_change_is_recorded_as_a_rebuild",
		     registry().processRebuilds(), 1);
	checkInteger("the_open_binding_still_names_the_process",
		     static_cast<long long>(registry().binding().process_id),
		     static_cast<long long>(kBootNonce));

	// An unset identity is not a way back either: zero settles nothing and forgets nothing.
	registry().settleProcessIdentity(0);
	checkInteger("a_zero_identity_settles_nothing",
		     static_cast<long long>(registry().bootNonce()), static_cast<long long>(kOtherBootNonce));
	checkInteger("a_zero_identity_does_not_lose_the_process",
		     static_cast<long long>(registry().processId()), static_cast<long long>(kBootNonce));

	checkRefusal("the_reserved_heading_survives_the_module_rebuild",
		     registry().consumeVision(token, kStartUs), runwaytakeoff::REGISTRY_OK);
}

// =================================================================================================
// 16. A fresh process inherits nothing
// =================================================================================================
//
// This scenario is only meaningful because the driver runs it in a process of its own: a genuinely
// fresh facility is the only thing a restart can be, and what it must not do is inherit an
// obligation, a token, a consumer or a proof from the process before it.
void scenarioRestartInheritsNothing()
{
	checkInteger("a_restart_has_no_process_identity", static_cast<long long>(registry().processId()), 0);
	checkInteger("a_restart_has_no_consumer", registry().registration(),
		     runwaytakeoff::CONSUMER_ABSENT);
	checkInteger("a_restart_has_no_obligation", registry().obligation(),
		     runwaytakeoff::OBLIGATION_NONE);
	checkInteger("a_restart_has_minted_no_token",
		     static_cast<long long>(registry().binding().owner_token), 0);
	checkInteger("a_restart_has_allocated_nothing", registry().allocations(), 0);
	checkInteger("a_restart_has_no_proof_records", registry().retiredCount(), 0);
	check("a_restart_holds_no_rebuild_proof", !registry().rebuildProofHeld());
	check("a_restart_is_not_faulted", !registry().faulted());

	// The arbiter with an unsettled facility can claim nothing, so the wheel stays stock until the
	// process identity and the consumer have actually arrived.
	Rig rig{};
	const Verdict &verdict = rig.step();
	checkInteger("an_unsettled_facility_leaves_the_wheel_to_native", verdict.owner,
		     Phase5Rollout::OWNER_NATIVE);
	check("an_unsettled_facility_refuses_the_heading", verdict.ownership_refused);
	checkRefusal("an_unsettled_facility_names_the_missing_process", verdict.ownership_refusal,
		     runwaytakeoff::REGISTRY_REFUSED_NO_PROCESS);
	checkInteger("an_unsettled_facility_reports_the_ownership_refusal_reason", verdict.reason,
		     Phase5Rollout::REASON_OWNERSHIP_REFUSED);
	check("the_unsettled_cycle_publishes_the_stock_nan", std::isnan(verdict.wheel_heading_rad));
	checkInteger("the_unsettled_cycle_allocated_nothing", registry().allocations(), 0);

	// A restart is not a dead end: settling it and registering a consumer makes it usable again, with
	// a token sequence that starts over rather than continuing the previous process's.
	registry().settleProcessIdentity(kBootNonce);
	registerConsumer(kStartUs);
	const Verdict &granted = rig.step();
	check("a_settled_restart_can_allocate", granted.ownership_allocated);
	checkInteger("a_restart_starts_its_own_token_sequence",
		     static_cast<long long>(granted.ownership_token), 1);
	check("the_restart_is_no_longer_refused", !granted.ownership_refused);

	check("ledger_invariants_hold", rig.invariants_ok);
}

// =================================================================================================
// 17. The complete clear, and the native NaN that follows it
// =================================================================================================
//
// The facility says a heading was reserved and cleared; this scenario is about the object that
// actually holds it. `FixedwingAttitudeControl` hands the wheel back to native steering by
// publishing a NAN heading, and a NAN heading is *defined* to preserve the cached setpoint -- so the
// clear has to happen in the controller, and this is where the three fields and the entry point are
// pinned.
void scenarioCompleteClearAndNativeNan()
{
	WheelController wheel{};
	wheel.set_time_constant(0.5f);
	wheel.set_k_p(0.6f);
	wheel.set_k_i(0.2f);
	wheel.set_k_ff(0.f);
	wheel.set_integrator_max(0.3f);
	wheel.set_max_rate(1.f);

	// A reserved visual heading actuating: the attitude stage turns a yaw error into a body-rate
	// setpoint, and the rate stage turns that into a wheel command.
	const float setpoint = wheel.control_attitude(0.35f, 0.f);
	const float actuating = wheel.control_bodyrate(0.02f, 0.f, 8.f, 1.f);
	check("a_reserved_heading_produces_a_wheel_command", std::isfinite(actuating) && actuating != 0.f);
	check("a_reserved_heading_produces_a_rate_setpoint", std::isfinite(setpoint) && setpoint != 0.f);

	// The native fallback publishes a NAN heading. The old setpoint survives it, which is why the
	// clear exists at all: "no heading" would otherwise mean "the last heading, still actuating".
	const float after_nan_attitude = wheel.control_attitude(NAN, 0.f);
	checkInteger("a_nan_heading_preserves_the_cached_setpoint",
		     static_cast<long long>(std::lround(after_nan_attitude * 1000.f)),
		     static_cast<long long>(std::lround(setpoint * 1000.f)));

	// A non-finite angular-rate input returns the last output rather than zero. Both of these are
	// production behaviour and neither is changed: they are why the new clear has to exist beside
	// them rather than instead of them.
	const float after_nan_rate = wheel.control_bodyrate(0.02f, NAN, 8.f, 1.f);
	checkInteger("a_nan_rate_input_returns_the_last_output",
		     static_cast<long long>(std::lround(after_nan_rate * 1000.f)),
		     static_cast<long long>(std::lround(actuating * 1000.f)));

	// `reset_integrator()` is the existing neutral mechanism and it is deliberately not enough: it
	// clears the integrator and leaves the last output standing, so the wheel would still be steering
	// on a heading from an earlier flight.
	wheel.reset_integrator();
	const float after_reset_integrator = wheel.control_bodyrate(0.02f, NAN, 8.f, 1.f);
	checkInteger("reset_integrator_alone_does_not_remove_the_old_output",
		     static_cast<long long>(std::lround(after_reset_integrator * 1000.f)),
		     static_cast<long long>(std::lround(actuating * 1000.f)));

	// Each of the clear's three writes needs something of its own to remove, and the negative control
	// above just took the integrator away. So the integrated state is rebuilt before the clear, and
	// each field is then read back through the one call that isolates it -- the same three call faces
	// the mutation controls in the driver remove one at a time.
	for (int i = 0; i < 12; ++i) {
		wheel.control_attitude(0.35f, 0.f);
		wheel.control_bodyrate(0.02f, 0.f, 8.f, 1.f);
	}

	// The integrator alone, read through the call that isolates it: a zero yaw error leaves the
	// setpoint at zero and the rate error at zero, so the proportional and feed-forward terms vanish
	// and the output of the integrating region is the integrator. Nothing here reads a private member
	// -- the probe is a production call whose answer happens to be that one field.
	wheel.control_attitude(0.f, 0.f);
	const float integrator_probe = wheel.control_bodyrate(0.02f, 0.f, 8.f, 1.f);
	check("the_old_state_carries_a_non_zero_integrator",
	      std::isfinite(integrator_probe) && integrator_probe != 0.f);

	// And the other two rebuilt, because the probe above deliberately parked the setpoint at zero.
	wheel.control_attitude(0.35f, 0.f);
	const float restored_output = wheel.control_bodyrate(0.02f, 0.f, 8.f, 1.f);
	check("the_old_state_carries_a_non_zero_output",
	      std::isfinite(restored_output) && restored_output != 0.f);

	// The Phase 5 clear removes all of it, from all three fields at once.
	wheel.clear_phase5_owned_state();
	const float cleared_rate = wheel.control_bodyrate(0.02f, NAN, 8.f, 1.f);
	const float cleared_attitude = wheel.control_attitude(NAN, 0.f);
	checkInteger("the_complete_clear_removes_the_old_output",
		     static_cast<long long>(std::lround(cleared_rate * 1000.f)), 0);
	checkInteger("the_complete_clear_removes_the_cached_setpoint",
		     static_cast<long long>(std::lround(cleared_attitude * 1000.f)), 0);

	// The integrator is the one field neither of those two calls can see: the first returns the last
	// output and the second returns the setpoint, so a clear that left the integrator standing would
	// pass both of them. This is the call that would not -- the same zero-error integrating cycle as
	// the probe above, which answers with the integrator itself.
	wheel.control_attitude(0.f, 0.f);
	const float cleared_integrator = wheel.control_bodyrate(0.02f, 0.f, 8.f, 1.f);
	checkInteger("the_complete_clear_removes_the_integrator",
		     static_cast<long long>(std::lround(cleared_integrator * 1000.f)), 0);

	// The hand-back itself. Native steering publishes the *current* heading as the setpoint, so the
	// yaw error is zero on the first native cycle; a cleared controller must answer that with nothing,
	// and must not reproduce the reserved target it was just holding.
	wheel.control_attitude(0.9f, 0.9f);
	const float native_takeover = wheel.control_bodyrate(0.02f, 0.0f, 8.f, 1.f);
	checkInteger("the_native_current_heading_takes_over_with_no_residue",
		     static_cast<long long>(std::lround(native_takeover * 1000.f)), 0);

	// And the old target cannot actuate, stated as the thing that is actually true rather than as a
	// claim about a controller that has never run. The reference below is the same class, configured
	// the same way, default-initialised like the one inside the aircraft and then explicitly cleared
	// before anything is driven; the wheel above was driven, owned, and then cleared. Both are in the
	// one state this class has that is *defined* as neutral, so from here they must be
	// indistinguishable -- and a clear that had left any of the three fields behind would show up as a
	// divergence the moment the traces are driven with the old target again.
	WheelController reference;
	reference.set_time_constant(0.5f);
	reference.set_k_p(0.6f);
	reference.set_k_i(0.2f);
	reference.set_k_ff(0.f);
	reference.set_integrator_max(0.3f);
	reference.set_max_rate(1.f);
	reference.clear_phase5_owned_state();

	bool identical = true;

	for (int i = 0; i < 40; ++i) {
		// The old reserved target, re-driven: the point is that it produces a new command from the
		// cleared state, not that it is refused. What must not happen is that it produces a command
		// carrying anything from before the clear.
		const float yaw = 0.35f - 0.01f * static_cast<float>(i);
		wheel.control_attitude(yaw, 0.f);
		reference.control_attitude(yaw, 0.f);
		const float a = wheel.control_bodyrate(0.02f, 0.05f, 8.f, 1.f);
		const float b = reference.control_bodyrate(0.02f, 0.05f, 8.f, 1.f);

		if (a != b) {
			identical = false;
		}
	}

	check("a_cleared_controller_behaves_as_one_that_was_cleared_before_anything", identical);

	// The controller half above says the wheel is neutral. This half says the ledger knows it: the
	// obligation the reservation opened is closed under the token it was reserved under and reported
	// against the cleanup purpose, and no owner is left holding the wheel. Without it the scenario
	// would prove a wheel was cleared and say nothing about whether the flight knew.
	registry().settleProcessIdentity(kBootNonce);
	registerConsumer(kStartUs);

	Rig rig{};
	const uint64_t token = rig.step().ownership_token;
	registry().consumeVision(token, rig.now_us);
	registry().markOwed(rig.now_us);
	checkObligation("the_reserved_obligation_is_owed", registry().obligation(),
			runwaytakeoff::OBLIGATION_OWED);

	const CleanupReceipt receipt = registry().completeCleanup(token, runwaytakeoff::CLEANUP_COMPLETED);
	checkInteger("the_cleanup_receipt_names_the_reserved_token",
		     static_cast<long long>(receipt.owner_token), static_cast<long long>(token));
	checkInteger("the_cleanup_is_reported_completed", receipt.result,
		     runwaytakeoff::CLEANUP_COMPLETED);

	uint8_t refusal = runwaytakeoff::REGISTRY_OK;
	check("the_cleanup_receipt_is_accepted", registry().recordReceipt(receipt, rig.now_us, refusal));
	checkRefusal("the_cleanup_receipt_is_not_refused", refusal, runwaytakeoff::REGISTRY_OK);
	checkObligation("the_obligation_is_closed_by_the_clear", registry().obligation(),
			runwaytakeoff::OBLIGATION_CLOSED_ACK);
	// What the ledger releases is the *residue marker*, not the binding record. The binding deliberately
	// survives, so that a second copy of the same receipt can be matched idempotently instead of being
	// refused as a token nobody knows; the marker is the ledger's statement that a wheel state may
	// still be live, and it is what the consumer's rebuild path gates its clear on. Asserting the
	// binding away would be asserting the facility to be something it is not.
	check("the_ledger_no_longer_marks_a_live_wheel_state", !registry().residueMarked());
	check("no_fault_was_latched_by_the_clear", !registry().faulted());

	check("ledger_invariants_hold", rig.invariants_ok);
}

struct Scenario {
	const char *name;
	void (*run)();
};

const Scenario kScenarios[] = {
	{"first_frame_after_reservation", scenarioFirstFrameAfterReservation},
	{"same_token_update_is_one_ownership", scenarioSameTokenUpdateIsOneOwnership},
	{"foreign_and_closed_tokens_refused", scenarioForeignAndClosedTokensRefused},
	{"allocation_refused_but_update_accepted", scenarioAllocationRefusedButUpdateAccepted},
	{"receipt_closes_and_repeats", scenarioReceiptClosesAndRepeats},
	{"old_receipt_cannot_close_new_obligation", scenarioOldReceiptCannotCloseNewObligation},
	{"foreign_receipt_refused", scenarioForeignReceiptRefused},
	{"old_receipt_refused_after_rebuild", scenarioOldReceiptRefusedAfterRebuild},
	{"consumer_self_clean_first", scenarioConsumerSelfCleanFirst},
	{"manager_delay_and_dropped_cleanup_frames", scenarioManagerDelayAndDroppedCleanupFrames},
	{"send_cap_latches_and_refuses_new_owner", scenarioSendCapLatchesAndRefusesNewOwner},
	{"rebuild_proof_both_orders", scenarioRebuildProofBothOrders},
	{"missing_teardown_proof_keeps_obligation", scenarioMissingTeardownProofKeepsObligation},
	{"rebuild_that_never_owned_is_grantable", scenarioRebuildThatNeverOwnedIsGrantable},
	{"process_identity_settled_once", scenarioProcessIdentitySettledOnce},
	{"restart_inherits_nothing", scenarioRestartInheritsNothing},
	{"complete_clear_and_native_nan", scenarioCompleteClearAndNativeNan},
};

constexpr int kScenarioCount = static_cast<int>(sizeof(kScenarios) / sizeof(kScenarios[0]));

} // namespace

int main(int argc, char **argv)
{
	// The driver asks for the scenario list first and then runs one scenario per process, because the
	// facility is one per process and a scenario that shared a process with another would be reading a
	// ledger somebody else wrote.
	if (argc < 2 || std::string(argv[1]) == "list") {
		std::fprintf(stdout, "PHASE5_RESERVED_VISION v1 scenarios=%d\n", kScenarioCount);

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
