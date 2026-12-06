"""Phase 5 tests for post-landed evidence admission: may PX4 steer on what the bridge is offering?

Phase 3 owns the nose wheel until the takeoff handoff. The native landing controller owns it from the
flare until touchdown. After touchdown, vision is allowed to take it again -- but only for *this*
flight, and only on evidence that is about this flight. `runwaytakeoff::Phase5Evidence` is that
admission gate. It sits in front of the rollout arbiter: the arbiter decides who owns the wheel once
evidence is usable, this decides whether any evidence is usable at all.

The hazard it exists for is not a hostile sender. `FixedwingLandDetector` forces `landed` true through
the early takeoff phase, so an armed flight sitting on the runway before its takeoff roll looks, to a
gate written on `landed`, exactly like one that has just come back. A gate that got that wrong would
hand the wheel to vision during Phase 3's window and steer the aircraft toward a heading it is about
to leave. The first scenario in the harness flies 400 cycles of that roll with a perfectly valid
message offered on every one of them, and asserts that none of them is admitted.

This module compiles the production gate and drives it through whole flights on the host. It is the
only place the policy is executed rather than merely read: the type is free of PX4 headers for exactly
this reason, and the include set that makes that possible is pinned below, because a stray `#include`
would silently move the whole policy out of test reach.

Two things this suite does that a suite of hand-written cases would not:

  * **It drives every refusal code and compares the observed set against the declared set.** The codes
    are copied verbatim into the status topic, so a code nothing can produce is a condition the
    operator is told to look for and can never see. That check is what caught a `REASON_BOOT_MISMATCH`
    enumerator that no input could ever reach.
  * **It mutates the gate and requires the harness to notice.** Seventeen behavioural mutants each have to
    compile and then fail, and the failure set is reported, so a check that is passing for an
    unrelated reason is visible rather than assumed. Four constant mutants cannot be caught from
    inside the harness at all -- it derives every boundary *from* the constant, so it is blind to a
    moved one -- and those are caught by the pinned `VALUE` lines instead, which is why both halves
    exist.

The suite also guards what it must never become: it must not start a simulator, and it must not
weaken the untouched Phase 3 path. `phase3_ground_alignment_state_test.py` and the ROS contract
suites remain the reference for that; the guards here pin only the seams this change touches.
"""

import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"
TEST_DIR = Path(__file__).resolve().parent

RUNWAY_DIR = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "runway_takeoff"
RUNWAY_CMAKE = RUNWAY_DIR / "CMakeLists.txt"
EVIDENCE_HEADER = RUNWAY_DIR / "Phase5Evidence.h"
EVIDENCE_SOURCE = RUNWAY_DIR / "Phase5Evidence.cpp"
MODE_MANAGER_SOURCE = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.cpp"
MSG_DIR = PX4_DIR / "msg"
MSG_CMAKE = MSG_DIR / "CMakeLists.txt"
EVIDENCE_MSG = MSG_DIR / "Phase5LandingEvidence.msg"
STATUS_MSG = MSG_DIR / "Phase5LandingEvidenceStatus.msg"
HARNESS_SOURCE = TEST_DIR / "phase5_evidence_admission_harness.cpp"

CHECK_LINE = re.compile(r"^CHECK (?P<name>\S+) (?P<verdict>PASS|FAIL)(?: (?P<detail>.*))?$")
SUMMARY_LINE = re.compile(r"^SUMMARY checks=(?P<checks>\d+) failures=(?P<failures>\d+)$")
VALUE_LINE = re.compile(r"^VALUE (?P<name>\S+) (?P<value>\S+)$")

# Each key is a claim this goal makes; the values are the harness observations that would fail if the
# claim stopped being true. A check that exists but is not listed here is a check nobody declared, and
# `test_the_declared_and_emitted_check_sets_are_identical` fails on it -- so a check cannot be quietly
# dropped, and a claim cannot be quietly left uncovered.
EXPECTED_CHECKS = {
    "the_takeoff_ground_roll_is_never_a_rollout_window": (
        "takeoff_roll_is_never_eligible",
        "takeoff_roll_never_yields_usable_evidence",
        "takeoff_roll_is_refused_as_not_airborne_yet",
        "takeoff_roll_does_not_latch",
        "every_takeoff_roll_message_is_acknowledged",
        "landed_before_airborne_is_not_eligible",
        "landed_before_airborne_is_in_the_wait_state",
        "landed_before_airborne_refuses_a_message_by_phase",
    ),
    "eligibility_needs_the_whole_flight_not_just_landed": (
        "flight_input_disabled_refuses",
        "flight_input_disabled_yields_no_evidence",
        "flight_input_not_armed_refuses",
        "flight_input_not_armed_yields_no_evidence",
        "flight_input_session_invalid_refuses",
        "flight_input_session_invalid_yields_no_evidence",
        "flight_input_session_key_zero_refuses",
        "flight_input_session_key_zero_yields_no_evidence",
        "airborne_again_reports_not_landed",
        "airborne_again_yields_no_evidence",
        "precondition_the_flight_has_been_airborne_and_is_down",
        "a_stale_landed_flag_is_not_eligible",
        "a_stale_landed_flag_retires_the_latch",
        "a_stale_landed_flag_refuses_a_message_by_name",
        "a_stale_landed_flag_yields_no_usable_evidence",
        "a_landed_sample_exactly_at_the_bound_is_still_live",
        "a_landed_flag_with_no_sample_stamp_is_not_eligible",
        "a_landed_sample_stamped_ahead_of_the_clock_is_not_eligible",
    ),
    # The airborne phase is latched from `landed=false`, so a `false` sample that is not an
    # observation of *this* flight's departure manufactures the takeoff the rest of the gate then
    # trusts, and the first real landing of a flight that was never seen to leave becomes eligible.
    # Three ways in: too old to be a reading of anything, recent enough to pass the age bound but
    # produced while the flight before was in the air (the manager carries the last
    # `vehicle_land_detected` across a disarm), and a flight start that was never recorded -- where
    # the comparison against that start is true of every sample because both stamps are unsigned. The
    # value of the flag cannot decide which samples count, and neither can recency alone. The rules
    # shared with the landed=true path are not
    # restated here; the absent and future stamps stay pinned by the eligibility scenario above,
    # because the helper is one function.
    "the_airborne_phase_needs_a_sample_of_its_own_flight": (
        "a_stale_false_sample_does_not_latch_the_takeoff",
        "a_fresh_landed_true_after_a_stale_false_is_not_eligible",
        "a_fresh_landed_true_after_a_stale_false_refuses_by_phase",
        "a_fresh_landed_true_after_a_stale_false_yields_no_usable_evidence",
        "a_false_sample_from_the_flight_before_does_not_latch_the_takeoff",
        "a_false_sample_stamped_at_this_flights_first_instant_still_latches_the_takeoff",
        "a_false_sample_cannot_latch_a_flight_whose_start_was_never_recorded",
        "a_false_sample_still_latches_a_flight_that_began_at_the_clocks_origin",
        "a_false_sample_exactly_at_the_age_bound_still_latches_the_takeoff",
        "a_false_sample_one_microsecond_past_the_bound_does_not_latch_the_takeoff",
        "a_false_sample_with_no_stamp_cannot_latch_the_takeoff",
        "a_false_sample_stamped_beyond_the_clock_cannot_latch_the_takeoff",
        "a_fresh_false_sample_still_latches_the_takeoff",
        "a_takeoff_seen_through_a_live_sample_is_still_admitted",
    ),
    "an_honest_rollout_is_admitted_for_exactly_its_lease": (
        "a_real_landing_is_eligible",
        "a_real_landing_is_active",
        "an_honest_message_is_accepted",
        "an_accepted_heading_reaches_the_arbiter",
        "the_accepted_heading_is_the_one_that_was_sent",
        "the_accepted_session_is_reported",
        "the_lease_stays_live_without_further_messages",
        "the_lease_is_live_on_its_last_microsecond",
        "the_lease_is_dead_one_microsecond_later",
        "an_expired_heading_is_not_reported",
        "a_clock_that_went_backwards_is_not_fresh",
    ),
    # A sender that could anchor its own lease -- to its own clock, or by choosing a receive time --
    # could hold a heading indefinitely or expire one instantly. The receive stamp is PX4's own.
    "the_lease_is_anchored_to_px4s_receive_stamp": (
        "a_heading_sample_from_the_future_is_refused",
        "the_lease_starts_at_the_receive_stamp",
        "the_lease_is_not_anchored_to_the_callers_clock",
    ),
    "a_duplicate_read_does_not_renew_the_lease": (
        "a_duplicate_read_does_not_renew_the_lease",
        "a_duplicate_read_leaves_the_expiry_unchanged",
        "a_duplicate_read_is_reported_as_nothing_new",
    ),
    "replay_and_reorder_are_refused_without_closing_the_rollout": (
        "sequence_replayed_sequence_1_is_refused",
        "sequence_replayed_sequence_1_names_the_sequence",
        "sequence_reordered_sequence_0_is_refused",
        "sequence_reordered_sequence_0_names_the_sequence",
        "sequence_sequence_2_forward_is_admitted",
        "a_sender_session_change_after_acceptance_is_refused",
        "a_sender_session_change_before_acceptance_is_admitted",
    ),
    # Refused, never repaired: a lease PX4 silently lengthened would be a lease the bridge did not
    # declare, and the bridge would have no way to learn that.
    "every_message_rule_is_refused_rather_than_repaired": (
        "message_rule_protocol_version_is_refused",
        "message_rule_protocol_version_yields_no_heading",
        "message_rule_absent_boot_nonce_is_refused",
        "message_rule_absent_boot_nonce_yields_no_heading",
        "message_rule_foreign_boot_nonce_is_refused",
        "message_rule_foreign_boot_nonce_yields_no_heading",
        "message_rule_absent_flight_session_is_refused",
        "message_rule_absent_flight_session_yields_no_heading",
        "message_rule_foreign_flight_session_is_refused",
        "message_rule_foreign_flight_session_yields_no_heading",
        "message_rule_absent_sender_session_is_refused",
        "message_rule_absent_sender_session_yields_no_heading",
        "message_rule_heading_sample_too_old_is_refused",
        "message_rule_heading_sample_too_old_yields_no_heading",
        "message_rule_nan_heading_is_refused",
        "message_rule_nan_heading_yields_no_heading",
        "message_rule_heading_above_pi_is_refused",
        "message_rule_heading_above_pi_yields_no_heading",
        "message_rule_heading_below_minus_pi_is_refused",
        "message_rule_heading_below_minus_pi_yields_no_heading",
        "message_rule_ttl_below_minimum_is_refused",
        "message_rule_ttl_below_minimum_yields_no_heading",
        "message_rule_ttl_above_maximum_is_refused",
        "message_rule_ttl_above_maximum_yields_no_heading",
        "message_rule_ttl_zero_is_refused",
        "message_rule_ttl_zero_yields_no_heading",
        "message_rule_pre_eligibility_arrival_is_refused",
        "message_rule_pre_eligibility_arrival_yields_no_heading",
        "a_refusal_retires_an_earlier_accepted_heading",
        "a_refusal_clears_the_latch_entirely",
        "a_refusal_reports_no_evidence",
        "a_refusal_does_not_clear_the_airborne_latch",
        "a_refusal_does_not_lower_the_sequence_floor",
    ),
    # The refusals above are only meaningful if the values on the boundary are admitted; a gate that
    # refused a range by refusing everything would pass every one of them.
    "the_admitted_boundaries_are_inclusive": (
        "boundary_ttl_at_minimum_is_admitted",
        "boundary_ttl_at_maximum_is_admitted",
        "boundary_heading_at_plus_pi_is_admitted",
        "boundary_heading_near_minus_pi_is_admitted",
        "heading_age_at_the_bound_is_admitted",
        "heading_age_past_the_bound_is_refused",
    ),
    # The lease bounds how long a heading may be *used*. Leaving the eligible phase bounds which
    # flight may ever use it -- without that, a heading latched during a rollout would survive a
    # go-around and be waiting for the next time the aircraft happened to be on the ground.
    "leaving_the_window_retires_what_the_flight_produced": (
        "precondition_a_go_around_has_a_live_lease",
        "a_go_around_retires_the_lease",
        "a_go_around_reports_no_evidence",
        "a_go_around_keeps_the_airborne_latch",
        "precondition_a_disarm_has_a_live_lease",
        "precondition_the_refusal_count_is_nonzero",
        "a_new_session_retires_the_lease",
        "a_new_session_clears_the_airborne_latch",
        "a_new_session_clears_the_sequence_floor",
        "a_new_session_is_not_eligible",
        "a_new_session_keeps_the_refusal_diagnostic",
    ),
    "a_quiet_link_is_distinguishable_from_a_refused_one": (
        "an_empty_gate_reports_no_refusal",
        "a_gate_nothing_has_arrived_at_reports_no_refusal",
        "a_refusal_is_remembered_while_the_link_is_quiet",
    ),
    # Identity places a message in a boot and a flight; only its arrival time places it in a rollout
    # window. Without that, a frame queued before the landing is admitted on the next one, and the
    # lease it grants starts before PX4 ever granted the rollout.
    #
    # The window is the *flight's*, which is the deliberate half of the rule: a bounce is the same
    # rollout continuing, so it neither closes nor re-opens the floor, and the message the bridge
    # sent from the last eligible status is admitted when the aircraft settles again. What opens a
    # new window is a new flight. `phase5_landing_full_chain_test.py`'s
    # `full_chain_usable_evidence_does_not_skip_the_owed_neutral` is built on that reading, and the
    # `the_window_is_re_opened_on_every_touchdown` mutant below is what keeps it from drifting back.
    "evidence_from_before_the_window_cannot_steer_it": (
        "precondition_the_window_records_when_it_opened",
        "evidence_queued_before_the_window_is_refused",
        "evidence_queued_before_the_window_yields_no_evidence",
        "evidence_queued_before_the_window_does_not_set_the_sequence_floor",
        "the_same_message_inside_the_window_is_admitted",
        "precondition_the_first_window_accepted_a_message",
        "a_bounce_does_not_re_open_the_window",
        "the_second_landing_keeps_the_flights_window",
        "a_message_from_this_flights_window_survives_a_bounce",
        "a_new_flight_opens_a_new_window",
    ),
    # The harness publishes which codes it produced; the named comparison against the codes the
    # operator-visible message declares happens in Python, because that side knows their names.
    "every_declared_reason_is_reachable_and_named": (
        "some_refusal_code_was_produced",
        "no_reason_outside_the_declared_set_was_produced",
    ),
    "the_gates_own_constants_are_self_consistent": (
        "the_lease_bounds_are_ordered",
        "the_heading_age_bound_covers_the_shortest_lease",
        "the_landed_age_bound_covers_the_shortest_lease",
        "the_heading_limit_is_half_turn",
        "the_protocol_version_is_positive",
    ),
}

# The observations the harness counts rather than merely reports. Each is a claim about *how much*
# something happened, which a boolean check cannot express: "the roll was never eligible" is weaker
# than "the roll was never eligible across 400 cycles of a valid message".
REQUIRED_VALUES = {
    "takeoff_roll_cycles": 400,
    "takeoff_roll_eligible_cycles": 0,
    "takeoff_roll_usable_cycles": 0,
    "takeoff_roll_refusals": 400,
    "usable_cycles_inside_the_lease": 10,
    "lease_start_equals_receive_time": 1,
    # A non-zero value here would mean re-reading the granting message restarted its lease.
    "duplicate_read_lease_extension_us": 0,
    # Bits 1..15, `REASON_NONE` excluded: every declared refusal code was produced by some scenario.
    "reasons_observed_bitmask": 0b1111_1111_1111_1110,
    "declared_reasons": 15,
    "reachable_reasons": 15,
}

# The gate's own constants, pinned to their values. The harness cannot catch a moved constant: it
# derives every boundary *from* the constant, so a gate that admitted a 2 s lease would compute its
# own refusal boundary at 2 s and agree with itself. These numbers are what catches that, and the
# mutation tests below prove they are load-bearing.
PINNED_CONSTANTS = {
    "protocol_version": 1,
    "min_lease_ttl_us": 50_000,
    "max_lease_ttl_us": 1_000_000,
    "max_heading_sample_age_us": 1_000_000,
    "max_landed_sample_age_us": 1_000_000,
    "heading_limit_rad": 3.141_592_653_589_793,
}

# What the gate and its harness are allowed to include. The type is executed on the host, so an
# include that only resolves inside the firmware would take the policy out of test reach entirely.
PERMITTED_INCLUDES = {"<cmath>", "<cstdint>", '"Phase5Evidence.h"'}
HARNESS_PERMITTED_INCLUDES = PERMITTED_INCLUDES | {"<cstdio>", "<string>", "<vector>"}

# `(name, target file, exact source text, replacement)`. Each mutant must compile -- a mutant that
# does not compile proves nothing about the checks -- and must then fail, so the behaviour it broke is
# genuinely load-bearing. The `old` text is asserted to appear exactly once, so a refactor that moves
# the rule fails loudly here rather than silently mutating nothing.
BEHAVIOURAL_MUTATIONS = (
    # The reason the type exists: without the airborne latch the takeoff roll is a rollout window.
    ("airborne_latch_is_inverted", "Phase5Evidence.cpp",
     "if (!state.airborne_seen) {", "if (state.airborne_seen) {"),
    # `duplicate` permanently false: a re-read renews the lease it granted.
    ("duplicate_guard_is_dropped", "Phase5Evidence.cpp",
     "inputs.receive_time_us == state.last_receive_time_us", "false"),
    # The lease anchored to whoever is asking rather than to the message's arrival.
    ("lease_anchors_to_the_callers_clock", "Phase5Evidence.cpp",
     "state.lease_start_us = inputs.receive_time_us;", "state.lease_start_us = now_us;"),
    # A replay of the accepted sequence would be admitted.
    ("sequence_floor_is_not_monotone", "Phase5Evidence.cpp",
     "inputs.sequence <= state.accepted_sequence", "inputs.sequence < state.accepted_sequence"),
    # The refusal diagnostic lost across a session change.
    ("refusal_count_is_reset", "Phase5Evidence.cpp",
     "state.refusal_count = refusals;", "(void)refusals;"),
    # The TTL is no longer checked at all: the lease bound becomes decorative.
    ("ttl_is_no_longer_refused", "Phase5Evidence.cpp",
     "inputs.relative_ttl_us < kMinLeaseTtlUs || inputs.relative_ttl_us > kMaxLeaseTtlUs", "false"),
    # The closed interval becomes half-open, so a due-north target is refused.
    ("heading_interval_is_no_longer_closed", "Phase5Evidence.cpp",
     "inputs.target_heading_rad_ned > kHeadingLimit_rad", "inputs.target_heading_rad_ned >= kHeadingLimit_rad"),
    # The landed estimate is never aged, so a flag whose publisher stopped keeps admitting evidence.
    # The absent and future stamps are left in place: this mutant isolates the *age* half of the rule,
    # and it is the age half that moved into `landedEstimateIsLive` when both readers of the estimate
    # were put behind one question.
    ("the_landed_estimate_is_never_aged", "Phase5Evidence.cpp",
     "now_us - inputs.landed_timestamp <= kMaxLandedSampleAgeUs", "true"),
    # The window's start is recorded but never compared -- the comparison inverted, so it holds only
    # when no window is open, which is the one case no message ever reaches it in. A message that was
    # already on the wire when the flight became eligible is admitted, and its lease starts before the
    # rollout did.
    ("the_window_boundary_is_never_compared", "Phase5Evidence.cpp",
     "inputs.receive_time_us < state.eligible_since_us", "state.eligible_since_us == 0"),
    # The window closed on the way out instead of lasting the flight: every touchdown becomes a
    # boundary of its own. This is the plausible reading of "a message received before this landing
    # cannot steer it", and it is the one that has to be *refused* -- under it the message the bridge
    # sent from the last eligible status is refused after a bounce, and the end-to-end chain reports
    # `evidence_invalid` where it owes a cleanup. Breaking the rule in this direction is what proves
    # the harness is asserting the per-flight semantics rather than merely accepting them.
    ("the_window_is_re_opened_on_every_touchdown", "Phase5Evidence.cpp",
     "\tif (!verdict.landing_eligible) {\n\t\tretire(state);\n\t}",
     "\tif (!verdict.landing_eligible) {\n\t\tretire(state);\n\t\tstate.eligible_since_us = 0;\n\t}"),
    # The latch of the airborne phase taken from the bare bit instead of the sample. The estimate is
    # still aged for `landed=true` -- this mutant isolates the *false* side, which is the one that
    # manufactures the takeoff: any `landed=false` sample, however old or absent, latches a flight
    # airborne, and the first genuine landing after it is admitted as this flight's rollout.
    ("the_latch_trusts_an_unaged_false_sample", "Phase5Evidence.cpp",
     "&& !inputs.landed && landedEstimateIsLive(inputs, now_us)\n\t    && landedSampleNamesThisFlight(inputs, state)) {",
     "&& !inputs.landed && landedSampleNamesThisFlight(inputs, state)) {"),
    # The latch trusting a sample that is fresh but belongs to the flight before. Recency is not
    # ownership, and the manager carries the last `vehicle_land_detected` across a disarm, so this
    # latch is set for an aircraft that has not moved since it was armed; the landing that follows it
    # is then admitted as this flight's rollout.
    ("the_latch_trusts_a_sample_from_the_flight_before", "Phase5Evidence.cpp",
     "&& !inputs.landed && landedEstimateIsLive(inputs, now_us)\n\t    && landedSampleNamesThisFlight(inputs, state)) {",
     "&& !inputs.landed && landedEstimateIsLive(inputs, now_us)) {"),
    # The flight's own first instant made exclusive, so the one sample the gate is certain about --
    # the one the manager read on the very cycle the flight appeared -- is attributed to the flight
    # before. Caught on both sides of the rule: the fresh sample that opens the latch, and the
    # boundary block that asserts where the flight begins.
    ("the_flights_own_first_sample_is_excluded", "Phase5Evidence.cpp",
     "return state.session_start_recorded && inputs.landed_timestamp >= state.session_start_us;",
     "return state.session_start_recorded && inputs.landed_timestamp > state.session_start_us;"),
    # The reading of when the flight began treated as optional, which is the shape the guard takes
    # when it is written on the instant alone. Both stamps are unsigned, so with an unrecorded start
    # of zero the comparison is true of every sample there could ever be -- including the one the
    # manager carried in from the flight before, which is the whole reason the guard exists. Caught by
    # the state that carries a session key but no reading, and by nothing else: every other scenario
    # records a start, which is exactly why the case has to be built by hand.
    # The age bound made exclusive. The harness derives every boundary from the constant, so a
    # *moved* constant agrees with itself and is caught only by the pins above; which side of the
    # bound is inside the rule is a separate choice, and this is what asserts it -- on the landed=true
    # path and on the latch, which share the helper.
    ("the_age_bound_is_exclusive", "Phase5Evidence.cpp",
     "now_us - inputs.landed_timestamp <= kMaxLandedSampleAgeUs",
     "now_us - inputs.landed_timestamp < kMaxLandedSampleAgeUs"),
    ("the_flight_start_reading_is_optional", "Phase5Evidence.cpp",
     "return state.session_start_recorded && inputs.landed_timestamp >= state.session_start_us;",
     "return inputs.landed_timestamp >= state.session_start_us;"),
    # The `landed=true` reader of the estimate still refuses an absent stamp, but only because the
    # age it implies has already run out by the time that scenario runs. The latch reads a sample on
    # a cycle where the age bound is wide open, so nothing there refuses it: this is the clause, and
    # the check that names it is the one built at the clock's origin for exactly this reason.
    ("the_latch_trusts_a_stamp_that_is_not_a_reading", "Phase5Evidence.cpp",
     "\treturn inputs.landed_timestamp != 0\n\t       && inputs.landed_timestamp <= now_us\n",
     "\treturn inputs.landed_timestamp <= now_us\n"),
    # The stamp ahead of the clock, likewise: for every realistic future stamp the subtraction wraps
    # to an age past the bound, so the freshness clause covers it by accident and this comparison is
    # only load-bearing where the wrapped age lands back inside the bound -- which no other scenario
    # produces.
    ("the_latch_trusts_a_stamp_from_ahead_of_the_clock", "Phase5Evidence.cpp",
     "\t       && inputs.landed_timestamp <= now_us\n",
     ""),
)

# `(name, target file, exact source text, replacement, value key, pinned value)`. These compile and
# *pass*, and are caught only by the pinned constants above -- which is the point of asserting them.
CONSTANT_MUTATIONS = (
    ("lease_ceiling", "Phase5Evidence.h",
     "kMaxLeaseTtlUs = 1'000'000;", "kMaxLeaseTtlUs = 2'000'000;", "max_lease_ttl_us"),
    ("heading_limit", "Phase5Evidence.h",
     "kHeadingLimit_rad = 3.14159265358979323846f;", "kHeadingLimit_rad = 1.57079632679489661923f;",
     "heading_limit_rad"),
    ("heading_sample_age", "Phase5Evidence.h",
     "kMaxHeadingSampleAgeUs = 1'000'000;", "kMaxHeadingSampleAgeUs = 2'000'000;",
     "max_heading_sample_age_us"),
    ("protocol_version", "Phase5Evidence.h",
     "kProtocolVersion = 1;", "kProtocolVersion = 2;", "protocol_version"),
    ("landed_sample_age", "Phase5Evidence.h",
     "kMaxLandedSampleAgeUs = 1'000'000;", "kMaxLandedSampleAgeUs = 2'000'000;",
     "max_landed_sample_age_us"),
)

COMPILER_FLAGS = ("-std=gnu++17", "-O1", "-Wall", "-Wextra", "-Werror")


def strip_comments(source):
    """Blank `//` and `/* */` comments, leaving string literals and line structure intact.

    A scan for a forbidden identifier has to read code, not prose: this gate's documentation exists
    to explain why Phase 3's bounds and entry points are *not* reused here, and a scan that forbade
    the word outright would make deleting the explanation the cheapest way to pass it.
    """
    out = []
    index, length = 0, len(source)
    while index < length:
        char = source[index]
        if char == "/" and index + 1 < length and source[index + 1] == "/":
            while index < length and source[index] != "\n":
                out.append(" ")
                index += 1
        elif char == "/" and index + 1 < length and source[index + 1] == "*":
            while index < length and not (source[index] == "*" and index + 1 < length
                                          and source[index + 1] == "/"):
                out.append("\n" if source[index] == "\n" else " ")
                index += 1
            out.extend("  ")
            index += 2
        elif char in "\"'":
            quote, out = char, out + [char]
            index += 1
            while index < length and source[index] != quote:
                if source[index] == "\\":
                    out.append(source[index])
                    index += 1
                out.append(source[index] if index < length else "")
                index += 1
            out.append(quote)
            index += 1
        else:
            out.append(char)
            index += 1
    return "".join(out)


def compile_harness(work_dir, runway_include=RUNWAY_DIR, evidence_source=EVIDENCE_SOURCE, timeout=600):
    """Compile the harness against a (possibly mutated) gate. Rebuilt every run, never cached.

    A cached binary would let these tests pass against source that no longer exists, which is the
    failure mode the suite exists to prevent.
    """
    binary = Path(work_dir) / "phase5_evidence_admission"
    return subprocess.run(
        ["g++", *COMPILER_FLAGS, "-I", str(runway_include), "-o", str(binary),
         str(HARNESS_SOURCE), str(evidence_source)],
        cwd=str(REPO_ROOT), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout,
    ), binary


def build_and_run_harness(timeout_seconds=600):
    with tempfile.TemporaryDirectory(prefix="phase5_evidence_") as work_dir:
        compile_result, binary = compile_harness(work_dir, timeout=timeout_seconds)
        if compile_result.returncode != 0:
            raise AssertionError(
                "the Phase 5 admission harness did not compile against the production gate:\n"
                + compile_result.stdout.decode("utf-8", "replace")
            )
        return subprocess.run(
            [str(binary)], cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout_seconds,
        )


def parse(output):
    observations, values, summary = {}, {}, None
    for line in output.splitlines():
        stripped = line.strip()
        match = CHECK_LINE.match(stripped)
        if match:
            observations[match.group("name")] = (
                match.group("verdict") == "PASS", match.group("detail") or "")
            continue
        match = VALUE_LINE.match(stripped)
        if match:
            values[match.group("name")] = float(match.group("value"))
            continue
        match = SUMMARY_LINE.match(stripped)
        if match:
            summary = (int(match.group("checks")), int(match.group("failures")))
    return observations, values, summary


def run_mutant(work_dir, target, old, new, timeout=600):
    """Copy the gate into `work_dir`, apply one exact substitution, and build and run it there.

    The mutated header is placed first on the include path. The harness lives in `test/`, which holds
    no copy of the header, so both the harness and the mutated `.cpp` resolve `"Phase5Evidence.h"` to
    the mutant. The include order is what makes a header mutation observable at all.
    """
    work = Path(work_dir)
    for name in ("Phase5Evidence.h", "Phase5Evidence.cpp"):
        shutil.copy(RUNWAY_DIR / name, work / name)
    path = work / target
    text = path.read_text(encoding="utf-8")
    if text.count(old) != 1:
        raise AssertionError(
            f"the mutation anchor for {target!r} appears {text.count(old)} times, not once; the "
            f"rule it targets has moved and this mutation no longer proves anything:\n  {old!r}"
        )
    path.write_text(text.replace(old, new), encoding="utf-8")
    compile_result, binary = compile_harness(work, runway_include=work, evidence_source=work / "Phase5Evidence.cpp",
                                             timeout=timeout)
    if compile_result.returncode != 0:
        raise AssertionError(
            "the mutant did not compile, so it proves nothing about the checks; a mutant has to be a "
            "plausible implementation:\n" + compile_result.stdout.decode("utf-8", "replace")
        )
    return subprocess.run([str(binary)], cwd=str(REPO_ROOT), stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, timeout=timeout)


class Phase5EvidenceAdmissionTest(unittest.TestCase):
    """Behavioural snapshot of the post-landed evidence admission gate."""

    @classmethod
    def setUpClass(cls):
        cls.harness = build_and_run_harness()
        cls.output = cls.harness.stdout.decode("utf-8", "replace")
        cls.observations, cls.values, cls.summary = parse(cls.output)
        if cls.summary is None:
            raise AssertionError("the admission harness printed no SUMMARY line:\n" + cls.output)

    def test_harness_exited_cleanly(self):
        self.assertEqual(self.harness.returncode, 0,
                         "the admission harness exited non-zero:\n" + self.output)

    def test_every_admission_check_passed(self):
        _, failures = self.summary
        failed = sorted(name for name, (ok, _) in self.observations.items() if not ok)
        self.assertEqual(failures, 0, "admission checks failed: %s\n%s" % (failed, self.output))

    def test_the_declared_and_emitted_check_sets_are_identical(self):
        declared = {name for names in EXPECTED_CHECKS.values() for name in names}
        self.assertEqual(declared, set(self.observations),
                         "the admission harness no longer emits the declared checks")

    def test_every_admission_claim_has_coverage(self):
        for claim, names in EXPECTED_CHECKS.items():
            with self.subTest(claim=claim):
                self.assertTrue(names, "no observations declared for " + claim)

    def test_the_counts_are_measured_not_assumed(self):
        """The claims that are about *how much* rather than *whether*."""
        missing = sorted(set(REQUIRED_VALUES) - set(self.values))
        self.assertEqual(missing, [], "the harness stopped publishing: %s" % missing)
        for key, expected in REQUIRED_VALUES.items():
            with self.subTest(value=key):
                self.assertAlmostEqual(
                    self.values[key], expected, places=6,
                    msg=f"{key} moved; the evidence for that claim is now a different measurement")

    def test_the_gates_constants_are_pinned_to_their_documented_values(self):
        """What the harness cannot check about itself, because every bound is derived from it.

        An admission gate that admitted a 2 s lease would compute its own refusal boundary at 2 s and
        agree with itself on every check in the harness. The bound is only a bound if something
        outside the gate holds it, and this is that something.
        """
        missing = sorted(set(PINNED_CONSTANTS) - set(self.values))
        self.assertEqual(missing, [], "the harness stopped publishing: %s" % missing)
        for key, expected in PINNED_CONSTANTS.items():
            with self.subTest(constant=key):
                self.assertAlmostEqual(
                    self.values[key], expected, places=6,
                    msg=f"{key} moved. If that is intended, it is a change to the Phase 5 wire contract "
                        "and the bridge, the message and this pin have to move together.")

    def test_every_declared_reason_is_reachable(self):
        """A refusal code nothing can produce is a condition an operator can never see.

        `REASON_BOOT_MISMATCH` was exactly that: declared in the enum, but no input reached it,
        because the record's boot identity is checked by the caller and the message's is
        `REASON_BOOT_NONCE`. The harness drives every scenario and reports which codes it observed as
        a bitmask; the names come from the message the operator actually reads, so this compares the
        two surfaces rather than the gate against itself.
        """
        declared = self._enum_codes(STATUS_MSG, r"\bREASON_([A-Z_]+) = (\d+)")
        named = {code: name for name, code in declared.items() if name != "NONE"}
        self.assertEqual(len(named), self.values["declared_reasons"],
                         "the status message and the harness disagree about how many refusal codes "
                         "there are; the message names them, the harness drives them")
        self.assertEqual(sorted(named), list(range(1, len(named) + 1)),
                         "the refusal codes are no longer a contiguous range from 1, so a bitmask "
                         "comparison would silently skip one")

        observed = int(self.values["reasons_observed_bitmask"])
        produced = {code for code in named if observed >> code & 1}
        self.assertEqual(
            set(named), produced,
            "a refusal code declared in the status message was never produced by any scenario, so "
            "the operator is told to look for a condition that cannot occur; missing="
            f"{sorted(named[code] for code in set(named) - produced)}",
        )
        self.assertEqual(self.values["reachable_reasons"], len(produced))

    # --- the gate is wired to the mode manager, not merely available --------------------------

    def test_the_gate_is_part_of_the_runway_takeoff_library(self):
        """Compiling it in is what makes it reachable from the mode manager."""
        self.assertIn("Phase5Evidence.cpp", RUNWAY_CMAKE.read_text(encoding="utf-8"),
                      "Phase5Evidence.cpp is not built into the runway_takeoff library, so no "
                      "production caller can link the gate")

    def test_the_gate_remains_host_compilable(self):
        """Its include set is why the policy can be executed off-target, so it is pinned."""
        found = set(re.findall(r'^\s*#\s*include\s+(<[^>]+>|"[^"]+")',
                               EVIDENCE_HEADER.read_text(encoding="utf-8")
                               + EVIDENCE_SOURCE.read_text(encoding="utf-8"),
                               flags=re.MULTILINE))
        self.assertEqual(PERMITTED_INCLUDES, found,
                         "the gate gained an include that makes it unusable off-target")

    def test_the_harness_pulls_in_nothing_beyond_the_gate(self):
        """A harness that reached for uORB would be testing a different program's behaviour."""
        found = set(re.findall(r'^\s*#\s*include\s+(<[^>]+>|"[^"]+")',
                               HARNESS_SOURCE.read_text(encoding="utf-8"), flags=re.MULTILINE))
        self.assertEqual(HARNESS_PERMITTED_INCLUDES, found,
                         "the harness includes something outside the pinned set")

    def test_the_mode_manager_drives_the_gate_and_publishes_its_verdict(self):
        """The gate is only an admission gate if the manager asks it, every cycle.

        Three things have to hold at the call site, and each has failed in some version of this
        design: the verdict's evidence fields -- not a locally recomputed condition -- are what reach
        the arbiter; the receive stamp is PX4's own, because that is the clock the lease is measured
        on; and the verdict is published so an operator can see a refusal rather than infer it from
        silence.
        """
        source = MODE_MANAGER_SOURCE.read_text(encoding="utf-8")
        self.assertIn("Phase5Evidence::evaluate(", source,
                      "the mode manager never evaluates the admission gate")
        self.assertIn("Phase5Evidence::Inputs admission", source,
                      "the mode manager does not build the gate's inputs from the topic")
        self.assertIn("admission.receive_time_us = evidence.timestamp;", source,
                      "the receive stamp is not the receiver's own hrt stamp, so the lease is not "
                      "measured on PX4's clock")
        for field in ("evidence_fresh", "evidence_valid", "evidence_session_matches"):
            with self.subTest(field=field):
                self.assertIn(f"inputs.{field} = ", source,
                              f"the arbiter's {field} is not fed from the gate's verdict")
        self.assertIn("publish_phase5_landing_evidence_status", source,
                      "the gate's verdict is computed but never published, so a refusal is "
                      "indistinguishable from silence")

        # The status is a copy of the verdict, field for field. Nothing is recomputed: a manager that
        # re-derived eligibility for the topic could tell the bridge one thing and act on another,
        # and the bridge has no way to discover the disagreement.
        for field in ("acknowledgment", "state", "reason", "landing_eligible",
                      "accepted_sender_session_id", "accepted_sequence"):
            with self.subTest(published=field):
                self.assertIn(f"status.{field} = _phase5_evidence_verdict.{field};", source,
                              f"the published {field} is not simply the gate's verdict; a "
                              "recomputed field is a second answer to a question already answered")

    # --- the code the operator reads is the code the gate produced ----------------------------

    def test_the_status_message_mirrors_every_reason_code(self):
        """The refusal codes are copied verbatim into the topic, so a drift misinforms the operator.

        A code that shifts by one makes PX4 report a refusal the operator decodes as a different one,
        which is worse than reporting nothing: it is a wrong answer that looks like a right one.
        """
        self.assertEqual(self._enum_codes(EVIDENCE_HEADER, r"\bREASON_([A-Z_]+) = (\d+)"),
                         self._enum_codes(STATUS_MSG, r"\bREASON_([A-Z_]+) = (\d+)"),
                         "the status message no longer mirrors the gate's refusal codes")
        for enum, pattern in (("ACK", r"\bACK_([A-Z_]+) = (\d+)"), ("STATE", r"\bSTATE_([A-Z_]+) = (\d+)")):
            with self.subTest(enum=enum):
                self.assertEqual(self._enum_codes(EVIDENCE_HEADER, pattern),
                                 self._enum_codes(STATUS_MSG, pattern),
                                 f"the status message no longer mirrors the gate's {enum} codes")

    def test_the_gate_reports_exactly_the_fields_the_arbiter_consumes(self):
        """The gate hands the arbiter four booleans and a heading, and nothing else.

        The split is deliberate: the arbiter owns "what does freshness mean", the gate owns "is this
        message admissible". A verdict that grew a setpoint or a target would be a second steering
        decision forming outside the wheel controller.

        The verdict now also carries three fields the *operator-facing* rollout status reads. They
        are the gate's own latch restated -- a quality code over the same four booleans, and the
        lease's two instants -- and they are pinned as a second, disjoint set rather than folded into
        the first. That keeps "the arbiter's inputs did not move" a claim this test still makes
        instead of one it stopped making, and it still fails on any field outside the two sets: a
        new field is either a new arbiter input or an observation nobody has reviewed, and both
        should stop here.
        """
        source = EVIDENCE_SOURCE.read_text(encoding="utf-8")
        verdict = source[source.index("Verdict Phase5Evidence::evaluate"):source.index("} // namespace")]
        assigned = set(re.findall(r"verdict\.([a-z_]+)\s*=", verdict))

        arbiter_inputs = {
            "landing_eligible", "state", "acknowledgment", "reason", "accepted_sender_session_id",
            "accepted_sequence", "evidence_received", "evidence_fresh", "evidence_valid",
            "evidence_session_matches", "evidence_heading_rad_ned",
        }

        # Read by `FixedWingModeManager::publish_phase5_rollout_status` and by nothing else. None of
        # them is a setpoint, a target or a command, and `Phase5Rollout::Inputs` declares no member
        # for any of them.
        observation_fields = {"vision_quality", "vision_sample_us", "vision_expires_us"}

        self.assertEqual(arbiter_inputs, assigned & arbiter_inputs,
                         "the verdict lost an arbiter input; the arbiter contract moved with it")
        self.assertEqual(observation_fields, assigned - arbiter_inputs,
                         "the verdict grew or lost a field; a field outside the two named sets is "
                         "either a new arbiter input or an observation nobody has reviewed")

    def test_the_protocol_version_is_declared_once_per_side(self):
        """One wire version, stated by the message and by the gate. A drift refuses every message.

        Fail-closed, but silent -- in the field it looks like a dead link rather than a version skew.
        """
        version = int(self.values["protocol_version"])
        self.assertIn(f"kProtocolVersion = {version}", EVIDENCE_HEADER.read_text(encoding="utf-8"))
        self.assertIn(f"PROTOCOL_VERSION = {version}", EVIDENCE_MSG.read_text(encoding="utf-8"))
        self.assertIn(f"PROTOCOL_VERSION = {version}", STATUS_MSG.read_text(encoding="utf-8"))

    def test_the_gate_does_not_reach_into_phase3(self):
        """Phase 5's admission rules are its own; Phase 3's are not to be copied or called.

        The airborne latch, the lease bound and the message-integrity checks are the ones this change
        was authorised to add. Phase 3's *visual judgement* rules -- the calibrated sign, the edge
        risk, the queued authorization -- describe a pre-takeoff decision and have no meaning on a
        rollout. Naming any of them here would be reusing a rule outside the situation it was derived
        for, and calling Phase 3's entry point would put two owners on one wheel.

        Comments are stripped first. The gate's own documentation has to be able to say *why* these
        bounds are not `GroundAlignment`'s, and a scan that forbade the word would make deleting the
        explanation the cheapest way to pass.
        """
        source = strip_comments(EVIDENCE_SOURCE.read_text(encoding="utf-8")
                                + EVIDENCE_HEADER.read_text(encoding="utf-8"))
        for forbidden in ("GroundAlignment", "ground_alignment_request", "acceptRequest",
                          "semantic_reference", "sign_declaration", "lateral_edge_risk",
                          "visual_aligned_candidate", "edge_recovery_authorized",
                          "requested_authorization", "SEMANTIC_REFERENCE_", "SIGN_DECLARATION_",
                          "LATERAL_EDGE_RISK_"):
            with self.subTest(forbidden=forbidden):
                self.assertNotIn(forbidden, source,
                                 "the Phase 5 gate names a Phase 3 rule or entry point")

    @staticmethod
    def _enum_codes(path, pattern):
        return {name: int(value) for name, value in re.findall(pattern, path.read_text(encoding="utf-8"))}


class Phase5EvidenceMutationTest(unittest.TestCase):
    """Every rule the harness claims to check, checked by breaking it.

    A passing check proves nothing on its own: it can pass because the rule holds, or because the
    scenario never reached the branch, or because an earlier refusal masked it. Compiling a mutant
    that breaks exactly one rule and requiring the harness to fail is what separates those. The
    mutated source is written to a temporary directory and never touches the repository.
    """

    def _assert_mutant_is_caught(self, name, target, old, new):
        with tempfile.TemporaryDirectory(prefix=f"phase5_mut_{name}_") as work_dir:
            result = run_mutant(work_dir, target, old, new)
        output = result.stdout.decode("utf-8", "replace")
        failed = [line.split()[1] for line in output.splitlines()
                  if line.startswith("CHECK") and " FAIL" in line]
        self.assertNotEqual(
            result.returncode, 0,
            f"the gate with {name} mutated still passed every check, so no check in this suite is "
            f"actually testing that rule:\n{output}"
        )
        self.assertTrue(failed, f"the {name} mutant failed with no failing check named:\n{output}")
        return failed

    def test_the_airborne_requirement_is_load_bearing(self):
        self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[0])

    def test_the_duplicate_guard_is_load_bearing(self):
        self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[1])

    def test_the_lease_anchor_is_load_bearing(self):
        self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[2])

    def test_the_sequence_floor_is_load_bearing(self):
        self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[3])

    def test_the_session_reset_is_load_bearing(self):
        self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[4])

    def test_the_ttl_refusal_is_load_bearing(self):
        self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[5])

    def test_the_closed_heading_interval_is_load_bearing(self):
        self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[6])

    def test_the_landed_sample_age_is_load_bearing(self):
        failed = self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[7])
        # Not merely "something failed": the check that has to catch a land estimate nobody is still
        # producing is the one that says so, or the suite is reporting the wrong condition.
        self.assertIn("a_stale_landed_flag_is_not_eligible", failed)

    def test_the_window_boundary_is_load_bearing(self):
        failed = self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[8])
        # The check that has to catch an uncompared boundary is the one that says a queued message
        # was admitted, not merely "something failed".
        self.assertIn("evidence_queued_before_the_window_is_refused", failed)

    def test_the_window_lasting_the_whole_flight_is_load_bearing(self):
        failed = self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[9])
        # Re-opening the floor on every touchdown is caught by the bounce scenario, and by the
        # message it refuses there -- that message is the one the end-to-end chain requires admitted.
        self.assertIn("a_bounce_does_not_re_open_the_window", failed)
        self.assertIn("a_message_from_this_flights_window_survives_a_bounce", failed)

    def test_the_live_landed_sample_latching_the_takeoff_is_load_bearing(self):
        failed = self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[10])
        # Not merely "something failed": the check that has to catch a takeoff latched from a sample
        # nobody is still producing is the one that says the latch was set, and the one that says the
        # landing after it was admitted anyway.
        self.assertIn("a_stale_false_sample_does_not_latch_the_takeoff", failed)
        self.assertIn("a_fresh_landed_true_after_a_stale_false_is_not_eligible", failed)

    def test_the_sample_belonging_to_this_flight_is_load_bearing(self):
        failed = self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[11])
        # The latch is what the check has to name: a fresh sample from the flight before makes the
        # gate believe this flight took off, and only the latch's own state says so.
        self.assertIn("a_false_sample_from_the_flight_before_does_not_latch_the_takeoff", failed)

    def test_the_flights_own_first_instant_is_load_bearing(self):
        failed = self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[12])
        # An exclusive comparison refuses the sample read on the cycle the flight appeared, so the
        # gate never sees any flight leave at all -- named by the boundary check and by the
        # end-to-end control that requires a live takeoff still to be admitted.
        self.assertIn("a_false_sample_stamped_at_this_flights_first_instant_still_latches_the_takeoff",
                      failed)
        self.assertIn("a_takeoff_seen_through_a_live_sample_is_still_admitted", failed)

    def test_the_inclusive_age_bound_is_load_bearing(self):
        failed = self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[13])
        # Both readings of the same bound, because they share the helper: the landed=true path and
        # the latch must agree on which microsecond is the last live one.
        self.assertIn("a_landed_sample_exactly_at_the_bound_is_still_live", failed)
        self.assertIn("a_false_sample_exactly_at_the_age_bound_still_latches_the_takeoff", failed)

    def test_the_recorded_flight_start_is_load_bearing(self):
        failed = self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[14])
        # Only the hand-built state names this one. Every scenario that goes through `evaluate` records
        # a start on its first cycle, so the guard's own case -- a session key present with no reading
        # of when the flight began -- can only be built by setting the state directly, and that is the
        # check that has to fail when the guard is written on the instant alone.
        self.assertIn("a_false_sample_cannot_latch_a_flight_whose_start_was_never_recorded", failed)

    def test_the_stamp_being_a_reading_is_load_bearing(self):
        failed = self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[15])
        # Only the latch scenario builds the sample that names this clause: the landed=true reader
        # refuses an absent stamp at a point where the age bound has already run out, so it would go
        # on passing with the clause deleted. The check that has to fail is the one whose flight is
        # opened at the clock's origin, where the clause is the only thing left refusing the sample.
        self.assertIn("a_false_sample_with_no_stamp_cannot_latch_the_takeoff", failed)

    def test_the_stamp_being_behind_the_clock_is_load_bearing(self):
        failed = self._assert_mutant_is_caught(*BEHAVIOURAL_MUTATIONS[16])
        # Likewise reachable only through the wrapped age: every other future stamp is refused by the
        # freshness clause whether or not this comparison is there.
        self.assertIn("a_false_sample_stamped_beyond_the_clock_cannot_latch_the_takeoff", failed)

    def test_every_behavioural_mutation_is_covered_by_a_test(self):
        covered = {name for name in dir(self) if name.startswith("test_")}
        self.assertEqual(len(BEHAVIOURAL_MUTATIONS), 17,
                         "a mutation was added without a test to run it")
        self.assertEqual(
            len([name for name in covered if name.endswith("_is_load_bearing")]),
            len(BEHAVIOURAL_MUTATIONS),
        )

    def test_a_moved_constant_is_caught_by_the_pin_and_not_by_the_harness(self):
        """The honest limit of this suite, asserted rather than left as a surprise.

        The harness derives every admission boundary from the gate's own constant, so a mutant that
        moves a constant agrees with itself and passes. That is not a defect in the harness -- it is
        why the constants are pinned above, and this test is what keeps anyone from deleting those
        pins on the grounds that the harness already covers them.
        """
        for name, target, old, new, key in CONSTANT_MUTATIONS:
            with self.subTest(constant=name):
                with tempfile.TemporaryDirectory(prefix=f"phase5_cmut_{name}_") as work_dir:
                    result = run_mutant(work_dir, target, old, new)
                _, values, _ = parse(result.stdout.decode("utf-8", "replace"))
                self.assertIn(key, values, f"the {name} mutant published no {key} observation")
                self.assertNotAlmostEqual(
                    values[key], PINNED_CONSTANTS[key], places=6,
                    msg=f"moving {name} did not change the published {key}, so the pin is not "
                        "reading what it claims to read",
                )


if __name__ == "__main__":
    unittest.main()
