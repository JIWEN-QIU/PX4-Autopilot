"""Phase 5 Navigator landing-binding integration tests.

The two suites next to this module prove the landing geometry is *coherent* (the snapshot suite) and
that it agrees with the firmware's own expressions (the native-conformance suite). Neither of them
proves the geometry is **reached**. Both could pass with `LandingGeometry::derive()` and
`Phase5MissionOverlay::apply()` deleted from the navigator: the derivation would still be correct, and
the mission the vehicle flies would still be the uploaded one.

This module closes that gap. It builds and runs
`phase5_navigator_landing_binding_harness.cpp`, which links the production navigator **unmodified** --
`Mission`, `MissionBase`, `MissionBlock`, `NavigatorMode`, `DatamanClient`, `lib/geo` and the four
`runway_takeoff` translation units -- and drives them through `NavigatorMode::run(bool)`, the same
entry point `Navigator::run()` calls. Nothing about the landing decision is supplied by the harness:
it publishes the mission, the estimator captures, the parameter declarations and the vehicle topics a
running PX4 would publish, and then every decision under test -- which item is current, when the
loiter is finished, what the tangent exit is, what the effective targets are, whether the release is
held -- is made by the production sources.

What this suite therefore settles, and the two other suites cannot:

  * the uploaded mission is transformed by the plan that was actually derived from the accepted
    session record, at the mission-item boundary, before setpoint conversion;
  * PX4's *own* reach test and tangent rewrite carry the loiter to its exit, and at LAND activation
    `pos_sp_triplet->previous` is the effective tangent and `->current` is the effective land target,
    for both orbit directions;
  * the stored mission, the mission indices, the uploaded radius, direction and altitudes, and the
    unrelated items are untouched by that transformation;
  * a refused geometry leaves an inspectable, reason-carrying status and *cannot* fall through to the
    uploaded landing target, and the ground-release gate holds the vehicle.

The generated PX4 headers this build needs -- the uORB topic headers and sources, the event metadata,
and the parameter table -- are produced by PX4's own generators from the sources in this tree, in
about two seconds. The firmware build tree is deliberately *not* used: it lags the source (it has no
`phase5_landing_target.h` and no `P5G_*` parameters), and a suite that reads a stale build tree would
pass while testing firmware that no longer exists.

This module must never start a simulator: it compiles and runs host code only.
"""

import re
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"
TEST_DIR = Path(__file__).resolve().parent

SRC_DIR = PX4_DIR / "src"
RUNWAY_DIR = SRC_DIR / "modules" / "fw_mode_manager" / "runway_takeoff"
MANAGER_DIR = SRC_DIR / "modules" / "fw_mode_manager"
NAVIGATOR_DIR = SRC_DIR / "modules" / "navigator"
HARNESS_SOURCE = TEST_DIR / "phase5_navigator_landing_binding_harness.cpp"

MISSION_CPP = NAVIGATOR_DIR / "mission.cpp"
MISSION_BASE_CPP = NAVIGATOR_DIR / "mission_base.cpp"
MISSION_BLOCK_CPP = NAVIGATOR_DIR / "mission_block.cpp"
NAVIGATOR_MODE_CPP = NAVIGATOR_DIR / "navigator_mode.cpp"
FW_MODE_MANAGER_CPP = SRC_DIR / "modules" / "fw_mode_manager" / "FixedWingModeManager.cpp"
PLAN_H = RUNWAY_DIR / "Phase5LandingPlan.h"

CHECK_LINE = re.compile(r"^CHECK (?P<name>\S+) (?P<verdict>PASS|FAIL)(?: (?P<detail>.*))?$")
SUMMARY_LINE = re.compile(r"^SUMMARY checks=(?P<checks>\d+) failures=(?P<failures>\d+)$")
MARK_LINE = re.compile(r"^HARNESS (?P<name>\S+)$")

# `px4_platform_common/defines.h` transitively includes the *generated* `px4_boardconfig.h`, which
# only exists after a firmware build. This module exists to run without one, so the macros the POSIX
# build actually needs are supplied by a stub written into the temporary directory. Nothing else
# about the build is synthetic: every production source is compiled unmodified.
WORK_QUEUE_MANAGER_HPP = (PX4_DIR / "platforms" / "common" / "include" / "px4_platform_common"
                          / "px4_work_queue" / "WorkQueueManager.hpp")
WORK_QUEUE_CONFIG_RE = re.compile(r"\bCONFIG_WQ_[A-Z0-9_]+\b")


def boardconfig_stub():
    """Build the board-config stub from this tree rather than from a firmware build tree.

    The work-queue block is what linking `FixedWingModeManager.cpp` newly needs: it is a
    `px4::WorkItem`, so its header reaches `WorkQueueManager.hpp`, whose `wq_configurations`
    constants are initialised from the KConfig-generated `CONFIG_WQ_*` symbols. The symbol list is
    read out of that header instead of being copied from a build tree, so it cannot go stale when
    PX4 adds a queue.

    Every value is zero, and that is a statement rather than a shortcut: `wq_config_t` is only ever
    *declared* here. Nothing in this build constructs a `WorkQueue`, the harness's own `WorkItem`
    stub leaves `_wq` null so `ScheduleNow()` is a deliberate no-op, and `Run()` is called directly
    on the calling thread. No `wq_config_t` is ever read, so its numbers are not a configuration of
    anything.
    """
    if not WORK_QUEUE_MANAGER_HPP.exists():
        raise AssertionError("the work-queue header the stub is derived from is missing: %s"
                             % WORK_QUEUE_MANAGER_HPP)
    macros = sorted(set(WORK_QUEUE_CONFIG_RE.findall(
        WORK_QUEUE_MANAGER_HPP.read_text(encoding="utf-8"))))
    if not macros:
        raise AssertionError("no CONFIG_WQ_* symbols found in %s" % WORK_QUEUE_MANAGER_HPP)
    lines = ["#define CONFIG_PLATFORM_POSIX 1"]
    lines.extend("#define %s 0" % macro for macro in macros)
    return "\n".join(lines) + "\n"

# --- The observation contract ------------------------------------------------------------------
#
# The harness emits one `CHECK <name> PASS|FAIL <detail>` line per observation. The names are built
# from a scenario label and a suffix, and the suffix sets are shared, so the contract is stated once
# per suffix set and expanded here. `tests_...` below asserts the union of what is declared equals
# exactly what was emitted, so deleting a scenario, renaming a check or dropping a claim from the
# harness all fail here rather than silently shrinking coverage.

# Armed in every scenario: the declaration parameters reached the parameter store. This is the
# adapter's input side, and a scenario that failed here would be testing a different declaration set
# than the one it declared.
PARAM_SUFFIXES = (
    "param_enable_present",
    "param_runway_declared_present",
    "param_runway_anchor_latitude_present",
    "param_runway_anchor_longitude_present",
    "param_runway_heading_present",
    "param_runway_length_present",
    "param_runway_width_present",
    "param_runway_lateral_margin_present",
    "param_runway_longitudinal_margin_present",
    "param_runway_rollout_present",
    "param_clearance_declared_present",
    "param_clearance_elevation_present",
    "param_clearance_zone_present",
    "param_clearance_required_present",
    "param_limits_declared_present",
    "param_limits_separation_present",
    "param_limits_approach_present",
    "param_fw_lnd_ang_present",
)

# The claims an accepted plan makes about itself: the identity `t = (P - A) . d` and `F = P - t d`,
# the preserved upload, the derived scalars, and the two WGS84 round trips.
GEOMETRY_SUFFIXES = (
    "valid",
    "reason_none",
    "locked",
    "indices",
    "enabled",
    "pattern_present",
    "uploaded_loiter_echoed",
    "uploaded_land_echoed",
    "radius_preserved",
    "direction_from_radius_sign",
    "altitudes_preserved",
    "exit_flags",
    "approach_length",
    "approach_height",
    "glideslope_is_height_over_length",
    "glideslope_within_fw_lnd_ang",
    "approach_bearing",
    "course_error_zero",
    "runway_heading_error_zero",
    "perpendicular_offset_zero",
    "along_track_matches_handoff",
    "land_local_matches_planar",
    "land_wgs84_roundtrip",
    "center_local_matches_planar",
    "center_wgs84_roundtrip",
    "tangent_local_matches_planar",
    "tangent_wgs84_roundtrip",
    "tangent_to_land_course_is_handoff_heading",
    "land_inside_runway",
    "rollout_available",
    "rollout_meets_declared",
)

# What only a *driven* mission can say: the navigator's own setpoints and the native advance.
DRIVE_SUFFIXES = (
    "loiter_seq_is_uploaded_index",
    "loiter_setpoint_type",
    "loiter_setpoint_is_effective_center",
    "loiter_setpoint_not_uploaded",
    "loiter_radius_on_setpoint",
    "loiter_direction_on_setpoint",
    "loiter_next_type_is_land",
    "loiter_next_is_effective_land",
    "loiter_next_not_uploaded_land",
    "loiter_reached_natively",
    "land_seq_after_native_advance",
    "land_current_is_effective_land",
    "land_current_type",
    "previous_valid",
    "previous_is_native_tangent",
    "previous_is_not_the_land_target",
    "land_next_is_unrelated_item",
    "stored_mission_readable",
    "stored_loiter_item_unchanged",
    "stored_land_item_unchanged",
    "unrelated_item_unchanged",
    "loiter_moved",
    "land_moved",
)

# A refusal, driven through `Mission::on_inactive()` -- the seam that runs before ground release.
REFUSAL_SUFFIXES = (
    "published",
    "reason",
    "not_valid",
    "not_locked",
    "no_effective_target",
    "no_derived_scalars",
    "uploaded_still_reported",
    "index_reporting",
    "ground_release_blocked",
)

REFUSAL_FLIGHT_SUFFIXES = (
    "reason",
    "not_valid",
    "not_locked",
    "refused",
    "triplet_withdrawn",
    "setpoint_is_not_the_uploaded_pattern",
    "effective_target_absent",
    "never_advances_to_land",
    "stored_loiter_unchanged",
    "ground_release_blocked",
)

GROUND_RELEASE_FUNCTION_SUFFIXES = (
    "enabled_available_valid_not_blocked",
    "enabled_available_invalid_blocked",
    "enabled_unavailable_valid_blocked",
    "enabled_unavailable_invalid_blocked",
    "disabled_never_blocked",
)

# The ground release as the mode manager performs it. The scenario above calls the gate as a
# function; these names are what the production caller did with the answer, observed by linking
# `FixedWingModeManager.cpp` into the harness and driving its `Run()`. The suffix set is the claim:
# a held release publishes neutral outputs, a released one hands the wheel over and initializes the
# takeoff, and each identity a verdict must name -- armed session, boot, upload -- is varied once.
MANAGER_RELEASE_SUFFIXES = (
    "param_runway_takeoff",
    "param_feature_enabled",
    "param_alignment_disabled",
    "no_verdict_holds_neutral",
    "no_verdict_alarms_pending",
    "session_opened",
    # The release handshake. A good geometry is necessary and not sufficient: the boundary asks
    # Commander, and the roll only begins on an answer to the transaction the request carried. These
    # four are the ask, the unanswered repeat, and the answer, in the order the boundary sees them.
    "matching_verdict_asks_commander",
    "request_names_this_flight",
    "unanswered_request_holds_neutral",
    "unanswered_request_repeats_transaction",
    "commander_answers",
    "matching_verdict_releases",
    "stale_verdict_holds_neutral",
    "stale_verdict_alarms_pending",
    "refused_verdict_holds_neutral",
    "refused_verdict_alarms_refused",
    "foreign_session_holds_neutral",
    "foreign_session_identity_alarms_pending",
    "foreign_boot_nonce_holds_neutral",
    "foreign_mission_holds_neutral",
    "foreign_identity_releases_again",
)

# The chain's other end, driven through the same real mode manager: what a normal mission completion
# does to the session the release above opened, and what an exit does to it. `Commander` commands
# `AUTO_LOITER` itself when an airborne mission runs out, so the first three names are the completion
# the chain must survive -- airborne, then across the landing transition -- and the rest are the
# endings it must not: an operator taking the vehicle out of the mission, a mission that failed, a
# completion observed from a state the mission was not in, a loiter that follows a completion the
# first one already answered, and a completion the next armed flight would otherwise inherit.
MANAGER_MISSION_SUFFIXES = (
    "param_runway_takeoff",
    "param_feature_enabled",
    "param_rollout",
    "param_alignment_disabled",
    "session_opened",
    "completion_keeps_the_session",
    "completion_records_no_exit_reason",
    "completion_keeps_the_rollout_identity",
    "completion_survives_the_landing_transition",
    # The ordering triple. The ending read while still in the mission and the ending read on the cycle
    # the loiter transition arrives are both this mission's own, and both keep the chain; a report
    # stamped after the entry is a departure and closes it; and a report stamped *at* the entry is the
    # boundary the comparison is strict about, so it closes it too.
    "a_completion_read_on_the_transition_cycle_is_still_this_missions",
    # And the same ending on the clock the module actually reads: the estimator's sample is published
    # before the navigator's result inside one iteration, so a chain test that ordered the completion
    # against *that sample* rather than against Commander's transition called every nominal ending an
    # exit. This is the case that separates the two clocks, and the only one that reddens if the loiter
    # stamp goes back to the cycle's sample.
    "a_completion_older_than_the_cycle_sample_is_still_this_missions",
    # And the other side of that correction: one completion answers the loiter that follows it, so a
    # second loiter in the same armed flight is a departure like any other and closes the chain. This
    # is the false-keep the carried stamp would produce, and it is checked here because the shape only
    # exists once the completion is carried across the transition at all.
    "a_second_loiter_is_not_answered_by_the_first_completion",
    "operator_exit_closes_the_session",
    "operator_exit_is_recorded_as_a_chain_exit",
    "failed_mission_is_not_a_completion",
    "a_completion_observed_outside_the_mission_is_not_one",
    "a_completion_stamped_at_the_transition_is_not_answered_by_it",
    "a_completion_does_not_survive_a_disarm",
)

# The producer's half of the LAND-leg go-around chain, driven through the real mode manager: the
# command on the transport decides the criterion PX4 publishes, and the criterion is what the
# navigator's own branch reads.
MANAGER_GO_AROUND_SUFFIXES = (
    "without_the_command_no_abort",
    "aborts_the_landing",
    "announces_the_operator_abort",
    "at_a_loiter_leaves_no_standing_abort",
)

# The mission flown with the opt-in off, read at the setpoints rather than at the predicate. The
# parameter block is the one every scenario arms, so those names come from the shared set; what this
# group adds is what a disabled mission *flies*: the uploaded loiter centre the navigator publishes,
# the effective centre it is not, the uploaded LAND item it flies towards, and the fact that the
# mission reaches that item instead of ending at a refusal.
DISABLED_FLIGHT_SUFFIXES = PARAM_SUFFIXES + (
    "target_enabled_false",
    "target_valid",
    "loiter_setpoint_is_the_uploaded_center",
    "loiter_setpoint_not_the_effective_center",
    "land_setpoint_is_the_uploaded_land",
    "proceeds_to_the_uploaded_land",
)

# The same landing pattern, but reached through a `NAV_CMD_CONDITION_GATE` the upload puts in front of
# it. The gate is a mission item with no position of its own, so `Mission::setActiveMissionItems()`
# takes a different branch for it -- one that converts the two items *behind* the gate instead of the
# current one. Those two items are the same two the geometry owns, so the same decision has to be taken
# there, and the same refusal has to hold. The suffix sets below are the claim: the accepted gate flies
# the effective targets, the refused gate holds instead of flying the uploaded ones, and in both the
# stored upload is untouched.
#
# The setpoint claims are shared between the two labels because they are one statement read from two
# sides: what the gate branch converted *is* the effective target, and *is not* the uploaded one. A
# single check of either half could be satisfied by a branch that converted nothing at all -- the
# triplet would then still hold whatever the previous cycle left -- so both halves are required.
GATE_SETPOINT_SUFFIXES = (
    "current_is_the_effective_loiter",
    "current_is_not_the_uploaded_loiter",
    "next_is_the_effective_land",
    "next_is_not_the_uploaded_land",
)

GATE_ACCEPTED_SUFFIXES = PARAM_SUFFIXES + (
    # The boundary acted at the gate, and the plan it acted on named the gate's two successors.
    "gate_is_the_current_item",
    "plan_accepted",
) + GATE_SETPOINT_SUFFIXES + (
    # The gate is PX4's own: the reach test advances past it, and the item it advances to still carries
    # the effective centre rather than the upload.
    "advances_past_the_gate",
    "loiter_item_still_carries_the_effective_centre",
    "stored_pattern_unchanged",
)

GATE_REFUSED_SUFFIXES = PARAM_SUFFIXES + (
    "gate_is_the_current_item",
    "refused",
    "effective_target_absent",
    # No land target was handed to the mission behind the gate either.
    "next_is_not_the_uploaded_land",
    "holds_at_the_boundary",
    "never_advances_to_land",
    "stored_pattern_unchanged",
)

# The two declaration states the ground-release scenario arms, and what each concludes. These are the
# one group the harness emits with no scenario prefix at all: each is a statement about a single
# arming of the parameter block, and there is no second run of it to be ambiguous with.
GROUND_RELEASE_SETUP_NAMES = (
    "disabled_publishes_inspectable_plan",
    "disabled_target_enabled_false",
    "disabled_not_blocked",
    "enabled_refused_is_blocked",
)

# The accepted plan, driven end to end, in both orbit directions, and the radius the scenario
# uploads. The radius is restated here because it is what the two mirrored orbit centres have to
# separate by, so a test that read it back from the harness would be checking the harness against
# itself.
ACCEPT_LABELS = ("accept_cw", "accept_ccw")
EXPECTED_LOITER_RADIUS_M = 100.0
# The same accepted shape at cardinal, oblique and wrap-crossing headings.
HEADING_LABELS = ("heading_090", "heading_137p5", "heading_neg170", "heading_350")

# Every refusal the derivation has to make, and the reason token the operator must be shown for it.
# The token is asserted against the `refuse_<case>_reason` observation's own detail line, so the
# reason is checked as reported rather than as intended.
REFUSAL_CASES = (
    ("pattern_absent", "pattern_absent"),
    ("runway_absent", "runway_geometry_absent"),
    ("clearance_absent", "clearance_absent"),
    ("limits_absent", "limits_absent"),
    ("session_invalid", "session_invalid"),
    ("pre_arm_invalid", "pre_arm_capture_invalid"),
    ("handoff_invalid", "handoff_capture_invalid"),
    ("frame_mixed", "origin_mismatch"),
    ("stale", "input_stale"),
    ("not_backward", "projection_not_backward"),
    ("too_short", "projection_too_short"),
    ("predecessor_unsupported", "predecessor_unsupported"),
    ("exit_xtrack_disabled", "loiter_exit_xtrack_disabled"),
    ("force_heading_disabled", "force_heading_disabled"),
    ("radius_zero", "loiter_radius_invalid"),
    ("approach_altitude", "approach_altitude_invalid"),
    ("glide_slope", "glide_slope_invalid"),
    ("approach_too_long", "approach_distance_unavailable"),
    ("exit_unreachable", "exit_course_unreachable"),
    ("runway_heading", "runway_heading_incompatible"),
    ("runway_margin", "runway_margin_invalid"),
    ("pre_arm_outside", "pre_arm_outside_runway"),
    ("rollout_short", "insufficient_rollout_distance"),
    ("clearance_invalid", "clearance_invalid"),
    ("clearance_violated", "clearance_violated"),
)


# --- The post-release fault branches ------------------------------------------------------------
#
# Everything above is about the geometry being *valid*: it is derived, refused, injected at the
# mission-item boundary and gated before release. None of it answers the aircraft that is already
# flying when the accepted geometry stops being attested, and the fault policy that does is only a
# behaviour if the navigator reaches it -- with the triplet, the vehicle status and the flight mode a
# real cycle would have.
#
# These labels are that wiring. The policy's own decisions are covered by
# `phase5_landing_fault_snapshot_test.py`, which runs it with no navigator at all; what is claimed
# here is that the navigator hands it the right inputs and acts on its verdict: the release is
# inhibited while the aircraft is on the ground, an airborne fault before LAND publishes a native
# reposition and reads the acknowledgement back, a LAND-leg fault before the flare asks for the
# native go-around, past the flare nothing is commanded and the limit is recorded, a refused plan and
# a disabled opt-in are out of scope, and a local-origin refresh is a refresh rather than a loss.
#
# The `hold` claim is stated once and read twice: the unconfirmed and confirmed runs are the same
# flight with a different PX4 answer, so the shared suffixes are the request and its command, and the
# two tails are what the watchdog concludes with and without a transition to observe.
FAULT_HOLD_REQUEST_SUFFIXES = (
    "action_is_request_hold",
    "phase_is_airborne",
    "fault_is_reported",
    "cause_is_the_session",
    "reposition_is_published",
    "reposition_switches_the_mode",
    # The floor the command holds at, read against the vehicle the command was computed for: a hold
    # below the aircraft asking to be held is a descent, which is the thing being prevented.
    "reposition_holds_at_a_floor_not_below_the_vehicle",
    # The fault must not move the geometry it faults about. A policy that "fixed" a lost attestation
    # by re-deriving would be flying a target nobody accepted.
    "accepted_targets_are_untouched",
)

FAULT_GROUND_SUFFIXES = (
    "accepted_before_the_loss",
    "phase_is_on_ground",
    "action_is_inhibit_release",
    "fault_is_reported",
    "cause_is_the_session",
    "severity_is_warning",
    "operator_not_required",
    "no_command_issued",
    "usable_now_is_false",
)

FAULT_GO_AROUND_SUFFIXES = (
    "mission_is_on_the_land_leg",
    "phase_is_land_active",
    "action_is_request_go_around",
    "go_around_is_published",
    # The command is the native go-around, not the generic reposition: PX4's own abort is what keeps
    # the mission, the RTL and the manual paths intact, and a reposition would be a competing
    # airborne setpoint.
    "go_around_is_not_a_reposition",
    # Reaching PX4 is not the same as PX4 having acted, and this run has no acknowledgement.
    "go_around_is_not_reported_as_confirmed",
    "go_around_before_the_flare_is_not_the_point_of_no_return",
    # The command satisfies the precondition PX4's own handler decides on, evaluated by the production
    # function the handler calls against the flight the navigator is flying -- and the same function
    # says a go-around one setpoint earlier would not.
    "go_around_is_a_command_px4_aborts_on",
    "go_around_at_a_loiter_is_not_an_abort",
)

FAULT_FLARE_SUFFIXES = (
    "phase_is_flaring",
    "action_keeps_the_native_landing",
    "point_of_no_return_is_recorded",
    "point_of_no_return_is_the_reason",
    "severity_is_critical",
    "operator_is_required",
    "no_abort_is_commanded_past_the_flare",
)

FAULT_REFUSED_SUFFIXES = (
    "refused_plan_was_refused",
    "refused_plan_was_watched_while_running",
    "refused_plan_never_faults",
    "refused_plan_is_never_commanded",
    "refused_plan_has_no_accepted_geometry",
    "refused_plan_still_reports_the_pattern",
)

FAULT_ORIGIN_REFRESH_SUFFIXES = (
    "refresh_does_not_fault",
    "refresh_does_not_command",
    "refresh_keeps_the_flight_usable",
    "refresh_starts_in_the_captured_frame",
    "refresh_locks_the_accepted_wgs84_targets",
    "refresh_reports_the_refreshed_frame",
    "refresh_reprojects_the_published_targets",
    "refresh_moves_the_published_local_pair",
)

# The identity the plan was derived under moving while the plan is locked. The two in-flight runs are
# the same flight with a different identity replaced -- the armed session in one, the uploaded mission
# in the other -- so they share their suffixes; the ground run is the control that keeps them from
# being satisfied by a navigator that never drops the lock.
FAULT_IDENTITY_IN_FLIGHT_SUFFIXES = (
    "accepted_before_the_loss",
    "fault_is_reported",
    # What is reported is the identity that moved rather than the geometry: nothing about the
    # derivation's inputs changed, and a verdict naming the target would describe the wrong loss.
    "cause_is_the_mismatch",
    "action_is_request_hold",
    "phase_is_airborne",
    "usable_now_is_false",
    # The command reaches the vehicle rather than only the verdict reaching the topic.
    "reposition_is_published",
    # The geometry is not derived again, and the provenance published beside it still names the flight
    # the release was granted for. Restating that identity from the record that arrived is exactly how
    # the loss would become invisible on both topics at once.
    "accepted_targets_are_untouched",
    "the_target_still_names_the_flight",
)

FAULT_IDENTITY_GROUND_SUFFIXES = (
    "accepted_before_the_loss",
    # The new identity, with a locked plan behind it: a navigator that reset without deriving again, or
    # that derived and failed to re-lock, would leave the release gate holding a roll the operator has
    # asked for.
    "the_plan_is_derived_for_the_new_identity",
    "the_flight_stays_usable",
    # Nothing was lost, so nothing is answered: the alarm belongs to the in-flight runs, and firing it
    # here would train the operator to ignore it.
    "no_fault_from_the_new_identity",
    "no_command_from_the_new_identity",
)

FAULT_WATCHDOG_SUFFIXES = (
    "bound_is_readable",
    "bound_is_reported_back",
    "attempt_expires_and_retries",
    "attempts_are_bounded",
    "expiry_escalates_to_critical",
    "expiry_is_reported_as_a_timeout",
    "expiry_requires_the_operator",
    "expiry_does_not_claim_the_descent_was_prevented",
    "at_most_two_commands_published",
)


def _prefixed(label, suffixes):
    return {"%s_%s" % (label, suffix) for suffix in suffixes}


def expected_observations():
    """Every observation name the harness must emit, expanded from the contract above."""
    names = set()

    for label in ACCEPT_LABELS:
        names |= _prefixed(label, PARAM_SUFFIXES + GEOMETRY_SUFFIXES + DRIVE_SUFFIXES)

    for label in HEADING_LABELS:
        names |= _prefixed(label, PARAM_SUFFIXES + GEOMETRY_SUFFIXES)

    # A mission that already carries the validated pattern: the effective targets equal the upload,
    # and the geometry claims hold unchanged.
    names |= _prefixed("reupload", PARAM_SUFFIXES
                       + ("valid", "loiter_not_moved", "land_not_moved", "effective_equals_uploaded"))
    names |= _prefixed("reupload", {"geometry_" + suffix for suffix in GEOMETRY_SUFFIXES})

    for label, _token in REFUSAL_CASES:
        names |= _prefixed(label, PARAM_SUFFIXES)
        names |= _prefixed("refuse_" + label, REFUSAL_SUFFIXES)

    names |= _prefixed("refusal_flight", PARAM_SUFFIXES + REFUSAL_FLIGHT_SUFFIXES)

    # The same pattern reached through a gate: the branch that converts the two items *behind* the
    # current one, taken both by an accepted geometry and by a refused one.
    names |= _prefixed("gate_accepted", GATE_ACCEPTED_SUFFIXES)
    names |= _prefixed("gate_refused", GATE_REFUSED_SUFFIXES)

    # With the opt-in off, the mission flown is the mission uploaded. Those checks are claimed as a
    # group for the same reason the accepted drive's are: a setpoint that is the uploaded centre only
    # means something next to the effective centre it is not, and next to the item the mission goes on
    # to fly.
    names |= _prefixed("disabled_flight", DISABLED_FLIGHT_SUFFIXES)

    names |= _prefixed("ground_release", GROUND_RELEASE_FUNCTION_SUFFIXES)
    names |= _prefixed("ground_release_disabled", PARAM_SUFFIXES + ("never_blocked",))
    names |= _prefixed("ground_release_blocked", PARAM_SUFFIXES)
    names |= set(GROUND_RELEASE_SETUP_NAMES)

    # The release the mode manager performs, and the alarm it raises.
    names |= _prefixed("manager_release", MANAGER_RELEASE_SUFFIXES)

    # And what the end of the mission does to the session that release opened.
    names |= _prefixed("manager_mission", MANAGER_MISSION_SUFFIXES)

    # And the go-around the mode manager answers, read off the topic the navigator reads it from.
    names |= _prefixed("manager_go_around", MANAGER_GO_AROUND_SUFFIXES)

    # The adapter, exercised directly rather than through a scenario.
    names |= _prefixed("adapter_direct", PARAM_SUFFIXES)

    # The post-release fault branches. Every one is a flight, so every one arms the parameter block;
    # the `disabled` arming is its own label because it *is* a second arming of the same block and a
    # check name has to identify the run that produced it.
    names |= _prefixed("fault_ground", PARAM_SUFFIXES + FAULT_GROUND_SUFFIXES)
    names |= _prefixed("fault_hold_unconfirmed",
                       PARAM_SUFFIXES + FAULT_HOLD_REQUEST_SUFFIXES
                       + ("watchdog_is_unresolved", "unconfirmed_stays_operator_required",
                          "unconfirmed_never_reports_mitigation",
                          "no_retry_while_the_bound_is_unresolved"))
    names |= _prefixed("fault_hold_high",
                       PARAM_SUFFIXES + ("action_is_request_hold", "fault_is_reported",
                                         "reposition_is_published", "the_vehicle_term_decides_the_floor"))
    names |= _prefixed("fault_hold_confirmed",
                       PARAM_SUFFIXES + FAULT_HOLD_REQUEST_SUFFIXES
                       + ("transition_is_confirmed", "confirmed_reports_the_mitigation",
                          "confirmed_drops_operator_required", "confirmed_stops_at_one_command"))
    # The three runs that read what the hold is commanded *from* and what may certify it, rather than
    # which branch was taken. Each is its own flight, so each arms the parameter block.
    names |= _prefixed("fault_hold_current_position",
                       PARAM_SUFFIXES + ("action_is_request_hold", "reposition_is_published",
                                         "the_probe_moved_the_vehicle",
                                         "reposition_holds_at_the_current_position"))
    names |= _prefixed("fault_hold_no_datum",
                       PARAM_SUFFIXES + ("the_land_item_is_the_one_edited", "action_is_request_hold",
                                         "the_clearance_could_not_be_established",
                                         "the_fallback_is_the_vehicle_altitude",
                                         "no_clearance_is_not_confirmed",
                                         "no_clearance_stays_operator_required"))
    names |= _prefixed("fault_hold_wrong_position",
                       PARAM_SUFFIXES + ("action_is_request_hold", "reposition_is_published",
                                         "the_datum_and_the_setpoint_are_separated",
                                         "every_other_term_holds",
                                         "a_loiter_elsewhere_is_not_confirmed",
                                         "a_loiter_elsewhere_stays_operator_required"))
    names |= _prefixed("fault_go_around", PARAM_SUFFIXES + FAULT_GO_AROUND_SUFFIXES)
    names |= _prefixed("fault_go_around_confirmed",
                       PARAM_SUFFIXES + FAULT_GO_AROUND_SUFFIXES
                       + ("transition_is_confirmed", "confirmed_reports_the_mitigation",
                          "confirmed_drops_operator_required", "abort_is_the_indefinite_loiter",
                          "abort_loiter_is_the_active_setpoint",
                          "abort_leaves_the_stored_mission_alone"))
    names |= _prefixed("fault_flare", PARAM_SUFFIXES + FAULT_FLARE_SUFFIXES)
    names |= _prefixed("fault_out_of_scope", PARAM_SUFFIXES + FAULT_REFUSED_SUFFIXES)
    names |= _prefixed("fault_out_of_scope_disabled",
                       PARAM_SUFFIXES + ("never_faults", "reports_itself_disabled"))
    names |= _prefixed("fault_origin_refresh", PARAM_SUFFIXES + FAULT_ORIGIN_REFRESH_SUFFIXES)
    # The identity moving under a locked plan, in the air and on the ground.
    names |= _prefixed("fault_identity_airborne", PARAM_SUFFIXES + FAULT_IDENTITY_IN_FLIGHT_SUFFIXES)
    names |= _prefixed("fault_identity_mission", PARAM_SUFFIXES + FAULT_IDENTITY_IN_FLIGHT_SUFFIXES)
    names |= _prefixed("fault_identity_ground", PARAM_SUFFIXES + FAULT_IDENTITY_GROUND_SUFFIXES)
    names |= _prefixed("fault_watchdog", PARAM_SUFFIXES + FAULT_WATCHDOG_SUFFIXES)

    return names


# The adapter's own claims, checked in `scenario_adapter_direct`. Named here because they carry the
# session-record identity the operator status is built from.
#
# These are the one group of observations the harness emits *without* a scenario prefix -- they are
# the adapter's contract at its narrowest, so there is no scenario to disambiguate them from.
ADAPTER_SUFFIXES = (
    "complete_accepted",
    "missing_loiter_not_valid",
    "missing_loiter_reason",
    "reason_text_present",
    "wrong_predecessor_reason",
)

# The production sources that have to be linked for the binding to exist at all. If the build recipe
# drops one, the harness stops linking and `setUpClass` fails; if someone replaces one with a
# stand-in, `test_the_build_links_the_production_navigator_rather_than_a_stand_in` is what catches it.
# Each entry is the (directory, basename) the module builds its path from, so the check pins the
# source the tree actually contains rather than a path spelled out twice.
PRODUCTION_SOURCES = (
    (NAVIGATOR_DIR, "mission.cpp"),
    (NAVIGATOR_DIR, "mission_base.cpp"),
    (NAVIGATOR_DIR, "mission_block.cpp"),
    (NAVIGATOR_DIR, "navigator_mode.cpp"),
    (NAVIGATOR_DIR, "geofence.cpp"),
    (NAVIGATOR_DIR, "mission_feasibility_checker.cpp"),
    (SRC_DIR / "lib" / "dataman_client", "DatamanClient.cpp"),
    (SRC_DIR / "lib" / "geo", "geo.cpp"),
    (RUNWAY_DIR, "LandingGeometry.cpp"),
    (RUNWAY_DIR, "LandingSession.cpp"),
    (RUNWAY_DIR, "Phase5MissionOverlay.cpp"),
    (RUNWAY_DIR, "Phase5LandingPlan.cpp"),
    (RUNWAY_DIR, "Phase5LandingFault.cpp"),
    (RUNWAY_DIR, "LandingAbort.cpp"),
    # The evidence gate and the rollout arbiter are runway_takeoff translation units the mode manager
    # calls into, so linking the manager needs both. Listed here rather than pulled in by a wildcard
    # for the same reason as the rest: a rename or a deletion has to fail the link rather than quietly
    # drop a unit. The gate is what the manager consults for a verdict and the arbiter is what it hands
    # that verdict to, so a link that had one without the other would not be the production pairing.
    (RUNWAY_DIR, "Phase5Evidence.cpp"),
    (RUNWAY_DIR, "Phase5Rollout.cpp"),
    (MANAGER_DIR, "FixedWingModeManager.cpp"),
    (MANAGER_DIR, "ControllerConfigurationHandler.cpp"),
    (RUNWAY_DIR, "RunwayTakeoff.cpp"),
    (RUNWAY_DIR, "GroundAlignment.cpp"),
    (MANAGER_DIR / "launchdetection", "LaunchDetector.cpp"),
    (SRC_DIR / "lib" / "npfg", "DirectionalGuidance.cpp"),
    (SRC_DIR / "lib" / "sticks", "Sticks.cpp"),
)

# The mode manager's ground-release gate is the second consumer of the Phase 5 plan. Its translation
# units are listed here as well as in `PRODUCTION_SOURCES` because the two lists answer different
# questions: this one is what the recipe names, the other is what the link has to contain.
MANAGER_SOURCE_NAMES = (
    "FixedWingModeManager.cpp",
    "ControllerConfigurationHandler.cpp",
)

# The navigator translation units the compile line names, so a rename cannot silently drop one.
NAVIGATOR_SOURCE_NAMES = (
    "mission.cpp",
    "mission_base.cpp",
    "mission_block.cpp",
    "navigator_main.cpp",
    "navigator_mode.cpp",
    "geofence.cpp",
    "loiter.cpp",
    "takeoff.cpp",
    "land.cpp",
    "precland.cpp",
    "rtl.cpp",
    "rtl_direct.cpp",
    "rtl_direct_mission_land.cpp",
    "rtl_mission_fast.cpp",
    "rtl_mission_fast_reverse.cpp",
    "mission_feasibility_checker.cpp",
    "MissionFeasibility/FeasibilityChecker.cpp",
    "GeofenceBreachAvoidance/geofence_breach_avoidance.cpp",
)


def _generated_dirs(work_dir):
    """The directory layout PX4's generators produce, inside the throwaway build directory."""
    out = Path(work_dir)
    return {
        "root": out,
        "stub": out / "stub",
        "uorb_headers": out / "uORB" / "topics",
        "uorb_sources": out / "src",
        "events": out / "events",
        "parameters": out / "parameters",
        "mavlink_codec": out / "mavlink",
    }


def _run(command, cwd, timeout_seconds, what):
    result = subprocess.run(command, cwd=str(cwd), stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, timeout=timeout_seconds)
    if result.returncode != 0:
        raise AssertionError("%s failed:\n%s" % (what, result.stdout.decode("utf-8", "replace")))
    return result


def generate_px4_headers(dirs, timeout_seconds=900):
    """Produce the generated headers the navigator's own headers include, from this tree alone.

    Three files are generated and each is produced by PX4's own generator rather than by this module:

      * the uORB topic headers and sources, by `Tools/msg/px_generate_uorb_topic_files.py`;
      * `events/events_generated.h`, by `src/lib/events/libevents/scripts/`;
      * `parameters/px4_parameters.hpp`, by `src/lib/parameters/px_process_params.py` followed by
        `px_generate_params.py`.

    The generators are run rather than a checked-in copy of their output because the whole point of
    this suite is to test the sources in this tree: a cached header would let the build compile
    against a topic layout or a parameter block that no longer exists.

    `parameters/px4_parameters.hpp` is the load-bearing one. It is what `param.h` includes, and the
    harness's parameter store indexes `px4::parameters` and `px4::params` -- so if the `P5G_*`
    declarations in `fw_mode_manager_params.c` were removed, this build would fail rather than
    quietly test a vehicle with no Phase 5 parameters at all.
    """
    msg_files = sorted(str(p) for p in (PX4_DIR / "msg").glob("*.msg"))
    msg_files += sorted(str(p) for p in (PX4_DIR / "msg" / "versioned").glob("*.msg"))
    if not msg_files:
        raise AssertionError("no .msg definitions found under %s" % (PX4_DIR / "msg"))

    generator = PX4_DIR / "Tools" / "msg" / "px_generate_uorb_topic_files.py"
    templates = PX4_DIR / "Tools" / "msg" / "templates" / "uorb"
    includes = ["-i", str(PX4_DIR / "msg"), str(PX4_DIR / "msg" / "versioned")]
    for mode, dest in (("--headers", dirs["uorb_headers"]), ("--sources", dirs["uorb_sources"])):
        dest.mkdir(parents=True, exist_ok=True)
        _run(["python3", str(generator), mode, "-f"] + msg_files + includes
             + ["-o", str(dest), "-e", str(templates)],
             cwd=PX4_DIR, timeout_seconds=timeout_seconds, what="the uORB %s generator" % mode)

    events_src = SRC_DIR / "lib" / "events"
    libevents = events_src / "libevents"
    combined = Path(dirs["root"]) / "common_with_enums.json"
    dirs["events"].mkdir(parents=True, exist_ok=True)
    # The event generators resolve their inputs relative to their own package, so they run from
    # `src/lib/events` exactly as the firmware build runs them.
    _run(["python3", str(libevents / "scripts" / "combine.py"), "enums.json",
          str(libevents / "events" / "common.json"), "--output", str(combined)],
         cwd=events_src, timeout_seconds=timeout_seconds, what="the event metadata generator")
    _run(["python3", str(libevents / "scripts" / "generate.py"),
          "--template", str(libevents / "libs" / "cpp" / "templates" / "events_generated.h.jinja"),
          "--output", str(dirs["events"]), str(combined)],
         cwd=events_src, timeout_seconds=timeout_seconds, what="the event header generator")

    # `px_process_params.py -s` scans *directories*, non-recursively, for `.c` and `.h`. The
    # declaration blocks live in `.c` files, so the directories that contain one are the directories
    # the scan needs.
    param_dirs = sorted({str(path.parent) for path in _c_sources_under(SRC_DIR, PX4_DIR / "platforms" / "common")})
    parameters_xml = Path(dirs["root"]) / "parameters.xml"
    dirs["parameters"].mkdir(parents=True, exist_ok=True)
    _run(["python3", str(SRC_DIR / "lib" / "parameters" / "px_process_params.py"), "-s"] + param_dirs
         + ["-x", str(parameters_xml), "-j", str(Path(dirs["root"]) / "parameters.json"),
            "-b", "px4_sitl"],
         cwd=PX4_DIR, timeout_seconds=timeout_seconds, what="the parameter scanner")
    _run(["python3", str(SRC_DIR / "lib" / "parameters" / "px_generate_params.py"),
          "--xml", str(parameters_xml), "--dest", str(dirs["parameters"])],
         cwd=PX4_DIR, timeout_seconds=timeout_seconds, what="the parameter table generator")


def _c_sources_under(*roots):
    found = []
    for root in roots:
        found.extend(path for path in Path(root).rglob("*.c"))
    return found


def write_unity_topics(dirs):
    """Concatenate the generated topic sources into one translation unit.

    They are generated files and nothing here edits them; concatenating them parses the shared PX4
    headers once instead of once per topic, which is the difference between a fifteen-second build
    and a several-minute one.
    """
    sources = sorted(dirs["uorb_sources"].glob("*.cpp"))
    if not sources:
        raise AssertionError("the uORB source generator produced nothing")
    lines = [
        "// Unity translation unit for PX4's generated topic sources, written by the Phase 5",
        "// navigator-landing-binding test build. Each of these defines one topic's metadata and its",
        "// print_message(); they are generated files, so nothing here is edited -- they are only",
        "// concatenated to parse the PX4 headers once instead of once per topic.",
        "",
    ]
    lines.extend('#include "%s"' % path for path in sources)
    (dirs["root"] / "unity_topics.cpp").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return len(sources)


def generate_mavlink_codec(dirs, timeout_seconds=900):
    """Generate the C MAVLink dialect the full-chain scenario encodes and decodes with.

    From this tree's own `development.xml`, with PX4's own generator, so the bytes on the wire carry
    the CRCs and lengths the firmware would produce. A hand-written encoder would be a second
    opinion about a format that already has one, and the failure it would hide -- a bridge and a
    vehicle agreeing with each other and disagreeing with the dialect -- is exactly the failure the
    scenario exists to be able to see.
    """
    if not PHASE5_DIALECT.exists():
        raise AssertionError("the Phase 5 MAVLink dialect is missing: %s" % PHASE5_DIALECT)
    if not MAVGEN.exists():
        raise AssertionError("the MAVLink generator is missing: %s" % MAVGEN)

    out = Path(dirs["mavlink_codec"])
    out.mkdir(parents=True, exist_ok=True)

    _run(["python3", str(MAVGEN), "--lang", "C", "--wire-protocol", "2.0",
          "--output", str(out), str(PHASE5_DIALECT)],
         cwd=str(PX4_DIR), timeout_seconds=timeout_seconds, what="the MAVLink codec generation")

    header = out / "development" / "mavlink.h"
    if not header.exists():
        raise AssertionError("the MAVLink generator produced no dialect header at %s" % header)
    return out


def build_and_run_harness(timeout_seconds=1800, full_chain_ports=None, source_overrides=None,
                          driver_source=None, codec=None):
    """Compile the production navigator with the binding harness and run it.

    Compiled on every run rather than cached: a stale binary would let these tests pass against
    navigator source that no longer exists, which is the failure mode the suite exists to prevent.

    `full_chain_ports` is `(listen_port, bridge_port)`: it switches the binary into the full-chain
    scenario, which talks to the production bridge over a loopback socket pair. The codec is only
    generated for that build, because only that scenario has anything to encode with.

    `source_overrides` maps an absolute source path to the file that should be compiled in its
    place, and each replacement's directory is put first on the include path so that a quoted
    include from inside the replacement resolves to its sibling rather than to the original. That
    is what makes a mutation in a header visible at all. The mapping is applied here, in one place,
    so a mutant is compiled by exactly the same command as the baseline -- a mutant built by a
    second, slightly different command would prove nothing about the first.

    `driver_source` names a different top-level translation unit, compiled in place of
    `HARNESS_SOURCE` and by this same command, so a driver and the harness differ in which source
    they start from and in nothing else. It is how a differential driver is built against two trees
    without a second, separately written build recipe to diverge from this one. The default, `None`,
    is the binding harness, and the recipe a caller that passes nothing runs is byte-for-byte the
    one it ran before this parameter existed.

    `codec` is a directory holding a codec already generated from this tree's dialect, used in place
    of generating one. Only a build with a codec links the codec-dependent scenario, so a caller that
    brings its own is stating that it has already paid for the generator rather than that it wants a
    different dialect. `None` leaves the existing behaviour alone: no codec unless `full_chain_ports`
    asked for one.
    """
    work_dir = tempfile.TemporaryDirectory(prefix="phase5_navigator_landing_binding_")
    dirs = _generated_dirs(work_dir.name)
    dirs["stub"].mkdir(parents=True)

    # A missing or non-file replacement would silently compile the original and turn a mutation test
    # into a second baseline run that always passes -- the exact failure the mutants exist to catch,
    # so it is refused here rather than left to the include path to sort out.
    overrides = {str(Path(original).resolve()): Path(replacement)
                 for original, replacement in (source_overrides or {}).items()}

    for replacement in overrides.values():
        if not replacement.is_file():
            raise AssertionError("the replacement source %s does not exist" % replacement)

    override_dirs = sorted({str(replacement.parent) for replacement in overrides.values()})

    def _source(path):
        return overrides.get(str(Path(path).resolve()), path)

    # The one hand-written header in the build. `px4_platform_common/defines.h` reaches
    # `px4_boardconfig.h` through `micro_hal.h`, and that header is generated by a firmware build.
    (dirs["stub"] / "px4_boardconfig.h").write_text(boardconfig_stub(), encoding="utf-8")

    generate_px4_headers(dirs, timeout_seconds=timeout_seconds)
    topic_count = write_unity_topics(dirs)

    # The top-level translation unit. `None` is `HARNESS_SOURCE`, which is what every caller before
    # this parameter existed named, so the default command is unchanged.
    top_level = HARNESS_SOURCE if driver_source is None else Path(driver_source)

    # A caller that already holds a generated codec passes its directory and is not charged for a
    # second generation; `full_chain_ports` still generates one, because a scenario that talks to the
    # bridge has a dialect to generate and no reason to have one in hand.
    codec_dir = None

    if codec is not None:
        codec_dir = Path(codec)

    elif full_chain_ports is not None:
        codec_dir = generate_mavlink_codec(dirs, timeout_seconds=timeout_seconds)

    # The POSIX CRC is C and the C++ driver will not take it; `geofence.cpp` hashes fence data with
    # it, so it is compiled separately and linked in.
    crc_object = Path(work_dir.name) / "lib_crc32.o"
    _run(["gcc", "-std=gnu11", "-O0", "-c",
          str(PX4_DIR / "platforms" / "posix" / "src" / "px4" / "common" / "lib_crc32.c"),
          "-o", str(crc_object),
          "-I", str(SRC_DIR / "include"),
          "-I", str(PX4_DIR / "platforms" / "posix" / "include"),
          "-include", "visibility.h"],
         cwd=REPO_ROOT, timeout_seconds=timeout_seconds, what="the POSIX CRC compile")

    binary = Path(work_dir.name) / "phase5_navigator_landing_binding"
    compile_result = subprocess.run(
        [
            "g++",
            "-std=gnu++17",
            "-O0",
            "-Wall",
            "-Wextra",
            # Not `-Werror`: the firmware translation units this links -- `FixedWingModeManager.cpp`,
            # `ControllerConfigurationHandler.hpp`, `rtl_direct.cpp` -- emit their own warnings
            # (`-Wmissing-field-initializers` from generated padding fields, `-Wunused-function`), and
            # an error-on-warning build would fail on firmware that is not under test here. Those are
            # pre-existing and not this suite's to fix. The harness's own translation unit is held to
            # the stricter standard and is warning-free; it is worth re-checking rather than assuming,
            # because the compile stream is discarded on success and a warning there is invisible.
            # `sent_event_count()` was one, found exactly that way.
            "-Wno-unused-parameter",
            "-D__PX4_POSIX", "-D__PX4_LINUX", "-DCONFIG_PLATFORM_POSIX",
            "-DCONFIG_ARCH_BOARD_PX4_SITL", "-D__STDC_FORMAT_MACROS",
            "-DCONFIG_BOARD_SERIAL_RC=1", "-DCONFIG_NUM_MISSION_ITMES_SUPPORTED=10000",
            '-DMODULE_NAME="harness"', '-DCONFIG_BOARD_ROOT_PATH="/fs/microsd"',
            "-include", "visibility.h",
        ]
        # First, so a replacement's own directory wins over the tree it came from. A mutation in a
        # header is only observable if the mutated header is the one every other translation unit
        # resolves, which is the whole reason the mutants copy the header alongside the source.
        + [entry for directory in override_dirs for entry in ("-I", str(directory))]
        + [
            "-I", str(dirs["root"]),
            "-I", str(dirs["stub"]),
            "-I", str(SRC_DIR / "lib"),
            "-I", str(PX4_DIR / "platforms" / "posix" / "src" / "px4" / "generic" / "generic" / "include"),
            "-I", str(PX4_DIR / "platforms" / "common"),
            "-I", str(PX4_DIR / "platforms" / "common" / "include"),
            "-I", str(PX4_DIR / "platforms" / "posix" / "src" / "px4" / "common" / "include"),
            "-I", str(SRC_DIR),
            "-I", str(SRC_DIR / "include"),
            "-I", str(SRC_DIR / "lib" / "matrix"),
            "-I", str(SRC_DIR / "modules"),
            "-I", str(NAVIGATOR_DIR),
            "-I", str(SRC_DIR / "modules" / "fw_mode_manager"),
            "-I", str(PX4_DIR / "platforms" / "posix" / "include"),
            "-I", str(PX4_DIR / "boards" / "px4" / "sitl" / "src"),
        ]
        + (["-DPHASE5_FULL_CHAIN_CODEC", "-I", str(codec_dir),
            "-I", str(SRC_DIR / "modules" / "fw_att_control")] if codec_dir is not None else [])
        # A driver names the attitude controller's header by bare name -- the same way the harness
        # names `FixedWingModeManager.hpp` -- so a staged pre-change copy wins over the working tree
        # when one is on the include path. The binding harness takes that directory from the
        # full-chain branch above; a driver takes it here, and only a driver, which is what keeps the
        # command every existing caller runs unchanged.
        + (["-I", str(SRC_DIR / "modules" / "fw_att_control")] if driver_source is not None else [])
        + [
            "-o", str(binary),
            str(top_level),
            str(crc_object),
            str(dirs["root"] / "unity_topics.cpp"),
        ]
        + [str(_source(path)) for path in _navigator_sources()]
        + [str(_source(path)) for path in _support_sources()]
        + [str(_source(path)) for path in _runway_sources()]
        + [str(_source(path)) for path in _manager_sources()]
        + [str(_source(path)) for path in _wheel_sources()],
        cwd=str(REPO_ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=timeout_seconds,
    )
    if compile_result.returncode != 0:
        raise AssertionError(
            "the Phase 5 navigator-landing-binding harness did not compile against the production "
            "navigator:\n" + compile_result.stdout.decode("utf-8", "replace")
        )

    command = [str(binary)]

    if full_chain_ports is not None:
        command += [str(full_chain_ports[0]), str(full_chain_ports[1])]

    run_result = subprocess.run(
        command,
        cwd=str(REPO_ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=timeout_seconds,
    )
    # Kept alive with the result so the compile log and the generated tree survive a failure.
    run_result.work_dir = work_dir
    run_result.topic_count = topic_count
    run_result.compile_log = compile_result.stdout.decode("utf-8", "replace")
    return run_result


def _navigator_sources():
    """The navigator translation units, listed explicitly so a rename cannot silently drop one."""
    paths = [NAVIGATOR_DIR / name for name in NAVIGATOR_SOURCE_NAMES]
    for path in paths:
        if not path.exists():
            raise AssertionError("a navigator source the harness links is missing: %s" % path)
    return paths


def _support_sources():
    return [
        SRC_DIR / "lib" / "dataman_client" / "DatamanClient.cpp",
        SRC_DIR / "lib" / "systemlib" / "mavlink_log.cpp",
        SRC_DIR / "lib" / "rtl" / "rtl_time_estimator.cpp",
        SRC_DIR / "lib" / "motion_planning" / "VelocitySmoothing.cpp",
        PX4_DIR / "platforms" / "common" / "module_base.cpp",
        PX4_DIR / "platforms" / "common" / "module.cpp",
        SRC_DIR / "lib" / "geo" / "geo.cpp",
    ]


def _runway_sources():
    names = ("LandingGeometry.cpp", "LandingSession.cpp", "Phase5MissionOverlay.cpp",
             "Phase5LandingPlan.cpp", "Phase5LandingFault.cpp", "LandingAbort.cpp",
             "Phase5Evidence.cpp", "Phase5Rollout.cpp")
    paths = [RUNWAY_DIR / name for name in names]
    for path in paths:
        if not path.exists():
            raise AssertionError("a runway_takeoff source the harness links is missing: %s" % path)
    return paths


def _wheel_sources():
    """The attitude controller and the three axis controllers it drives, listed explicitly.

    The full-chain scenario ends at the wheel, and the wheel is not a library the mode manager
    links: the two modules meet at the `fixed_wing_runway_control` topic and nowhere else. So the
    only way to observe what the chain above actually did is to run the controller that consumes
    that topic -- `FixedwingAttitudeControl::Run()` and the `WheelController` underneath it. The
    pitch, roll and yaw controllers come along because the attitude controller constructs them
    unconditionally; they are not read by the scenario.
    """
    paths = [SRC_DIR / "modules" / "fw_att_control" / name for name in
             ("FixedwingAttitudeControl.cpp", "fw_pitch_controller.cpp", "fw_roll_controller.cpp",
              "fw_yaw_controller.cpp", "fw_wheel_controller.cpp")]
    for path in paths:
        if not path.exists():
            raise AssertionError("a fw_att_control source the full-chain harness links is missing: %s" % path)
    return paths


MAVLINK_DIR = PX4_DIR / "src" / "modules" / "mavlink" / "mavlink"
# The dialect the two Phase 5 messages are declared in, and the generator that turns it into C.
# Both are PX4's own checked-in copies: a codec generated from this tree cannot disagree with the
# firmware about a field, a length or a CRC, which is the whole reason the scenario uses a
# generated one instead of a hand-rolled encoder.
PHASE5_DIALECT = MAVLINK_DIR / "message_definitions" / "v1.0" / "development.xml"
MAVGEN = MAVLINK_DIR / "pymavlink" / "tools" / "mavgen.py"


def _manager_sources():
    """The mode-manager translation units, listed explicitly so a rename cannot silently drop one.

    Linking these is what turns the ground-release checks from a reading of the source into an
    execution of it, so a path that quietly stops being compiled would take the whole execution with
    it -- hence the same existence assertion the other source lists carry.
    """
    paths = [MANAGER_DIR / name for name in MANAGER_SOURCE_NAMES]
    paths.append(MANAGER_DIR / "launchdetection" / "LaunchDetector.cpp")
    paths.append(RUNWAY_DIR / "RunwayTakeoff.cpp")
    paths.append(RUNWAY_DIR / "GroundAlignment.cpp")
    paths.append(SRC_DIR / "lib" / "npfg" / "DirectionalGuidance.cpp")
    paths.append(SRC_DIR / "lib" / "sticks" / "Sticks.cpp")
    for path in paths:
        if not path.exists():
            raise AssertionError("a mode-manager source the harness links is missing: %s" % path)
    return paths


class Phase5NavigatorLandingBindingTest(unittest.TestCase):
    """Drives the production navigator landing path with the validated geometry overlaid."""

    @classmethod
    def setUpClass(cls):
        cls.harness = build_and_run_harness()
        cls.output = cls.harness.stdout.decode("utf-8", "replace")
        cls.observations = {}
        cls.duplicates = []
        cls.markers = []
        cls.summary = None

        for line in cls.output.splitlines():
            stripped = line.strip()
            match = CHECK_LINE.match(stripped)
            if match:
                name = match.group("name")
                if name in cls.observations:
                    cls.duplicates.append(name)
                cls.observations[name] = (match.group("verdict") == "PASS",
                                          match.group("detail") or "")
                continue
            match = MARK_LINE.match(stripped)
            if match:
                cls.markers.append(match.group("name"))
                continue
            match = SUMMARY_LINE.match(stripped)
            if match:
                cls.summary = (int(match.group("checks")), int(match.group("failures")))

        if cls.summary is None:
            raise AssertionError("the binding harness printed no SUMMARY line:\n" + cls.output)

    def detail(self, name):
        return self.observations[name][1]

    def passes(self, name):
        self.assertIn(name, self.observations,
                      "the harness no longer reports `%s`:\n%s" % (name, self.output))
        return self.observations[name][0]

    def assert_passes(self, name):
        ok = self.passes(name)
        self.assertTrue(ok, "`%s` FAILED: %s" % (name, self.detail(name)))

    # --- The harness itself ----------------------------------------------------------------

    def test_harness_exited_cleanly(self):
        self.assertEqual(self.harness.returncode, 0,
                         "the binding harness exited non-zero:\n" + self.output)

    def test_every_binding_check_passed(self):
        checks, failures = self.summary
        failed = sorted(name for name, (ok, _) in self.observations.items() if not ok)
        self.assertEqual(failures, 0,
                         "navigator landing-binding checks failed: %s\n%s" % (failed, self.output))
        self.assertEqual(checks, len(self.observations),
                         "SUMMARY counted a different number of checks than were reported")

    def test_every_check_name_is_unique(self):
        """A repeated name makes a FAIL line ambiguous, so the harness scopes names by scenario."""
        self.assertEqual(self.duplicates, [],
                         "the harness emitted the same check name more than once, so a failure "
                         "would not say which scenario produced it: %s" % sorted(set(self.duplicates)))

    def test_the_declared_and_emitted_observations_are_identical(self):
        declared = expected_observations() | {
            "adapter_" + suffix for suffix in ADAPTER_SUFFIXES}
        emitted = set(self.observations)
        self.assertEqual(declared - emitted, set(),
                         "the harness stopped emitting declared observations")
        self.assertEqual(emitted - declared, set(),
                         "the harness emits observations the contract does not cover, so coverage "
                         "grew without being declared")

    def test_the_harness_announced_itself(self):
        self.assertIn("phase5_navigator_landing_binding", self.markers,
                      "the harness did not announce the experiment it is running:\n" + self.output)

    # --- G003-1: the production caller exists and the flown mission is the effective one ------

    def test_the_derivation_runs_on_the_production_path(self):
        """The review's blocker: a validated geometry with no production caller changes nothing.

        `Mission::setActiveMissionItems()` is where uploaded items become position setpoints. The
        harness reaches it through `NavigatorMode::run()`, exactly as `Navigator::run()` does, so a
        passing run here is evidence that the derivation is *called* -- not merely correct.
        """
        for label in ACCEPT_LABELS:
            with self.subTest(direction=label):
                self.assert_passes("%s_valid" % label)
                self.assert_passes("%s_locked" % label)

    def test_the_flown_loiter_centre_is_the_effective_one_not_the_uploaded_one(self):
        """The plan has to move the item, at the mission boundary, before setpoint conversion."""
        for label in ACCEPT_LABELS:
            with self.subTest(direction=label):
                self.assert_passes("%s_loiter_setpoint_is_effective_center" % label)
                self.assert_passes("%s_loiter_setpoint_not_uploaded" % label)
                self.assert_passes("%s_loiter_moved" % label)

    def test_the_loiter_item_carries_the_preserved_radius_and_direction(self):
        for label in ACCEPT_LABELS:
            with self.subTest(direction=label):
                self.assert_passes("%s_loiter_radius_on_setpoint" % label)
                self.assert_passes("%s_loiter_direction_on_setpoint" % label)

    def test_the_effective_land_target_is_the_one_the_land_item_carries(self):
        for label in ACCEPT_LABELS:
            with self.subTest(direction=label):
                self.assert_passes("%s_land_moved" % label)

    # --- G003-2: native tangent exit, previous = T and current = F at LAND activation ---------

    def test_the_native_reach_test_and_tangent_rewrite_advance_the_mission(self):
        """Nothing in the harness decides the loiter is over; PX4's own reach test does."""
        for label in ACCEPT_LABELS:
            with self.subTest(direction=label):
                self.assert_passes("%s_loiter_reached_natively" % label)
                self.assert_passes("%s_land_seq_after_native_advance" % label)

    def test_at_land_activation_previous_is_the_effective_tangent_point(self):
        for label in ACCEPT_LABELS:
            with self.subTest(direction=label):
                self.assert_passes("%s_previous_valid" % label)
                self.assert_passes("%s_previous_is_native_tangent" % label)
                self.assert_passes("%s_previous_is_not_the_land_target" % label)

    def test_at_land_activation_current_is_the_effective_land_target(self):
        for label in ACCEPT_LABELS:
            with self.subTest(direction=label):
                self.assert_passes("%s_land_current_is_effective_land" % label)
                self.assert_passes("%s_land_current_type" % label)

    def test_the_two_orbit_directions_produce_mirrored_loiter_centres_and_the_same_exit_point(self):
        """The direction branch has to actually separate, and the separation is the whole radius.

        With the vehicle on the approach axis, the two orbits are mirror images about it. Their
        centres are `2R` apart in the cross-track direction -- which is what makes CW and CCW
        different flights -- while the tangent point where each orbit meets the approach axis is the
        same point, `L` behind the land target. Asserting both halves is what distinguishes "the
        direction reached the geometry" from "the direction was silently ignored": a branch that
        collapsed would move one of these two numbers and not the other.
        """
        centre_line = re.compile(r"^setpoint=\((?P<north>[-\d.]+),(?P<east>[-\d.]+)\)")
        tangent_line = re.compile(r"^distance\(previous,land\)=(?P<distance>[-\d.]+) "
                                  r"approach_length_m=(?P<length>[-\d.]+)$")

        centres = {}
        tangent_back_offsets = {}

        for label in ACCEPT_LABELS:
            with self.subTest(direction=label):
                self.assert_passes("%s_loiter_setpoint_is_effective_center" % label)
                self.assert_passes("%s_previous_is_native_tangent" % label)
                self.assert_passes("%s_previous_is_not_the_land_target" % label)

            match = centre_line.match(self.detail("%s_loiter_setpoint_is_effective_center" % label))
            self.assertIsNotNone(match, "unexpected centre detail for %s" % label)
            centres[label] = (float(match.group("north")), float(match.group("east")))

            match = tangent_line.match(self.detail("%s_previous_is_not_the_land_target" % label))
            self.assertIsNotNone(match, "unexpected tangent detail for %s" % label)
            # The tangent sits one approach length behind the land target, along the approach axis.
            self.assertAlmostEqual(float(match.group("distance")), float(match.group("length")),
                                   delta=1.0e-3,
                                   msg="the exit point is not one approach length behind the land "
                                       "target in %s" % label)
            tangent_back_offsets[label] = float(match.group("distance"))

        north_gap = abs(centres["accept_cw"][0] - centres["accept_ccw"][0])
        east_gap = abs(centres["accept_cw"][1] - centres["accept_ccw"][1])
        self.assertLess(north_gap, 1.0e-3,
                        "the two orbit directions no longer place the centre at the same "
                        "along-track station")
        self.assertAlmostEqual(east_gap, 2.0 * EXPECTED_LOITER_RADIUS_M, delta=1.0e-2,
                               msg="the two orbit directions no longer separate by twice the "
                                   "uploaded loiter radius, so the direction branch did not reach "
                                   "the flown setpoints")
        self.assertAlmostEqual(tangent_back_offsets["accept_cw"], tangent_back_offsets["accept_ccw"],
                               delta=1.0e-3,
                               msg="the mirrored orbits no longer exit at the same along-track "
                                   "station")

    def test_the_land_leg_after_the_landing_still_carries_the_unrelated_item(self):
        for label in ACCEPT_LABELS:
            with self.subTest(direction=label):
                self.assert_passes("%s_land_next_is_unrelated_item" % label)

    # --- The upload is preserved ------------------------------------------------------------

    def test_the_stored_mission_and_its_indices_are_unchanged(self):
        for label in ACCEPT_LABELS:
            with self.subTest(direction=label):
                self.assert_passes("%s_stored_mission_readable" % label)
                self.assert_passes("%s_stored_loiter_item_unchanged" % label)
                self.assert_passes("%s_stored_land_item_unchanged" % label)
                self.assert_passes("%s_unrelated_item_unchanged" % label)

    def test_the_uploaded_radius_direction_altitudes_and_exit_flags_survive(self):
        for label in ACCEPT_LABELS:
            with self.subTest(direction=label):
                self.assert_passes("%s_radius_preserved" % label)
                self.assert_passes("%s_direction_from_radius_sign" % label)
                self.assert_passes("%s_altitudes_preserved" % label)
                self.assert_passes("%s_exit_flags" % label)

    def test_a_mission_that_already_carries_the_validated_pattern_is_left_alone(self):
        self.assert_passes("reupload_valid")
        self.assert_passes("reupload_loiter_not_moved")
        self.assert_passes("reupload_land_not_moved")
        self.assert_passes("reupload_effective_equals_uploaded")

    # --- Headings and the frame identity ----------------------------------------------------

    def test_the_projection_identity_holds_at_cardinal_oblique_and_wrapping_headings(self):
        """`t = (P - A) . d` and `F = P - t d`, in one valid North-East frame, at every heading."""
        for label in HEADING_LABELS:
            with self.subTest(heading=label):
                self.assert_passes("%s_valid" % label)
                self.assert_passes("%s_along_track_matches_handoff" % label)
                self.assert_passes("%s_perpendicular_offset_zero" % label)

    def test_the_approach_course_matches_the_handoff_heading_at_every_heading(self):
        for label in HEADING_LABELS:
            with self.subTest(heading=label):
                self.assert_passes("%s_approach_bearing" % label)
                self.assert_passes("%s_runway_heading_error_zero" % label)

    def test_the_derived_targets_round_trip_through_the_firmware_geodesy(self):
        for label in ACCEPT_LABELS + HEADING_LABELS:
            with self.subTest(scenario=label):
                for suffix in ("land_wgs84_roundtrip", "center_wgs84_roundtrip",
                               "tangent_wgs84_roundtrip"):
                    self.assert_passes("%s_%s" % (label, suffix))

    def test_the_tangent_to_land_course_is_the_handoff_heading(self):
        for label in ACCEPT_LABELS + HEADING_LABELS:
            with self.subTest(scenario=label):
                self.assert_passes("%s_tangent_to_land_course_is_handoff_heading" % label)

    # --- Refusals: reported, reasoned, and unable to fall through ----------------------------

    def test_every_declared_refusal_is_refused_with_its_declared_reason(self):
        """The reason is read off the observation's own detail line, not restated from the table."""
        for label, token in REFUSAL_CASES:
            with self.subTest(case=label):
                self.assert_passes("refuse_%s_published" % label)
                self.assert_passes("refuse_%s_not_valid" % label)
                self.assert_passes("refuse_%s_not_locked" % label)
                self.assert_passes("refuse_%s_reason" % label)
                detail = self.detail("refuse_%s_reason" % label)
                match = re.match(r"^token=(\S+) expected=(\S+)$", detail)
                self.assertIsNotNone(match, "unexpected reason detail %r" % detail)
                reported, declared = match.groups()
                self.assertEqual(reported, token,
                                 "the refusal reported a different reason than the operator was "
                                 "supposed to be shown")
                self.assertEqual(declared, token,
                                 "the harness checked against a different reason than it declared")

    def test_a_refused_plan_presents_no_effective_target_and_no_derived_scalars(self):
        """A refusal that left an effective target visible would be indistinguishable from success."""
        for label, _token in REFUSAL_CASES:
            with self.subTest(case=label):
                self.assert_passes("refuse_%s_no_effective_target" % label)
                self.assert_passes("refuse_%s_no_derived_scalars" % label)

    def test_a_refused_plan_still_reports_the_upload_that_was_refused(self):
        for label, _token in REFUSAL_CASES:
            with self.subTest(case=label):
                self.assert_passes("refuse_%s_uploaded_still_reported" % label)
                self.assert_passes("refuse_%s_index_reporting" % label)

    def test_a_refused_plan_holds_the_ground_release(self):
        for label, _token in REFUSAL_CASES:
            with self.subTest(case=label):
                self.assert_passes("refuse_%s_ground_release_blocked" % label)

    def test_a_refusal_cannot_fall_through_to_the_uploaded_landing_target(self):
        """Driven at the mission boundary: an opted-in refusal ends the mission, it does not fly on.

        Three ways to fall through, and the harness has to rule out all three. Flying the *effective*
        targets would contradict the refusal. Flying the *uploaded* ones would treat the refusal as a
        licence to fly the very pattern that was refused, which is worse: the operator opted in, so
        the upload is not a safe default either. And re-deciding later -- on a resumed mission, or on
        a re-derived plan -- would let a refusal expire in flight. The boundary is checked for the
        first two and the ended mission is driven on for the third.
        """
        self.assert_passes("refusal_flight_reason")
        self.assert_passes("refusal_flight_not_valid")
        self.assert_passes("refusal_flight_not_locked")
        self.assert_passes("refusal_flight_refused")
        self.assert_passes("refusal_flight_triplet_withdrawn")
        self.assert_passes("refusal_flight_setpoint_is_not_the_uploaded_pattern")
        self.assert_passes("refusal_flight_effective_target_absent")
        self.assert_passes("refusal_flight_never_advances_to_land")
        self.assert_passes("refusal_flight_stored_loiter_unchanged")
        self.assert_passes("refusal_flight_ground_release_blocked")

    def test_a_gate_prefixed_mission_flies_the_effective_targets_behind_the_gate(self):
        """A `CONDITION_GATE -> LOITER_TO_ALT -> LAND` upload may not bypass the boundary.

        The gate branch of `setActiveMissionItems()` converts `next_mission_items[0]` and `[1]` instead
        of the current item, and on this upload those two are the loiter and the LAND the geometry
        owns -- so the branch is a second, independent way to put an uploaded landing target into the
        triplet. This scenario drives exactly that mission and reads the triplet the branch produced.
        The plan has to have named the gate's two successors (indices 1 and 2, derived from the
        runtime's `land_index`), and the setpoints have to be the effective pair rather than the pair
        that was uploaded -- checked against the published target, not against a coordinate written
        down here.
        """
        self.assert_passes("gate_accepted_gate_is_the_current_item")
        self.assert_passes("gate_accepted_plan_accepted")

        # The overlay matches by mission index, so the plan has to have named the gate's successors for
        # it to have anything to rewrite. On this upload the gate is at 0 and the pattern at 1 and 2.
        detail = self.detail("gate_accepted_gate_is_the_current_item")
        match = re.match(r"^current_seq=(?P<seq>-?\d+) nav_cmd=(?P<cmd>\d+) stored_nav_cmd=(?P<stored>\d+) "
                         r"target_loiter_index=(?P<loiter>-?\d+) target_land_index=(?P<land>-?\d+)$", detail)
        self.assertIsNotNone(match, "unexpected gate detail %r" % detail)
        self.assertEqual(match.group("seq"), "0", "the boundary did not act at the gate")
        self.assertEqual(match.group("cmd"), "4501", "the current item was not the gate")
        self.assertEqual(match.group("stored"), "4501",
                         "the stored item at the gate's index is no longer the gate, so the refusal "
                         "path under test is not the gate-prefixed one")
        self.assertEqual(match.group("loiter"), "1",
                         "the plan no longer names the item behind the gate as its loiter")
        self.assertEqual(match.group("land"), "2",
                         "the plan no longer names the item behind the gate as its land")

        for suffix in GATE_SETPOINT_SUFFIXES:
            with self.subTest(claim=suffix):
                self.assert_passes("gate_accepted_%s" % suffix)

        # And the gate is PX4's own: the vehicle is placed where its reach test sees the gate pass, and
        # the mission advances to the item behind it, which by then carries the effective centre.
        self.assert_passes("gate_accepted_advances_past_the_gate")
        self.assert_passes("gate_accepted_loiter_item_still_carries_the_effective_centre")
        self.assert_passes("gate_accepted_stored_pattern_unchanged")

    def test_a_refused_gate_prefixed_mission_holds_instead_of_flying_the_uploaded_landing(self):
        """The refusal has to be taken at the gate, before either item behind it is converted.

        This is the case the position branch's refusal cannot cover: the gate branch would otherwise
        convert the uploaded loiter and the uploaded LAND into the triplet with no decision taken at
        all, handing the vehicle the very targets the geometry refused. The three claims are read
        together -- the status still carries the reason, the triplet holds no target and no `next` land
        item, and the vehicle is held at its own position -- and then the mission is driven on, because
        a refusal that expired in flight would be indistinguishable from one that never happened.
        """
        self.assert_passes("gate_refused_gate_is_the_current_item")
        self.assert_passes("gate_refused_refused")
        self.assert_passes("gate_refused_effective_target_absent")
        self.assert_passes("gate_refused_next_is_not_the_uploaded_land")
        self.assert_passes("gate_refused_holds_at_the_boundary")
        self.assert_passes("gate_refused_never_advances_to_land")
        self.assert_passes("gate_refused_stored_pattern_unchanged")

    # --- The ground-release gate and the adapter --------------------------------------------

    def test_the_ground_release_gate_holds_only_a_refused_opted_in_plan(self):
        for suffix in GROUND_RELEASE_FUNCTION_SUFFIXES:
            with self.subTest(case=suffix):
                self.assert_passes("ground_release_%s" % suffix)

    def test_with_the_feature_off_the_plan_is_inspectable_and_the_release_is_free(self):
        """Off means the uploaded mission is flown as it always was, and still nowhere near a target."""
        self.assert_passes("disabled_publishes_inspectable_plan")
        self.assert_passes("disabled_target_enabled_false")
        self.assert_passes("disabled_not_blocked")

    def test_with_the_feature_off_the_uploaded_mission_is_the_one_that_is_flown(self):
        """The other half of the promise, read where it can be read: at the setpoints.

        The derivation does not consult the opt-in -- on purpose, so a disabled plan stays
        inspectable -- which is what makes the driven setpoints the only place the "flown as
        uploaded" claim can be checked. `disabled_flight_target_valid` is asserted first for that
        reason: there *was* an effective target for the navigator to write into these items, and the
        setpoints are the evidence that it did not write it.
        """
        self.assert_passes("disabled_flight_target_valid")
        self.assert_passes("disabled_flight_loiter_setpoint_is_the_uploaded_center")
        self.assert_passes("disabled_flight_loiter_setpoint_not_the_effective_center")
        self.assert_passes("disabled_flight_land_setpoint_is_the_uploaded_land")
        self.assert_passes("disabled_flight_proceeds_to_the_uploaded_land")

    def test_with_the_feature_on_and_the_declarations_missing_the_release_is_held(self):
        self.assert_passes("enabled_refused_is_blocked")
        # The second setup armed a declaration block with the runway geometry removed, and those
        # parameters have to have reached the store for the refusal to be about the geometry.
        for suffix in PARAM_SUFFIXES:
            with self.subTest(parameter=suffix):
                self.assert_passes("ground_release_blocked_%s" % suffix)

    def test_the_adapter_reports_the_session_identity_and_the_refusal_text(self):
        for suffix in ADAPTER_SUFFIXES:
            with self.subTest(claim=suffix):
                self.assert_passes("adapter_%s" % suffix)

    # --- The harness is anchored to the firmware it claims to bind --------------------------

    def test_the_build_links_the_production_navigator_rather_than_a_stand_in(self):
        module_source = Path(__file__).read_text(encoding="utf-8")
        for directory, name in PRODUCTION_SOURCES:
            path = directory / name
            with self.subTest(source=name):
                self.assertTrue(path.exists(), "%s is missing" % path)
                self.assertGreater(path.stat().st_size, 0, "%s is empty" % path)
                self.assertIn('"%s"' % name, module_source,
                              "the build stopped naming the production %s" % name)
        # The navigator's own translation units are named in one explicit list, so the compile line
        # cannot shrink by a rename that the source list silently followed.
        for name in NAVIGATOR_SOURCE_NAMES:
            with self.subTest(navigator_source=name):
                self.assertIn('"%s"' % name, module_source,
                              "the build stopped naming the navigator source %s" % name)

    def test_the_harness_asserts_the_production_caller_it_depends_on(self):
        """Pins the two call sites the binding is: derive before conversion, apply before conversion."""
        mission = MISSION_CPP.read_text(encoding="utf-8")
        self.assertIn("applyPhase5LandingOverlay(", mission,
                      "mission.cpp no longer applies the effective targets at the mission boundary")
        self.assertIn("updatePhase5LandingPlan(hrt_absolute_time());", mission,
                      "mission.cpp no longer derives the plan from the runtime inputs")
        # Both have to sit before the item becomes a position setpoint, or the overlay would be
        # rewriting an item that has already been flown this cycle.
        apply_at = mission.index("applyPhase5LandingOverlay(")
        convert_at = mission.index("mission_item_to_position_setpoint(_mission_item, &pos_sp_triplet->current);")
        self.assertLess(apply_at, convert_at,
                        "the overlay moved after setpoint conversion, so it no longer affects the "
                        "setpoints the vehicle flies")
        derive_at = mission.index("updatePhase5LandingPlan(hrt_absolute_time());\n\n\t/* Get mission item")
        self.assertLess(derive_at, apply_at,
                        "the plan is no longer established before the overlay applies it")

    def test_the_harness_drives_the_real_navigator_mode_entry_point(self):
        harness = HARNESS_SOURCE.read_text(encoding="utf-8")
        for fragment, why in (
            ("NavigatorMode::run(active)", "the production activation driver the harness calls"),
            ("NavigatorMode::run()", "the production driver the harness documents itself as replacing"),
            ("Mission::setActiveMissionItems", "the production caller under test"),
            ("on_inactive", "the pre-release seam a refused plan is published on"),
            ("is_mission_item_reached_or_completed", "the native reach test"),
            ("DatamanCache", "the mission store the navigator reads items through"),
            ("LandingGeometry::reprojectToGlobal", "the production geodesy, called rather than mirrored"),
            ("LandingSession::projectToLocal", "the production frame conversion, called rather than mirrored"),
        ):
            with self.subTest(fragment=fragment):
                self.assertIn(fragment, harness,
                              "the harness stopped exercising %s" % why)

    def test_the_harness_links_the_native_tangent_rewrite_rather_than_reimplementing_it(self):
        """The tangent exit is production code in the link, not a formula copied into the harness."""
        harness = HARNESS_SOURCE.read_text(encoding="utf-8")
        self.assertIn(MISSION_BLOCK_CPP.name, NAVIGATOR_SOURCE_NAMES,
                      "the compile line no longer links the native tangent rewrite")
        for fragment, why in (
            ("bearing -= inner_angle", "the clockwise tangent branch"),
            ("bearing += inner_angle", "the counter-clockwise tangent branch"),
            ("curr_sp.loiter_direction_counter_clockwise", "the orbit direction source"),
        ):
            with self.subTest(fragment=fragment):
                self.assertIn(fragment, MISSION_BLOCK_CPP.read_text(encoding="utf-8"),
                              "mission_block.cpp no longer contains %s" % why)
        # And the harness must not carry a copy of it: the point is that PX4's own code ran.
        for fragment in ("inner_angle", "acosf", "acos("):
            with self.subTest(copied=fragment):
                self.assertNotIn(fragment, harness,
                                 "the harness reimplements the tangent rewrite instead of linking it")

    def test_the_ground_release_branch_holds_the_aircraft_and_alarms(self):
        """What the mode manager *does* with the gate's answer, executed rather than read.

        The gate is only real if a withheld release reaches the aircraft as neutral outputs and
        reaches the operator as an alarm, and both of those live in
        `FixedWingModeManager::control_auto_takeoff()`. The harness links that translation unit and
        drives its `Run()` with the state a running PX4 has at the release -- on the ground, armed,
        in AUTO_TAKEOFF, the takeoff setpoint current -- so each name below is an observation of the
        production branch. The three that matter are the ones a source scan could not make: that the
        hold commands no throttle and no pitch and leaves the wheel neutral, that the alarm fired on
        the cycle the hold did, and that no hold initialized the takeoff.
        """
        self.assert_passes("manager_release_param_runway_takeoff")
        self.assert_passes("manager_release_param_feature_enabled")
        self.assert_passes("manager_release_param_alignment_disabled")
        self.assert_passes("manager_release_session_opened")
        # Nothing published for this flight yet: held, and the alarm says which of the two that is.
        self.assert_passes("manager_release_no_verdict_holds_neutral")
        self.assert_passes("manager_release_no_verdict_alarms_pending")
        # A verdict for this flight: released, which is what makes the holds above statements about
        # the gate rather than about a takeoff controller that never releases anything. The release is
        # taken through the Commander handshake -- see `test_the_ground_release_asks_commander` -- so
        # this check is the end of the ask/answer/install sequence rather than the whole of it.
        self.assert_passes("manager_release_matching_verdict_releases")
        # A verdict nobody is still publishing: the release does not survive on memory alone.
        self.assert_passes("manager_release_stale_verdict_holds_neutral")
        self.assert_passes("manager_release_stale_verdict_alarms_pending")
        # A verdict for this flight that refuses: held, and the alarm names the reason rather than
        # the absence of a plan, because those are two different things for the operator to fix.
        self.assert_passes("manager_release_refused_verdict_holds_neutral")
        self.assert_passes("manager_release_refused_verdict_alarms_refused")

    def test_the_ground_release_asks_commander_and_waits_for_the_answer(self):
        """A validated geometry is necessary for the release and is not sufficient for it.

        Commander is the only writer of the armed state and the only holder of the landing auto-disarm,
        so the session it later suppresses on has to be one Commander itself admitted, at a moment it
        can check. That moment is this boundary. The four checks below are the whole round trip,
        executed against the production `control_auto_takeoff()` rather than read out of it: the
        boundary holds and asks on the cycle a matching verdict arrives, it asks again under the *same*
        transaction when nothing answers, the ask names this flight's own boot nonce and armed session
        and this build's protocol version, and the roll begins only once an answer to that transaction
        is on the topic. The harness plays Commander here, which is a model of the answering side --
        what is under test is the boundary's half, and that half is production code.
        """
        # A matching verdict, and the release still closed: the ask is what is on the topic instead.
        self.assert_passes("manager_release_matching_verdict_asks_commander")
        # The ask, read off the topic the boundary publishes it on, bound to this flight.
        self.assert_passes("manager_release_request_names_this_flight")
        # Silence repeats the ask rather than advancing it: a transaction is a transaction until the
        # installation it is for either happens or lapses.
        self.assert_passes("manager_release_unanswered_request_holds_neutral")
        self.assert_passes("manager_release_unanswered_request_repeats_transaction")
        # And the answer, which is what the release above is then taken on.
        self.assert_passes("manager_release_commander_answers")

    def test_the_ground_release_gate_is_bound_to_the_flight_it_was_derived_for(self):
        """A verdict names a flight; one from another flight may not release this one.

        A plan is derived from the captures of one armed session and the items of one upload, so a
        verdict that names a different armed session, a different power-on or a different mission is
        not a stale copy of this flight's verdict -- it is a verdict about a flight that no longer
        exists. Each case below is the matching verdict with exactly one of those three identities
        replaced, so a hold can only be read as the binding it varies. The last check is what keeps
        the three from being explained by a run that has simply stopped releasing.
        """
        self.assert_passes("manager_release_foreign_session_holds_neutral")
        self.assert_passes("manager_release_foreign_session_identity_alarms_pending")
        self.assert_passes("manager_release_foreign_boot_nonce_holds_neutral")
        self.assert_passes("manager_release_foreign_mission_holds_neutral")
        self.assert_passes("manager_release_foreign_identity_releases_again")

    def test_a_normal_mission_completion_does_not_close_the_session(self):
        """The chain's other end, executed against the same production `Run()`.

        `Commander` answers an airborne mission that has run out by commanding `AUTO_LOITER`
        (`Commander.cpp:2124-2129`), so a chain test that accepted only `AUTO_TAKEOFF` and
        `AUTO_MISSION` closed the session at the end of every nominal flight -- and the rollout, no
        longer able to attest the session, then reported itself inactive, which is the one report that
        lets Commander clear the suppression it was holding the landing disarm for. The state's name
        does not separate the two endings; the mission's own result does, and every check below is an
        observation of the manager deciding that, not a reading of the predicate.

        The negatives are the other half of the claim and are why the correction is not simply "loiter
        is in the chain": an operator taking the vehicle out of the mission, a mission that failed, an
        ending reported after the vehicle was already loitering, an ending stamped at the entry rather
        than before it, and a completion the next armed flight would otherwise inherit all have to close
        the record.

        The two ends of the schedule are pinned as a pair, because either one alone is satisfied by a
        test of the reader rather than of the flight. `finished` and Commander's command into
        `AUTO_LOITER` are two independent publications and this module reads them on its own cycle, so
        the manager may read the completion while it is still in the mission
        (`..._completion_keeps_the_session`) or on the very cycle the loiter arrives
        (`..._read_on_the_transition_cycle_...`), and both are this mission's own ending because both
        compare the publisher's stamps. An ending stamped *after* the entry
        (`..._observed_outside_the_mission_is_not_one`) is a departure, and the comparison's own
        boundary -- an ending stamped *at* the entry, read on that cycle
        (`..._stamped_at_the_transition_is_not_answered_by_it`) -- is a departure too, which is what
        makes the comparison strict rather than a "was a completion seen" flag.
        """
        self.assert_passes("manager_mission_param_runway_takeoff")
        self.assert_passes("manager_mission_param_feature_enabled")
        self.assert_passes("manager_mission_param_rollout")
        self.assert_passes("manager_mission_param_alignment_disabled")
        self.assert_passes("manager_mission_session_opened")
        # The completion itself: the record is still the same armed session and carries no exit reason.
        self.assert_passes("manager_mission_completion_keeps_the_session")
        self.assert_passes("manager_mission_completion_records_no_exit_reason")
        # And the identity the rollout publishes is still this flight's, so the status a consumer reads
        # after the completion is about the same session rather than about a new one or none.
        self.assert_passes("manager_mission_completion_keeps_the_rollout_identity")
        # The landed transition is where the disarm dwell would run, so the claim has to hold there too.
        self.assert_passes("manager_mission_completion_survives_the_landing_transition")
        # The schedule ordering the state-gated latch lost: the completion and the transition read on
        # the same cycle, with no cycle in between spent in `AUTO_MISSION`.
        self.assert_passes("manager_mission_a_completion_read_on_the_transition_cycle_is_still_this_missions")
        # And the same ending with the estimator's sample stamped where a running PX4 stamps it --
        # before the navigator's result and so before the completion. The chain test has to answer
        # about the completion and Commander's transition, not about the sample the module consumed.
        self.assert_passes("manager_mission_a_completion_older_than_the_cycle_sample_is_still_this_missions")
        # The five endings that are not a completion. The second loiter is the one the correction
        # itself could have created: a completion carried past the loiter it answered would answer the
        # next entry as well, and the session would stop closing for the rest of the armed flight.
        self.assert_passes("manager_mission_operator_exit_closes_the_session")
        self.assert_passes("manager_mission_operator_exit_is_recorded_as_a_chain_exit")
        self.assert_passes("manager_mission_failed_mission_is_not_a_completion")
        self.assert_passes("manager_mission_a_completion_observed_outside_the_mission_is_not_one")
        self.assert_passes("manager_mission_a_second_loiter_is_not_answered_by_the_first_completion")
        self.assert_passes("manager_mission_a_completion_does_not_survive_a_disarm")
        # And the boundary the comparison is strict about: the ending stamped at the entry, read on
        # it. The check above is the shape of the exit; this one is the comparison.
        self.assert_passes("manager_mission_a_completion_stamped_at_the_transition_is_not_answered_by_it")

    def test_the_mode_manager_answers_the_go_around_command(self):
        """The hop the two halves of the go-around chain meet at, executed rather than assumed.

        `test_a_pre_flare_fault_on_the_land_leg_requests_the_native_go_around` establishes that the
        policy emits `VEHICLE_CMD_DO_GO_AROUND` and that the navigator turns an abort criterion into
        the indefinite loiter. Neither of those says the command becomes that criterion, and a run
        that publishes the criterion itself cannot say it -- a status the harness wrote is consistent
        with any handler. Here the whole mode manager runs instead: the command is published the way
        the policy publishes it, `Run()` is PX4's own handler, and the criterion is read off
        `position_controller_landing_status`, the topic the navigator subscribes to, alongside the
        event the operator is shown.

        The control is the cycle before the command -- same flight, same setpoint, nothing asked --
        which publishes no abort; without it an abort the landing controller happened to publish
        anyway would read as the command's doing.

        The fourth check is honestly weaker and is labelled as such. It flies the same command one
        setpoint earlier, where aborting a landing is meaningless, and asserts only that no abort is
        *left standing* -- because an abort accepted there is erased inside the same `Run()`, by
        `control_auto_loiter`'s "aborted landing complete" branch, before `managerCycle` can read the
        topic; and the operator event does not recover it, because the abort bit is still set from the
        LAND cycle above so `LandingAbort::announced()` is false for a re-abort. It is a smoke
        control, not the discriminator: the setpoint-type term of the precondition is held by the
        direct call to `goAroundAbortsLanding` in `scenario_fault_go_around`, which does fail when
        that term is removed.
        """
        self.assert_passes("manager_go_around_without_the_command_no_abort")
        self.assert_passes("manager_go_around_aborts_the_landing")
        self.assert_passes("manager_go_around_announces_the_operator_abort")
        self.assert_passes("manager_go_around_at_a_loiter_leaves_no_standing_abort")

    def test_the_operator_visible_reason_text_is_still_produced_by_the_refusal(self):
        """The alarm's event id is recorded by name, but the reason it carries is a token.

        The harness compares event *ids*, which are hashes of the production names, so a rename is
        caught there. What no host build can observe is the text the operator reads, so the two
        places that produce it are pinned in the source: the feature-off path that must not alarm at
        all, and the token the refused alarm carries.
        """
        manager = FW_MODE_MANAGER_CPP.read_text(encoding="utf-8")
        # The call site wraps in the source, so it is matched against a whitespace-collapsed copy
        # rather than against the layout it happens to have today.
        collapsed = " ".join(manager.split())
        for fragment, why in (
            ("reasonToken(_phase5_plan_reason)", "the operator-visible reason text"),
            ("if (!_param_p5g_en.get())", "the feature-off release path"),
        ):
            with self.subTest(fragment=fragment):
                self.assertIn(fragment, collapsed,
                              "the ground-release path lost %s" % why)
        plan = PLAN_H.read_text(encoding="utf-8")
        self.assertIn("groundReleaseBlocked", plan,
                      "the gate the mode manager calls is no longer declared")

    # --- G004: the geometry can be lost after the release --------------------------------------

    def test_an_invalid_geometry_before_release_inhibits_the_release_with_an_alarm(self):
        """The ground case: the release is held, and *nothing* is commanded.

        The accepted geometry is withdrawn while the aircraft is still on the runway, one cycle after
        a cycle in which it was accepted -- so the hold below is the loss being answered and not a
        flight that never had a geometry. The distinction the checks draw is between what the operator
        is told and what the aircraft is asked to do: an alarm, a cause naming the session, and a
        severity that does not require the operator to take over an aircraft that is parked. A
        warning is the honest severity here, and escalating it would be training the operator to
        ignore the severity that means something.
        """
        self.assert_passes("fault_ground_accepted_before_the_loss")
        self.assert_passes("fault_ground_phase_is_on_ground")
        self.assert_passes("fault_ground_action_is_inhibit_release")
        self.assert_passes("fault_ground_fault_is_reported")
        self.assert_passes("fault_ground_cause_is_the_session")
        self.assert_passes("fault_ground_severity_is_warning")
        self.assert_passes("fault_ground_operator_not_required")
        # Both halves of "no command": the topic was never published *and* the policy's own count is
        # zero, so a command published and then not counted cannot pass this.
        self.assert_passes("fault_ground_no_command_issued")
        self.assert_passes("fault_ground_usable_now_is_false")

    def test_an_airborne_fault_before_land_requests_a_hold_and_reads_the_answer_back(self):
        """The same loss in the air, before LAND is the active setpoint: ask PX4 to hold, then check.

        The two runs are one flight with two PX4 answers, and the pair is the claim. The unconfirmed
        run is the one the shipped parameter produces: the aircraft is asked, no transition is
        observed, and the topic says so -- `unresolved_watchdog`, still operator-required, never
        `confirmed`. The confirmed run publishes the acknowledgement and the mode, and only then does
        the verdict become `confirmed` and drop the operator requirement. Neither run may report a
        mitigation the other earns, which is why the "never reports mitigation" check is asserted
        here rather than left to the policy suite: it is the navigator's cycle that has to feed the
        policy the observation.
        """
        for label in ("fault_hold_unconfirmed", "fault_hold_confirmed"):
            with self.subTest(run=label):
                self.assert_passes(label + "_action_is_request_hold")
                self.assert_passes(label + "_phase_is_airborne")
                self.assert_passes(label + "_fault_is_reported")
                self.assert_passes(label + "_cause_is_the_session")

        self.assert_passes("fault_hold_unconfirmed_watchdog_is_unresolved")
        self.assert_passes("fault_hold_unconfirmed_unconfirmed_stays_operator_required")
        self.assert_passes("fault_hold_unconfirmed_unconfirmed_never_reports_mitigation")
        self.assert_passes("fault_hold_unconfirmed_no_retry_while_the_bound_is_unresolved")

        self.assert_passes("fault_hold_confirmed_transition_is_confirmed")
        self.assert_passes("fault_hold_confirmed_confirmed_reports_the_mitigation")
        self.assert_passes("fault_hold_confirmed_confirmed_drops_operator_required")

    def test_the_hold_is_a_native_reposition_at_a_floor_not_below_the_aircraft(self):
        """What the request actually is, read off the published command rather than off the verdict.

        `VEHICLE_CMD_DO_REPOSITION` with `param2 == 1` is PX4's own "switch to the requested mode"
        form, which is what keeps the hold inside the native mode machinery instead of being a
        setpoint injected behind it. The altitude floor is checked against the aircraft's own altitude
        at the moment of the request: a hold computed below the vehicle is a descent request, which is
        the opposite of the branch's purpose and would be indistinguishable from success by status
        alone.
        """
        for label in ("fault_hold_unconfirmed", "fault_hold_confirmed"):
            with self.subTest(run=label):
                self.assert_passes(label + "_reposition_is_published")
                self.assert_passes(label + "_reposition_switches_the_mode")
                self.assert_passes(label + "_reposition_holds_at_a_floor_not_below_the_vehicle")
                # The fault may not move the geometry it faults about: a policy that answered a lost
                # attestation by re-deriving would be flying a target nobody accepted.
                self.assert_passes(label + "_accepted_targets_are_untouched")

        match = re.search(r"param7=(?P<floor>[0-9.]+) vehicle_alt=(?P<alt>[0-9.]+) "
                          r"expected=(?P<expected>[0-9.]+) land=(?P<land>[0-9.]+) clearance=(?P<clr>[0-9.]+)",
                          self.detail("fault_hold_confirmed_reposition_holds_at_a_floor_not_below_the_vehicle"))
        self.assertIsNotNone(match, "the floor detail no longer reports the terms of the max()")
        floor, alt = float(match.group("floor")), float(match.group("alt"))
        expected = float(match.group("expected"))
        clearance_floor = float(match.group("land")) + float(match.group("clr"))
        self.assertGreaterEqual(floor, alt,
                                "the hold's altitude floor is below the aircraft that asked for it")
        # The whole expression, not a restatement of it: `max(land + clearance, current)`. Asserting
        # only `floor >= alt` cannot separate the two terms, and in this run the clearance is the
        # larger one, so a policy that had dropped the vehicle's altitude would satisfy it for free.
        self.assertAlmostEqual(floor, expected, delta=1.0,
                               msg="the commanded floor is not max(land + clearance, current)")
        self.assertAlmostEqual(expected, max(clearance_floor, alt), delta=1.0,
                               msg="the run no longer holds the two terms the max() is taken over")

        # The other term, and the only run where it decides: the aircraft is above `land + clearance`,
        # so the clearance term alone would have commanded it down. Both halves are asserted -- the
        # floor is at the aircraft, and the clearance on its own would have been below it -- so this
        # cannot pass by becoming a second copy of the run above.
        high = re.search(r"param7=(?P<floor>[0-9.]+) vehicle_alt=(?P<alt>[0-9.]+) "
                         r"clearance_floor=(?P<clrfloor>[0-9.]+)",
                         self.detail("fault_hold_high_the_vehicle_term_decides_the_floor"))
        self.assertIsNotNone(high, "the high-altitude hold no longer reports the terms")
        self.assertGreaterEqual(float(high.group("floor")), float(high.group("alt")),
                                "the high-altitude hold's floor is below the aircraft")
        self.assertLess(float(high.group("clrfloor")), float(high.group("alt")),
                        "the aircraft is not above the clearance, so this run cannot tell the two "
                        "terms of the max() apart and is not exercising the vehicle term at all")

        # One request: a confirmed mitigation is not retried, and the unconfirmed run has no bound to
        # expire so it does not retry either -- an unresolved bound is not a licence to keep asking.
        self.assert_passes("fault_hold_confirmed_confirmed_stops_at_one_command")

    def test_the_hold_is_commanded_from_this_cycles_position_and_certified_at_the_requested_place(self):
        """The three findings about the command's datum rather than about the branch taken.

        G004-1 -- the hold's coordinate comes from the aircraft's global position, and the fault monitor
        runs before `MissionBase::on_active()`, the only other refresher of that subscription. A
        position that arrives in the same cycle as the invalidation is therefore one cycle late without
        a refresh of the monitor's own, and the operator is told the aircraft is holding at the place it
        has already left. The run moves the vehicle and withdraws the attestation together, because that
        is the only ordering in which the lag is observable: by the next cycle the base class has
        refreshed the subscription itself and the run stops separating the two policies.

        G004-2 -- with the LAND item's altitude unreadable the hold falls back to the aircraft's own
        altitude. Sending the command there is right; certifying the transition there is not, because
        the fallback establishes no clearance over the landing site and a loiter that satisfies it is
        evidence of nothing. The run answers the request exactly as the confirming hold does, so the
        clearance is the only thing missing.

        G004-3 -- a loiter setpoint already installed satisfies every other term of the proof on its
        own, so position is what separates "the requested hold was installed" from "the mission's own
        loiter is still running". Both directions are checked here, so the negative cannot pass by the
        term having been made impossible to satisfy.
        """
        # --- G004-1: the command's coordinate is this cycle's vehicle position --------------------
        self.assert_passes("fault_hold_current_position_action_is_request_hold")
        self.assert_passes("fault_hold_current_position_reposition_is_published")
        # The scenario's own control, and it has to be a real measurement rather than a restatement of
        # the offset: if the move did not happen, the check below would be comparing a position against
        # itself and would pass on the unfixed policy.
        self.assert_passes("fault_hold_current_position_the_probe_moved_the_vehicle")
        self.assert_passes("fault_hold_current_position_reposition_holds_at_the_current_position")

        current = re.search(r"to_vehicle=(?P<to_vehicle>[0-9.]+) to_previous=(?P<to_previous>[0-9.]+)",
                            self.detail("fault_hold_current_position_reposition_holds_at_the_current_position"))
        self.assertIsNotNone(current, "the current-position check no longer reports both distances, so "
                                      "it cannot say which position the command was built from")
        # The discriminating half: the two candidate positions are far enough apart that a command
        # built from the stale sample is distinguishable from one built from the current sample. Without
        # this the check would pass on either policy.
        self.assertGreater(float(current.group("to_previous")), 20.0,
                           "the command's coordinate is not distinguishable from the pre-move position, "
                           "so this run cannot observe the one-cycle lag it exists to catch")
        self.assertLessEqual(float(current.group("to_vehicle")), 1.0,
                             "the hold was not commanded at the aircraft's current position")

        # --- G004-2: no readable clearance, no confirmation ---------------------------------------
        self.assert_passes("fault_hold_no_datum_the_land_item_is_the_one_edited")
        self.assert_passes("fault_hold_no_datum_action_is_request_hold")
        self.assert_passes("fault_hold_no_datum_the_clearance_could_not_be_established")
        self.assert_passes("fault_hold_no_datum_the_fallback_is_the_vehicle_altitude")
        self.assertIn("datum_available=0",
                      self.detail("fault_hold_no_datum_the_clearance_could_not_be_established"),
                      "the run no longer reports whether the clearance datum was available, so a "
                      "policy that had established one would also pass this check")
        self.assert_passes("fault_hold_no_datum_no_clearance_is_not_confirmed")
        self.assert_passes("fault_hold_no_datum_no_clearance_stays_operator_required")

        # --- G004-3: the setpoint has to be at the requested place --------------------------------
        self.assert_passes("fault_hold_wrong_position_action_is_request_hold")
        self.assert_passes("fault_hold_wrong_position_reposition_is_published")
        self.assert_passes("fault_hold_wrong_position_the_datum_and_the_setpoint_are_separated")
        # The control that gives the negative result its meaning: every term *but* position holds, so
        # the position is the only thing between this run and a confirmed transition. Without it the run
        # would also pass on a setpoint of the wrong type or below the commanded altitude, and would say
        # nothing about the term it exists to exercise.
        self.assert_passes("fault_hold_wrong_position_every_other_term_holds")

        separated = re.search(r"separation=(?P<separation>[0-9.]+)",
                              self.detail("fault_hold_wrong_position_the_datum_and_the_setpoint_are_separated"))
        self.assertIsNotNone(separated, "the separation check no longer reports the distance, so it "
                                        "cannot show that the two places are told apart at all")
        # Tied to the production tolerance rather than to a number chosen here: if the two places are
        # within it, a policy that never looked at position would satisfy the term for free.
        self.assertGreater(float(separated.group("separation")), 5.0,
                           "the hold's datum and the installed setpoint are inside the tolerance the "
                           "transition proof allows, so this run would pass on a policy that never "
                           "compared their positions")

        self.assert_passes("fault_hold_wrong_position_a_loiter_elsewhere_is_not_confirmed")
        self.assert_passes("fault_hold_wrong_position_a_loiter_elsewhere_stays_operator_required")

        # ...and the positive direction of the same term, so the two negatives above cannot pass by the
        # position term having been made impossible: a hold whose setpoint *is* at the requested place
        # still confirms. The pair is what makes the term discriminating rather than merely strict.
        self.assert_passes("fault_hold_confirmed_transition_is_confirmed")

    def test_a_pre_flare_fault_on_the_land_leg_requests_the_native_go_around(self):
        """Past LAND activation the answer changes shape: the native abort, not a reposition.

        The mission is on the LAND leg and the vehicle is not flaring, so this is the last moment at
        which a go-around is still deliverable. The command has to be PX4's own go-around -- a
        reposition here would be a competing airborne setpoint alongside a landing already under way,
        which is exactly what the task forbids -- and it must not be reported as confirmed on the
        strength of having been published, because nothing in this run says PX4 acted on it.
        """
        self.assert_passes("fault_go_around_mission_is_on_the_land_leg")
        self.assert_passes("fault_go_around_phase_is_land_active")
        self.assert_passes("fault_go_around_action_is_request_go_around")
        self.assert_passes("fault_go_around_go_around_is_published")
        self.assert_passes("fault_go_around_go_around_is_not_a_reposition")
        # ...and it is asserted against the transport, not against the go-around itself: the check
        # only means something if a reposition would have been seen had one been published, so the
        # detail has to report that none was.
        self.assertIn("reposition_seen=0", self.detail("fault_go_around_go_around_is_not_a_reposition"),
                      "the check no longer reports whether a reposition was seen, so it cannot "
                      "distinguish a go-around from a go-around published alongside a reposition")
        self.assert_passes("fault_go_around_go_around_is_not_reported_as_confirmed")
        self.assert_passes("fault_go_around_go_around_before_the_flare_is_not_the_point_of_no_return")

        # The second run is the same request with PX4's answer published, and it is what makes the
        # pair a statement about the confirmation rule rather than about a policy that never confirms
        # anything. Be exact about which half is which, because they are two halves of one chain.
        # *This* scenario decides -- through the production function the mode manager's handler calls,
        # against the command on the transport and the navigator's own flight state -- whether the
        # command is one PX4 aborts on, and publishes the criterion that follows; what it establishes
        # past that is the navigator half, where `do_abort_landing()` replaces the LAND item with the
        # indefinite loiter. The hop from the criterion to the topic the navigator reads is the
        # harness's here, because running the whole mode manager on this path would republish the
        # session record the scenario faults on. `test_the_mode_manager_answers_the_go_around_command`
        # drives the real handler through `Run()` for that hop, on the other side of it.
        self.assert_passes("fault_go_around_confirmed_go_around_is_published")
        self.assert_passes("fault_go_around_confirmed_go_around_is_not_reported_as_confirmed")
        self.assert_passes("fault_go_around_confirmed_transition_is_confirmed")
        self.assert_passes("fault_go_around_confirmed_confirmed_reports_the_mitigation")
        self.assert_passes("fault_go_around_confirmed_confirmed_drops_operator_required")
        self.assert_passes("fault_go_around_confirmed_abort_is_the_indefinite_loiter")
        self.assert_passes("fault_go_around_confirmed_abort_loiter_is_the_active_setpoint")
        # The abort rewrites the working copy the navigator is flying, not the upload.
        self.assert_passes("fault_go_around_confirmed_abort_leaves_the_stored_mission_alone")
        # The producer half of the criterion, up to the point the navigator can see it: whether the
        # command on the transport is one PX4 aborts a landing on is decided by the production
        # function `FixedWingModeManager::vehicle_command_poll()` calls, against the navigator's own
        # live flight state. The control beside it says the same function refuses the same command one
        # setpoint earlier.
        self.assert_passes("fault_go_around_confirmed_go_around_is_a_command_px4_aborts_on")
        self.assert_passes("fault_go_around_confirmed_go_around_at_a_loiter_is_not_an_abort")

    def test_a_fault_past_the_flare_keeps_the_native_landing_and_records_the_limit(self):
        """Past the flare nothing further is commanded, so the honest answer is the alarm.

        This is the branch that must *not* act, and the reason is policy rather than a platform
        lockout -- a distinction worth keeping straight, because the wrong version of it is reassuring
        in the wrong direction. PX4's flare lockout refuses *automatic* abort criteria; it exempts
        `ABORTED_BY_OPERATOR`, and `VEHICLE_CMD_DO_GO_AROUND` maps to exactly that criterion, so a
        go-around sent from here would still be honoured. It is withheld because the approved
        post-flare behaviour is to keep the native landing. What must not happen either way is
        reporting a command that was never sent as a mitigation: that would be a claim of autonomous
        descent prevention for an intervention the vehicle never received. So the native landing is
        left alone, the severity is critical, the operator is required, and the limitation is named as
        the reason rather than being carried as a generic fault.
        """
        self.assert_passes("fault_flare_phase_is_flaring")
        self.assert_passes("fault_flare_action_keeps_the_native_landing")
        self.assert_passes("fault_flare_no_abort_is_commanded_past_the_flare")
        self.assert_passes("fault_flare_point_of_no_return_is_recorded")
        self.assert_passes("fault_flare_point_of_no_return_is_the_reason")
        self.assert_passes("fault_flare_severity_is_critical")
        self.assert_passes("fault_flare_operator_is_required")

    def test_a_refused_plan_and_a_disabled_opt_in_are_out_of_scope_for_the_fault_policy(self):
        """The refusal path and the fault path may not fight over the same aircraft.

        A geometry that was never accepted is the navigator's own hold-and-end case, and answering it
        with an airborne abort would replace a hold the operator understands with one they do not. So
        the refused drive is asserted to have actually refused -- otherwise "never faults" would be a
        statement about a run that never got far enough to fault -- and the disabled arming is a
        separate label because it arms the parameter block a second time.

        "Never faults" is only a claim about the navigator if the navigator ran, so the run count is
        asserted with it. The observation cycles the same mode object that drove the refusal, after
        the boundary ended the mission; a fresh `HarnessMission` would have an empty mission store and
        would satisfy every "no fault" check for entirely the wrong reason.
        """
        self.assert_passes("fault_out_of_scope_refused_plan_was_refused")
        self.assert_passes("fault_out_of_scope_refused_plan_was_watched_while_running")
        self.assert_passes("fault_out_of_scope_refused_plan_never_faults")
        self.assert_passes("fault_out_of_scope_refused_plan_is_never_commanded")
        self.assert_passes("fault_out_of_scope_refused_plan_has_no_accepted_geometry")
        self.assert_passes("fault_out_of_scope_refused_plan_still_reports_the_pattern")
        self.assert_passes("fault_out_of_scope_disabled_never_faults")
        self.assert_passes("fault_out_of_scope_disabled_reports_itself_disabled")

    def test_a_local_origin_refresh_reprojects_the_published_targets(self):
        """The frame the estimator works in moves; the accepted targets do not, and the pair moves.

        The accepted targets are held in WGS84 and injected in WGS84, so a local-origin refresh --
        a new origin, a bumped reset counter, the same session and the same mission -- cannot move
        them, and a policy that faulted here would abort a flight over an estimator housekeeping
        event. The second half is the one that is easy to get wrong in the other direction. The local
        pair published for the vehicle is a *statement in a frame*, and the frame has moved: leaving
        the numbers alone publishes a point that is no longer the accepted one, under a field that
        says nothing about which frame it is in. So the pair is the accepted targets projected into
        the new origin, the message reports the frame it is in along with the refresh count, and it
        is checked against the WGS84 pair on the same message rather than against a copy kept here.

        The two ends are checked together on purpose. Locked WGS84 with a moved local pair is a
        reprojection; locked WGS84 with an unmoved local pair is the bug this replaced, and the last
        check is what tells them apart.
        """
        self.assert_passes("fault_origin_refresh_refresh_does_not_fault")
        self.assert_passes("fault_origin_refresh_refresh_does_not_command")
        self.assert_passes("fault_origin_refresh_refresh_keeps_the_flight_usable")
        self.assert_passes("fault_origin_refresh_refresh_starts_in_the_captured_frame")
        self.assert_passes("fault_origin_refresh_refresh_locks_the_accepted_wgs84_targets")
        self.assert_passes("fault_origin_refresh_refresh_reports_the_refreshed_frame")
        self.assert_passes("fault_origin_refresh_refresh_reprojects_the_published_targets")
        self.assert_passes("fault_origin_refresh_refresh_moves_the_published_local_pair")

    def test_an_identity_that_moves_under_a_locked_plan_is_answered_in_the_air(self):
        """An accepted geometry has one identity, and the flight is released on that one.

        The plan lock exists because the captures behind an accepted geometry are only fresh for a
        bounded time after the handoff: deriving again in flight would refuse a geometry that was
        already validated on the ground and already released. Dropping the lock when the flight
        identity changes therefore has to be a *ground* rule. An identity that moves in the air is not
        a new flight being set up -- there is no next attempt to set up -- it is this flight losing the
        geometry it was released on, and the answer is the fault policy's: the geometry is kept rather
        than replaced, the accepted-ever latch survives so the loss is visible at all, the verdict
        names a session mismatch, and a native hold is commanded.

        What makes the pair discriminating is what is checked beside the fault. The published targets
        are unchanged and the provenance published with them still names the flight the release was
        granted for. A navigator that re-derived would restate that identity from the record that
        arrived, `session_matches` would be true again, no latch would form, and the flight would go on
        flying a geometry nobody accepted for it with nothing on either topic to say so -- which is the
        state these checks exist to make impossible.

        The ground run is the control in the other direction. Nothing has been released there, the
        release gate is holding the roll until a verdict for the new identity exists, so the same
        identity change must be derived again -- under the new identity, and with no fault and no
        command. Without it, a navigator that simply never dropped the lock would pass the in-flight
        pair and wedge the gate.
        """
        for label in ("fault_identity_airborne", "fault_identity_mission"):
            self.assert_passes("%s_accepted_before_the_loss" % label)
            self.assert_passes("%s_fault_is_reported" % label)
            self.assert_passes("%s_cause_is_the_mismatch" % label)
            self.assert_passes("%s_action_is_request_hold" % label)
            self.assert_passes("%s_phase_is_airborne" % label)
            self.assert_passes("%s_usable_now_is_false" % label)
            self.assert_passes("%s_reposition_is_published" % label)
            self.assert_passes("%s_accepted_targets_are_untouched" % label)
            self.assert_passes("%s_the_target_still_names_the_flight" % label)

        self.assert_passes("fault_identity_ground_accepted_before_the_loss")
        self.assert_passes("fault_identity_ground_the_plan_is_derived_for_the_new_identity")
        self.assert_passes("fault_identity_ground_the_flight_stays_usable")
        self.assert_passes("fault_identity_ground_no_fault_from_the_new_identity")
        self.assert_passes("fault_identity_ground_no_command_from_the_new_identity")

    def test_the_transition_watchdog_is_bounded_and_expires_into_a_takeover(self):
        """With a bound, an unanswered request stops being a request and becomes an alarm.

        The bound is set to a synthetic 50 ms here precisely because the shipped one is 0: this run's
        job is to prove the expiry *path* is reachable and bounded, and the checks below are that a
        second attempt happens, that it is the last one, that the expiry is reported as a timeout
        rather than as a transition, that it escalates to critical and requires the operator, and --
        the claim that matters most -- that it still does not say the descent was prevented. A policy
        that reported a prevention it could not verify would be certifying an abort it never saw.
        """
        self.assert_passes("fault_watchdog_bound_is_readable")
        self.assert_passes("fault_watchdog_bound_is_reported_back")
        self.assert_passes("fault_watchdog_attempt_expires_and_retries")
        self.assert_passes("fault_watchdog_attempts_are_bounded")
        self.assert_passes("fault_watchdog_expiry_escalates_to_critical")
        self.assert_passes("fault_watchdog_expiry_is_reported_as_a_timeout")
        self.assert_passes("fault_watchdog_expiry_requires_the_operator")
        self.assert_passes("fault_watchdog_expiry_does_not_claim_the_descent_was_prevented")
        self.assert_passes("fault_watchdog_at_most_two_commands_published")

        reported = re.search(r"bound_s=(?P<bound>[0-9.]+) unresolved=(?P<unresolved>\d)",
                             self.detail("fault_watchdog_bound_is_reported_back"))
        self.assertIsNotNone(reported, "the bound detail no longer reports both fields")
        self.assertGreater(float(reported.group("bound")), 0.0,
                           "the scenario set no bound, so the expiry it observes is not the "
                           "scenario's own")
        self.assertEqual(reported.group("unresolved"), "0",
                         "a bound was set and the topic still calls it unresolved")

        attempts = re.search(r"attempts=(?P<attempts>\d+)", self.detail("fault_watchdog_attempts_are_bounded"))
        self.assertIsNotNone(attempts, "the bounded-attempts detail no longer reports the count")
        self.assertEqual(int(attempts.group("attempts")), 2,
                         "the bounded attempt count changed shape; it is the whole bound")

    def test_the_watchdog_bound_ships_unresolved_and_this_suite_says_so(self):
        """The parameter that bounds the wait has no measured value on this airframe, and none is invented.

        `P5G_ABRT_WDOG` bounds how long an unanswered abort request is waited on before it is escalated.
        Its shipped value is 0 -- unresolved -- because no developmental SITL run has measured PX4's
        landing-abort transition latency here, and a number picked without that measurement would
        certify aborts nobody observed. The scenario above sets a synthetic bound to exercise the
        expiry path; this test is the reason that value cannot leak into the shipped default. When a
        measurement exists, this assertion and the parameter move together, and the citation goes in
        `docs/phase5_g004_landing_faults.md`.
        """
        params = (SRC_DIR / "modules" / "fw_mode_manager" / "fw_mode_manager_params.c")
        source = params.read_text(encoding="utf-8")
        match = re.search(r"PARAM_DEFINE_FLOAT\(\s*P5G_ABRT_WDOG\s*,\s*([0-9.]+)f?\s*\)", source)
        self.assertIsNotNone(match, "P5G_ABRT_WDOG is no longer defined")
        self.assertEqual(float(match.group(1)), 0.0,
                         "P5G_ABRT_WDOG gained a value; it may only be set from a measured PX4 "
                         "landing-abort transition latency, which then has to be cited")

    def test_the_generated_headers_came_from_the_generators_and_not_from_a_cache(self):
        """The generated headers are PX4's output, not this module's; only two files are hand-written.

        The first is the boardconfig stub, forced by a header the firmware build generates. The
        second is the unity translation unit, which is a concatenation of generated files. Both are
        asserted, so a third hand-written file cannot appear here unnoticed.
        """
        module_source = Path(__file__).read_text(encoding="utf-8")
        build_body = module_source.split("def build_and_run_harness", 1)[1].split("\nclass ", 1)[0]
        write_calls = [line.strip() for line in build_body.splitlines() if ".write_text(" in line]
        self.assertEqual(len(write_calls), 1,
                         "the build writes more than one file by hand: %s" % write_calls)
        self.assertIn('dirs["stub"] / "px4_boardconfig.h"', write_calls[0],
                      "the hand-written file is no longer the boardconfig stub: %s" % write_calls[0])
        unity_body = module_source.split("def write_unity_topics", 1)[1].split("\ndef ", 1)[0]
        unity_writes = [line.strip() for line in unity_body.splitlines() if ".write_text(" in line]
        self.assertEqual(len(unity_writes), 1,
                         "write_unity_topics writes more than the unity file: %s" % unity_writes)
        self.assertIn('"unity_topics.cpp"', unity_writes[0],
                      "write_unity_topics writes something other than the unity file")
        self.assertIn("dirs[\"uorb_sources\"].glob(\"*.cpp\")", unity_body,
                      "the unity file no longer concatenates the generated topic sources")

        generator_body = module_source.split("def generate_px4_headers", 1)[1].split("\ndef ", 1)[0]
        for generator in ("px_generate_uorb_topic_files.py", "combine.py", "generate.py",
                          "px_process_params.py", "px_generate_params.py"):
            with self.subTest(generator=generator):
                self.assertIn(generator, generator_body,
                              "the build stopped running PX4's own %s" % generator)
        self.assertIn("tempfile.TemporaryDirectory", module_source,
                      "the generated tree is no longer written into a throwaway directory")
        self.assertGreater(self.harness.topic_count, 200,
                           "the uORB generator produced far fewer topics than the tree defines")

    def test_the_harness_translation_unit_compiles_warning_free(self):
        """The build throws the compile stream away on success, so this has to be asserted to be true.

        `-Werror` is deliberately off for this build, because the firmware translation units it links
        emit warnings of their own that are not this suite's to fix. That leaves the harness's own
        translation unit unguarded, and a warning there is invisible: a successful compile prints
        nothing anyone reads. `sent_event_count()` was exactly that -- a dead static function that
        warned for as long as it existed -- and the claim in the build's own comment that this
        translation unit is warning-free was unfalsifiable until this test existed. It is asserted
        against the harness source specifically, not against the whole log, because failing on the
        firmware's pre-existing warnings would make this test unpassable for a reason that has nothing
        to do with the harness.
        """
        warnings = self.harness.compile_log.splitlines()
        from_harness = [line for line in warnings
                        if "warning:" in line and str(HARNESS_SOURCE) in line]
        self.assertEqual(from_harness, [],
                         "the harness's own translation unit emits warnings, and -Werror is off for "
                         "this build, so nothing else would fail on them:\n" + "\n".join(from_harness))

    def test_this_suite_only_compiles_and_runs_host_code(self):
        """The build recipe is the whole entry surface, so it is what gets pinned.

        A source-text scan for simulator words would be vacuous here -- this module's own docstring
        would match itself. `scripts/verify_phase5.py` already enforces the no-SITL boundary across
        every registered entrypoint, so the check that belongs *here* is that the commands this suite
        runs are host tools: PX4's own Python generators, a host compiler, and one host binary.
        """
        module_source = Path(__file__).read_text(encoding="utf-8")
        # Everything from the subprocess helper to the test class -- the build recipe, and nothing
        # from this test, whose own assertions would otherwise match themselves.
        body = module_source.split("def _run(", 1)[1].split("\nclass ", 1)[0]
        self.assertNotIn("shell=True", body, "a shell would widen what this suite can launch")
        self.assertIn('"gcc"', body, "the suite no longer compiles the POSIX CRC with a host compiler")
        self.assertIn('"g++"', body, "the suite no longer compiles with a host compiler")
        # Six: the uORB generator, libevents' `combine.py` and `generate.py`, the two parameter
        # generators, and -- only for the full-chain build -- PX4's own MAVLink generator, which is
        # what makes the wire bytes carry the CRCs the firmware would compute. The count is pinned
        # rather than the names so that the pinned list cannot drift out of step with the recipe.
        self.assertEqual(len(re.findall(r'"python3"', body)), 6,
                         "the set of PX4 generators this suite runs changed; it must be reviewed")
        self.assertIn('"python3", str(generator)', body,
                      "the uORB generator is no longer invoked by path")
        self.assertIn('"python3", str(MAVGEN)', body,
                      "the MAVLink codec is no longer generated by PX4's own generator")
        self.assertEqual(len(re.findall(r"subprocess\.run\(", body)), 3,
                         "the suite gained or lost a subprocess invocation; it must be reviewed")
        # The run command is assembled from the one host binary this suite builds, and the run itself
        # takes that command and nothing else. Both halves are pinned: a second binary would have to
        # be added to the command, and a second run would have to name it. Scoped to the build
        # function, because the generic subprocess helper takes a command too -- counting the whole
        # module would count that one and read as a second binary being launched.
        harness_body = body.split("def build_and_run_harness", 1)[1].split("\ndef ", 1)[0]
        self.assertEqual(len(re.findall(r"command = \[str\(binary\)\]", harness_body)), 1,
                         "the suite no longer builds its run command from the one host binary")
        self.assertEqual(len(re.findall(r"subprocess\.run\(\s*command\b", harness_body)), 1,
                         "the suite no longer runs exactly one host binary")
        for helper in ("_navigator_sources()", "_support_sources()", "_runway_sources()"):
            with self.subTest(helper=helper):
                self.assertIn(helper, body,
                              "the compile line no longer builds its source list from %s" % helper)


if __name__ == "__main__":
    unittest.main()
