"""Phase 5 tests for the post-landing wheel-steering arbiter and its disarm approval.

Phase 3 owns the nose wheel until the takeoff handoff. The native landing controller owns it from the
flare until touchdown. Nothing owned it *after* touchdown: `control_auto_landing_straight()` and
`control_auto_landing_circular()` publish `wheel_steering_enabled = true` with
`wheel_steering_heading_rad = NAN`, and NAN is defined by the attitude controller to *preserve* its
cached setpoint rather than clear it. A visual heading latched before or during the approach therefore
keeps driving the wheel through the whole rollout, with no freshness check, no session check, and
nothing in the telemetry that says so.

`runwaytakeoff::Phase5Rollout` is the arbiter for that window. It is deliberately not a second
steering law -- it computes no heading. It decides which of three existing things reaches the
*unchanged* `FixedwingAttitudeControl` wheel controller, and expresses that decision in fields that
controller already reads.

This module compiles the production arbiter and drives it through whole rollouts on the host. It is
the only place the policy is executed rather than merely read: the type is free of PX4 headers for
exactly this reason, and the include set that makes that possible is pinned below, because a stray
`#include` would silently move the whole policy out of test reach.

Three properties are worth naming here because they are the ones a plausible simplification gets
wrong, and each has a dedicated check in the harness:

  * **A release costs exactly one reset, held until the controller is seen to read it.**
    `wheel_steering_heading_rad = NAN` preserves the cache, so dropping visual authority by publishing
    NAN leaves the cached heading actuating. The only clearing mechanism in the tree is
    `wheel_steering_neutral = true` -- and the topic carrying it is latest-value, read by the wheel
    controller on a schedule of its own, so a neutral published once can pass without ever being read
    and the cached visual heading then survives a whole native NAN publish. The release is therefore a
    state, not a pulse: it is republished every cycle until the controller's own heartbeats show it
    read one. The harness counts *reset cycles* over hundreds of cycles after each release, so a
    release that never clears (stale heading drives the wheel) and one that re-clears every cycle
    (wheel held neutral forever) both fail; separately, the hold checks drive controllers that skip,
    stop, run slowly, or last ran before the release, so a hold cannot end on anything but a read.
  * **A latch belongs to its session.** A heading written by one armed session must never actuate in
    the next. When the session boundary falls on a cycle the arbiter cannot publish a release on --
    pre-landed, say -- the reset is *owed* rather than cancelled.
  * **An unverified stop is not a stop.** The disarm approval dwells on continuously valid settled
    speed. The harness reproduces the paused-dwell case (a sample goes invalid just before the bound)
    explicitly, because a policy that merely stops the clock passes every other check.

The suite also guards the two things it must never become: it must not start a simulator, and it must
not stop covering the untouched Phase 3 behaviour it depends on. `phase3_ground_alignment_state_test.py`
and the ROS contract suites remain the reference for that; the guards here only pin the *seams* this
change touches.
"""

import re
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"
TEST_DIR = Path(__file__).resolve().parent

RUNWAY_DIR = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "runway_takeoff"
RUNWAY_CMAKE = RUNWAY_DIR / "CMakeLists.txt"
ROLLOUT_HEADER = RUNWAY_DIR / "Phase5Rollout.h"
ROLLOUT_SOURCE = RUNWAY_DIR / "Phase5Rollout.cpp"
GROUND_ALIGNMENT_SOURCE = RUNWAY_DIR / "GroundAlignment.cpp"
MODE_MANAGER_SOURCE = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.cpp"
COMMANDER_SOURCE = PX4_DIR / "src" / "modules" / "commander" / "Commander.cpp"
ACCEPTANCE_HEADER = PX4_DIR / "src" / "modules" / "commander" / "Phase5DisarmAcceptance.h"
MSG_CMAKE = PX4_DIR / "msg" / "CMakeLists.txt"
ROLLOUT_STATUS_MSG = PX4_DIR / "msg" / "Phase5RolloutStatus.msg"
HARNESS_SOURCE = TEST_DIR / "phase5_rollout_snapshot_harness.cpp"

CHECK_LINE = re.compile(r"^CHECK (?P<name>\S+) (?P<verdict>PASS|FAIL)(?: (?P<detail>.*))?$")
SUMMARY_LINE = re.compile(r"^SUMMARY checks=(?P<checks>\d+) failures=(?P<failures>\d+)$")
VALUE_LINE = re.compile(r"^VALUE (?P<name>\S+) (?P<value>\S+)$")

# Each key is a claim this goal makes; the values are the harness observations that would fail if the
# claim stopped being true. A check that exists but is not listed here is a check nobody declared, and
# `test_the_declared_and_emitted_check_sets_are_identical` fails on it -- so a check cannot be quietly
# dropped, and a claim cannot be quietly left uncovered.
EXPECTED_CHECKS = {
    "native_owns_the_wheel_until_landed": (
        "rollout_is_inert_while_the_feature_is_off",
        "rollout_is_never_authoritative_before_landed",
        "pre_landed_cycles_publish_no_wheel_content",
        "pre_landed_evidence_does_not_alarm",
        "session_liveness_survives_the_pre_landed_window",
        "every_session_gate_failure_is_named_separately",
    ),
    "a_rollout_without_evidence_is_native_and_quiet": (
        "native_rollout_is_the_owner_without_evidence",
        "native_rollout_publishes_a_nan_heading_that_captures_the_current_yaw",
        "a_rollout_that_never_had_evidence_does_not_alarm",
        "native_rollout_does_not_issue_a_reset_cycle",
        "the_awaiting_evidence_reason_is_reported",
    ),
    "fresh_valid_evidence_takes_the_wheel": (
        "fresh_valid_evidence_takes_the_wheel",
        "the_evidence_heading_reaches_the_wheel_controller_unchanged",
        "the_wheel_tracks_the_live_evidence",
    ),
    "losing_the_evidence_releases_the_cached_heading": (
        "expired_evidence_costs_exactly_one_reset_cycle",
        "the_release_is_held_until_the_controller_reads_it",
        "the_cycle_after_the_reset_is_a_native_nan_publish",
        "a_long_silence_does_not_spend_a_second_reset",
        "the_alarm_persists_while_the_loss_lasts",
        "a_refused_request_is_not_a_silent_expiry",
        "the_alarm_clears_when_vision_returns",
        "the_heading_interval_matches_the_phase3_validity_rule",
    ),
    # The topic the arbiter publishes the release on is latest-value, and the wheel controller reads
    # it on a schedule of its own: a single cycle carrying `wheel_steering_neutral` can pass without
    # ever being read, and the cached visual heading then survives the native NAN publish, which
    # preserves a cached setpoint rather than clearing it. So the release is a state that ends on
    # evidence the controller read it, and these checks drive controllers that do not keep up -- one
    # that skipped the cycle, one that stopped, one that runs slowly, and one whose last run predates
    # the release -- rather than a controller that happens to run on the arbiter's own tick.
    "a_release_is_held_until_the_controller_is_seen_to_read_it": (
        "a_release_the_controller_never_reads_is_never_handed_back",
        "a_skipped_reset_never_becomes_a_native_nan_cycle",
        "a_controller_that_stopped_costs_one_release_and_no_more",
        "the_hold_ends_when_the_controller_runs_again",
        "the_wheel_carries_the_neutral_for_exactly_the_reads_it_needs",
        "every_cycle_of_the_hold_carries_the_neutral_again",
        "a_heartbeat_from_before_the_release_does_not_end_the_hold",
        "a_slow_controller_is_held_for_and_never_steered_past",
        "fresh_evidence_cannot_shorten_the_hold",
        "a_hold_that_outlives_its_session_is_owed_to_the_next_one",
        "the_new_session_steers_once_the_old_hold_is_read",
    ),
    # The hold above is bounded, and the bound is the part that has to fail closed. A release nothing
    # ever reads is an obligation that is not converging: held open it sends the neutral forever on
    # evidence that has already failed, and dropped quietly it leaves a cached heading actuating with
    # nothing said. So at the cap the arbiter stops sending, latches the fault, reports the cache as
    # unconfirmed, and refuses the fresh visual authority that would otherwise write a second heading
    # on top of the one it could not clear. These two checks are the bound and the refusal.
    "the_cleanup_send_bound_is_enforced": (
        "the_bound_stops_a_release_the_controller_never_reads",
        "a_faulted_cleanup_refuses_new_visual_authority",
    ),
    # `evidence_fresh` and `evidence_valid` are separate inputs because they are separate facts: a
    # request inside the lease it declared has not thereby been validated, and the plan's recovery limb
    # requires a fresh *valid* request before visual steering resumes. The mode manager produces
    # exactly this shape while the evidence-validity predicate is unavailable, so the refusal is
    # exercised rather than left to the type's default-constructed fields.
    "a_fresh_request_is_not_a_validated_request": (
        "fresh_but_unvalidated_evidence_never_takes_the_wheel",
        "fresh_evidence_from_another_session_never_takes_the_wheel",
        "unvalidated_evidence_releases_the_cached_heading",
        "a_permanent_unvalidated_stream_costs_one_reset_in_total",
        "recovery_requires_a_validated_request_and_not_merely_a_fresh_one",
    ),
    "the_operator_taking_the_yaw_axis_releases_the_cache": (
        "manual_override_releases_the_cached_heading",
        "the_rollout_is_still_arbitrated_under_override",
        "the_override_outranks_the_evidence_reason",
        "evidence_arriving_under_override_does_not_re_take_the_wheel",
        "holding_the_override_does_not_repeat_the_reset",
        "releasing_the_override_restores_vision_without_a_second_reset",
    ),
    "a_latch_never_crosses_a_session_boundary_or_a_bounce": (
        "a_session_change_does_not_transfer_the_latch",
        "a_session_change_owes_and_spends_one_reset",
        "a_heading_from_the_previous_session_never_actuates",
        "a_landed_bounce_does_not_strand_the_cached_heading",
        "the_stray_heading_is_cleared_before_native_resumes",
        "new_evidence_does_not_skip_the_cleanup_the_last_session_owed",
        "the_new_session_heading_takes_the_wheel_the_cycle_after_the_cleanup",
        "a_bounce_with_live_evidence_still_owes_its_cleanup",
        "the_rebounded_session_tracks_its_evidence_after_the_cleanup",
        "the_dwell_restarts_across_a_session_change",
        # The obligation is one thing in three positions -- latched, owed, held -- and a session
        # boundary has to carry all three, on the transition that is guaranteed to follow an exit.
        # The budget is the same obligation's, kept across that boundary rather than restarted.
        "the_case_begins_with_a_heading_in_the_controller",
        "the_exit_owes_the_clear_rather_than_publishing_it",
        "the_obligation_survives_the_disarm_after_the_exit",
        "the_session_that_inherited_the_obligation_spends_it",
        "the_inherited_heading_is_gone_the_cycle_after",
        "the_boundary_scenario_starts_from_a_non_zero_count",
        "the_budget_follows_the_obligation_across_the_boundary",
    ),
    "the_disarm_approval_requires_a_verified_stop": (
        "the_dwell_approves_only_after_continuously_valid_settled_speed",
        "a_stale_speed_sample_restarts_the_dwell",
        "a_speed_rise_restarts_the_dwell",
        "leaving_the_ground_clears_the_dwell",
        "the_disarm_deferral_tracks_the_approval",
        "the_dwell_does_not_run_while_airborne",
    ),
    # A verified stop is a claim about an *interval*, and freshness only speaks for the instant in
    # front of the arbiter. A schedule that stopped -- the arbiter's cycle not running, a publisher
    # that went quiet and came back -- leaves a hole no sample covers, and the sample that ends the
    # hole is as fresh as any other, so a dwell measured across it credits the vehicle with settling
    # nobody watched. The arbiter keeps its own record of that interval; these checks are the ways the
    # record can be broken, what breaking it costs, and what the consumer is offered while it is
    # broken. The last of them pins the price of the rule rather than a defect: an arbiter evaluating
    # more slowly than the bound it validates against cannot prove an interval at all.
    "the_stop_the_approval_rests_on_is_an_interval_and_not_an_instant": (
        "the_continuity_scenario_starts_with_a_running_dwell",
        "a_paused_schedule_is_not_settled_time",
        "the_bound_runs_again_from_the_resumption",
        "the_arbiter_offers_the_consumer_no_disarm_across_the_gap",
        "a_lost_publisher_costs_the_banked_dwell",
        "the_returning_publisher_starts_an_interval_rather_than_resuming_one",
        "a_cadence_slower_than_the_bound_approves_nothing",
    ),
    # The interval is walked through the samples in an order, and the chain test alone does not give it
    # one: a stamp a tenth of a second *behind* the sample the dwell already consumed still overlaps
    # that sample's window and is still well inside freshness, so it is a readable measurement of now
    # that the dwell must nevertheless not be charged for. What these checks separate is a sample that
    # moved backwards from one that did not move at all -- an estimator publishing more slowly than the
    # arbiter cycles republishes one sample for several cycles, and reading that as a regression would
    # make the approval unreachable on exactly the publishers that are working.
    "the_stop_dwell_is_walked_through_the_samples_in_order": (
        "the_ordering_scenario_starts_from_an_earned_approval",
        "a_sample_stamp_that_goes_backwards_restarts_the_dwell",
        "a_regressed_stamp_is_refused_for_its_order_and_not_for_its_age",
        "the_bound_runs_again_after_a_stamp_that_went_backwards",
        "a_republished_sample_keeps_the_dwell_it_already_holds",
    ),
    # `speed_valid` is the estimator's opinion of a sample, not of how old that sample is. The mode
    # manager reads `local_position` as a latest-value topic, so a stopped estimator hands back its
    # last sample with `v_xy_valid` still true and a zero speed still on it -- a criterion written on
    # the value alone would go on approving a stop on a vehicle whose speed had not been measured
    # since. The sample therefore carries its own stamp, the dwell is judged against that stamp, and
    # these checks are the ways the measurement can be lost while it still looks like one: a stopped
    # estimator, the age bound from both sides, an unstamped field, a stamp from the future, and a
    # clock that went backwards so the elapsed time underflows.
    "the_stop_dwell_is_measured_against_a_sample_that_is_still_current": (
        "a_stopped_estimator_cannot_run_the_dwell_to_the_approval",
        "the_speed_sample_age_is_measured_against_the_sample_and_not_the_cycle",
        "an_expired_speed_sample_raises_the_stop_evidence_alarm",
        "a_sample_exactly_at_the_bound_is_still_fresh",
        "an_unstamped_sample_is_never_fresh",
        "a_sample_from_the_future_is_not_fresh",
        "a_clock_that_goes_backwards_restarts_the_dwell_rather_than_approving_it",
        "a_clock_that_steps_back_inside_the_dwell_restarts_it",
        "a_clock_that_steps_back_without_moving_the_sample_still_restarts_it",
    ),
    # Spec criterion 6 requires invalid speed / lost stop evidence to reach the operator rather than
    # being held silently. It is a second alarm axis, not a second stop policy, so the checks below
    # assert both that the condition is named and that naming it changes no decision.
    "an_unmeasurable_stop_reaches_the_operator": (
        "invalid_speed_while_the_deferral_is_held_alarms",
        "the_stop_alarm_does_not_release_the_deferral",
        "the_stop_alarm_clears_when_a_valid_sample_returns",
        "the_stop_alarm_is_separate_from_the_evidence_alarm",
        "a_measured_rollout_never_raises_the_stop_alarm",
    ),
    # Both stop-criterion parameters are monotone: they may only make the criterion stricter. The
    # bound checks are paired with end-to-end ones because a bound that is computed and then ignored
    # would satisfy the first kind and change no decision.
    "the_stop_criterion_parameters_can_only_be_made_stricter": (
        "an_unset_dwell_parameter_falls_back_to_the_default",
        "an_out_of_range_dwell_parameter_falls_back_to_the_default",
        "a_shortened_dwell_parameter_is_not_trusted",
        "a_requested_dwell_parameter_is_applied",
        "an_unset_or_negative_stop_speed_falls_back_to_the_plan_value",
        "a_non_finite_stop_speed_falls_back_to_the_plan_value",
        "an_out_of_range_stop_speed_falls_back_to_the_plan_value",
        "a_stricter_stop_speed_is_applied",
        "a_stricter_stop_speed_actually_withholds_the_approval",
        "a_loosened_stop_speed_cannot_relax_the_stop_criterion",
    ),
    # The arbiter is now published from the mode manager's own cycle, which is the plan's post-LAND
    # window (PRD:34/:44) and the only publisher left once Navigator completes the LAND item. That
    # makes it a potential second writer of `fixed_wing_runway_control` in a cycle that already had
    # one, so the gate that prevents it is a claim of its own rather than an implementation detail.
    "the_arbiter_never_becomes_a_second_writer_of_the_wheel_topic": (
        "the_unowned_landed_cycle_is_the_one_the_arbiter_may_publish",
        "a_takeoff_ground_roll_is_authoritative_but_is_never_republished",
        "a_controller_that_already_published_is_never_overwritten",
        "a_mode_outside_the_rollout_window_is_never_published",
        "a_non_authoritative_cycle_publishes_nothing",
    ),
    # Publishing and owning are separate questions about the same cycle, and the status topic answers
    # the second one. They agree in the rollout window and disagree in the landing controllers, which
    # apply the verdict into their own frame -- so a status that reported the first as the second would
    # be wrong in precisely the window it exists for, and wrong about a takeoff ground roll, where the
    # verdict claims the wheel while the takeoff controller is the one writing it.
    "the_published_ownership_is_the_one_the_topic_carries": (
        "the_takeoff_ground_roll_owns_no_published_wheel_content",
        "the_landing_publish_carries_the_verdict_without_a_second_writer",
        "the_rollout_window_owns_exactly_the_cycles_it_may_publish",
    ),
    "the_commander_holds_the_disarm_only_for_a_live_request": (
        "a_live_session_that_is_asking_holds_the_disarm",
        "an_unaccountable_status_never_holds_the_disarm",
        "the_deferral_expires_at_the_bound_and_not_before",
        "an_explicit_bound_is_applied",
        "the_protocol_version_mirror_is_not_the_unset_value",
    ),
    "every_verdict_is_nameable_to_the_operator": (
        "every_reason_has_a_distinct_token",
        "every_reason_token_is_known",
        "every_reason_has_its_own_non_empty_sentence",
        "the_owner_tokens_are_distinct",
        "an_unknown_code_does_not_assert_a_condition",
    ),
}

REQUIRED_VALUE_KEYS = {
    "cycles_without_evidence",
    "vision_cycles_tracked",
    "reset_cycles_on_expiry",
    "reset_cycles_on_unvalidated_stream",
    "neutral_cycles_per_release",
    "approval_elapsed_us",
    "default_dwell_bound_us",
    "stop_speed_bound_m_s",
}

# What the arbiter and its harness are allowed to include. The type is executed on the host, so an
# include that only resolves inside the firmware would take the policy out of test reach entirely.
PERMITTED_INCLUDES = {"<cmath>", "<cstdint>", '"Phase5Rollout.h"'}
HARNESS_PERMITTED_INCLUDES = PERMITTED_INCLUDES | {"<cstdio>", "<cstring>", "<initializer_list>"}


def build_and_run_harness(timeout_seconds=600):
    """Compile the production arbiter with its harness and run it.

    Built on every run rather than cached: a stale binary would let these tests pass against source
    that no longer exists, which is the failure mode the suite exists to prevent.
    """
    with tempfile.TemporaryDirectory(prefix="phase5_rollout_") as work_dir:
        binary = Path(work_dir) / "phase5_rollout_snapshot"
        compile_result = subprocess.run(
            [
                "g++",
                "-std=gnu++17",
                "-O1",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-I", str(RUNWAY_DIR),
                "-o", str(binary),
                str(HARNESS_SOURCE),
                str(ROLLOUT_SOURCE),
            ],
            cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout_seconds,
        )
        if compile_result.returncode != 0:
            raise AssertionError(
                "the Phase 5 rollout harness did not compile against the production arbiter:\n"
                + compile_result.stdout.decode("utf-8", "replace")
            )
        return subprocess.run(
            [str(binary)],
            cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout_seconds,
        )


class Phase5RolloutSnapshotTest(unittest.TestCase):
    """Behavioural snapshot of the post-landing steering arbiter."""

    @classmethod
    def setUpClass(cls):
        cls.harness = build_and_run_harness()
        cls.output = cls.harness.stdout.decode("utf-8", "replace")
        cls.observations = {}
        cls.values = {}
        cls.summary = None

        for line in cls.output.splitlines():
            stripped = line.strip()
            match = CHECK_LINE.match(stripped)
            if match:
                cls.observations[match.group("name")] = (
                    match.group("verdict") == "PASS",
                    match.group("detail") or "",
                )
                continue
            match = VALUE_LINE.match(stripped)
            if match:
                cls.values[match.group("name")] = float(match.group("value"))
                continue
            match = SUMMARY_LINE.match(stripped)
            if match:
                cls.summary = (int(match.group("checks")), int(match.group("failures")))

        if cls.summary is None:
            raise AssertionError("the rollout harness printed no SUMMARY line:\n" + cls.output)

    def test_harness_exited_cleanly(self):
        self.assertEqual(self.harness.returncode, 0,
                         "the rollout harness exited non-zero:\n" + self.output)

    def test_every_rollout_check_passed(self):
        _, failures = self.summary
        failed = sorted(name for name, (ok, _) in self.observations.items() if not ok)
        self.assertEqual(failures, 0, "rollout checks failed: %s\n%s" % (failed, self.output))

    def test_the_declared_and_emitted_check_sets_are_identical(self):
        declared = {name for names in EXPECTED_CHECKS.values() for name in names}
        self.assertEqual(declared, set(self.observations),
                         "the rollout harness no longer emits the declared checks")

    def test_every_rollout_claim_has_coverage(self):
        for claim, names in EXPECTED_CHECKS.items():
            with self.subTest(claim=claim):
                self.assertTrue(names, "no observations declared for " + claim)

    def test_the_release_cost_is_measured_not_assumed(self):
        """The reset is the whole mechanism; if the harness stops counting it, the claim is unbacked."""
        missing = sorted(REQUIRED_VALUE_KEYS - set(self.values))
        self.assertEqual(missing, [], "the harness stopped publishing: %s" % missing)
        self.assertEqual(self.values["reset_cycles_on_expiry"], 1,
                         "a release cost a number of reset cycles other than exactly one")
        self.assertEqual(self.values["reset_cycles_on_unvalidated_stream"], 1,
                         "a permanently unvalidated stream did not cost exactly one reset cycle: "
                         "either the cached heading was left actuating, or the wheel was held neutral "
                         "for the whole rollout")
        self.assertEqual(self.values["neutral_cycles_per_release"], 2,
                         "a release no longer costs the reads the hold rule needs. One read cannot "
                         "be told from a read of the previous content, so a hold that ends on one "
                         "can let a cached visual heading survive the release; more than the rule "
                         "needs is a wheel held neutral for longer than the proof requires")
        self.assertEqual(self.values["default_dwell_bound_us"], 3_000_000,
                         "the fallback dwell bound moved; the disarm approval is no longer 3 s")
        # The harness publishes the float32 as a decimal, so this is a near-equality rather than an
        # exact one: the claim is that the threshold is still the plan's 0.3 m/s, not that a
        # particular decimal spelling survived the printf.
        self.assertAlmostEqual(self.values["stop_speed_bound_m_s"], 0.3, places=6,
                               msg="a loosened stop speed was honoured; the threshold is no longer "
                                   "0.3 m/s")
        self.assertGreaterEqual(self.values["approval_elapsed_us"], 3_000_000,
                                "the disarm approval was granted on less than the dwell")
        self.assertGreater(self.values["vision_cycles_tracked"], 0,
                           "no visual handoff was exercised, so the handoff checks prove nothing")

    # --- the arbiter is wired to the mode manager, not merely available ----------------------

    def test_the_arbiter_is_part_of_the_runway_takeoff_library(self):
        """Compiling it in is what makes it reachable from the mode manager."""
        cmake = RUNWAY_CMAKE.read_text(encoding="utf-8")
        self.assertIn("Phase5Rollout.cpp", cmake,
                      "Phase5Rollout.cpp is not built into the runway_takeoff library, so no "
                      "production caller can link the arbiter")

    def test_the_arbiter_remains_host_compilable(self):
        """Its include set is why the policy can be executed off-target, so it is pinned."""
        found = set(re.findall(r'^\s*#\s*include\s+(<[^>]+>|"[^"]+")',
                               ROLLOUT_HEADER.read_text(encoding="utf-8")
                               + ROLLOUT_SOURCE.read_text(encoding="utf-8"),
                               flags=re.MULTILINE))
        self.assertEqual(PERMITTED_INCLUDES, found,
                         "the arbiter gained an include that makes it unusable off-target")

    def test_the_mode_manager_arbitrates_once_per_cycle_and_publishes_at_every_wheel_site(self):
        """The arbitration has to run every cycle, and apply wherever the wheel fields are written.

        Three apply sites exist. Two are the stock landing publish sites (straight and circular); an
        arbiter applied at only one of them would leave the other rollout unowned, which is the bug
        this type exists to fix. The third is the Phase 5 rollout publish path, which is the only
        publisher left once Navigator completes the LAND item -- without it the arbiter reaches no
        actuator exactly when the plan's window opens. A fourth would mean a new writer of this topic
        that does not arbitrate, so the count is pinned rather than bounded below.

        Two run paths exist as well (the external-navigation one and the main one), and an arbiter
        evaluated on only one of them would leave the other with a stale verdict.
        """
        source = MODE_MANAGER_SOURCE.read_text(encoding="utf-8")
        self.assertEqual(len(re.findall(r"^\s*update_phase5_rollout\(", source, flags=re.MULTILINE)), 2,
                         "the arbiter is no longer evaluated on both mode-manager run paths")
        self.assertEqual(
            len(re.findall(r"^\s*apply_phase5_rollout_wheel_control\(", source, flags=re.MULTILINE)), 3,
            "the arbiter is no longer applied at both landing publish sites and the rollout publish site")

    def test_the_rollout_status_is_published_after_the_cycle_publisher_is_known(self):
        """The ownership the status reports has to be this cycle's, and only the end of the cycle knows it.

        `publish_phase5_rollout_status` names the controller that wrote the wheel topic this cycle, and
        that controller is `_control_mode_current` -- assigned by `set_control_mode_current()` inside
        the cycle and read by the dispatch. Published before the dispatch, where it used to sit, it
        would report the *previous* cycle's publisher as this cycle's ownership, which is the same
        class of disagreement between telemetry and control the ownership field exists to rule out. So
        the call follows the rollout publisher, and it names that publisher rather than re-deriving one
        from a mode the external-navigation path never sets.
        """
        source = MODE_MANAGER_SOURCE.read_text(encoding="utf-8")
        self.assertNotIn("publish_phase5_rollout_status(now);", source,
                         "a run path still publishes the status without naming the cycle's publisher")
        self.assertEqual(
            1,
            len(re.findall(r"publish_phase5_rollout_status\(now, phase5_rollout_wheel_publisher\(\)\)",
                           source)),
            "the main run path no longer publishes the status with the cycle's own publisher")
        self.assertEqual(
            1, len(re.findall(r"publish_phase5_rollout_wheel_control\(now\)", source)),
            "the rollout publisher's call site moved, so pinning the status behind it proves nothing")
        self.assertLess(
            source.index("publish_phase5_rollout_wheel_control(now)"),
            source.index("publish_phase5_rollout_status(now, phase5_rollout_wheel_publisher())"),
            "the status is published before the wheel publish it is supposed to describe")
        self.assertEqual(
            1,
            len(re.findall(
                r"publish_phase5_rollout_status\(hrt_absolute_time\(\), Phase5Rollout::PUBLISHER_ELSEWHERE\)",
                source)),
            "the external-navigation path -- which dispatches no controller and so has no publisher "
            "to look up -- no longer names the publisher it actually has")

    def test_the_rollout_window_is_a_mode_whose_controller_publishes_nothing(self):
        """`PUBLISHER_NONE` is an inference from the mode, so the inference has to be pinned.

        The gate refuses to publish on a cycle a controller already published, and it learns that
        from `_control_mode_current` rather than by observing a publish. That is only sound because
        the one mode mapped to `PUBLISHER_NONE` -- `FW_POSCTRL_MODE_AUTO`, where Navigator's
        post-LAND IDLE setpoint lands -- dispatches `control_auto()`, and neither `control_auto()`
        nor the `control_idle()` its IDLE case reaches publishes the wheel topic. If that ever
        stopped being true the arbiter would become the second writer of the topic in exactly the
        window it exists for, and nothing else in the tree would say so.
        """
        source = MODE_MANAGER_SOURCE.read_text(encoding="utf-8")

        self.assertRegex(
            source,
            r"case\s+FW_POSCTRL_MODE_AUTO:\s*\n\s*return\s+Phase5Rollout::PUBLISHER_NONE;",
            "the rollout window is no longer the AUTO mode, so the gate would refuse to publish "
            "anywhere the plan requires it -- or would publish in a mode that does have a publisher")

        # Every function the rollout window can reach. `control_idle` is in the set because the
        # post-LAND setpoint is SETPOINT_TYPE_IDLE, and `control_auto`'s IDLE case calls it -- so the
        # window's own controller is not only `control_auto`.
        for reached in ("FixedWingModeManager::control_auto(", "FixedWingModeManager::control_idle("):
            body = source.split(reached, 1)[1].split("\n}\n", 1)[0]
            self.assertNotIn("_fixed_wing_runway_control_pub.publish", body,
                             reached + " now publishes the wheel topic, so PUBLISHER_NONE in the AUTO "
                             "mode is a lie and the arbiter would publish a second frame over it")
            for publishing in ("control_auto_takeoff", "control_auto_landing_straight",
                               "control_auto_landing_circular", "control_auto_takeoff_no_nav"):
                self.assertNotIn(publishing, body,
                                 reached + " now reaches " + publishing + "(), which publishes the "
                                 "wheel topic; the rollout window's PUBLISHER_NONE no longer holds")

    def test_the_arbiter_writes_only_the_three_wheel_fields(self):
        """The native Landing throttle and longitudinal control are not Phase 5's to touch.

        Pinned structurally at the one place the verdict reaches the published control, so a later
        change cannot widen the arbitration into a second longitudinal authority without this failing.
        """
        source = MODE_MANAGER_SOURCE.read_text(encoding="utf-8")
        body = source.split("FixedWingModeManager::apply_phase5_rollout_wheel_control", 1)[1]
        body = body.split("\n}\n", 1)[0]
        written = sorted(set(re.findall(r"control\.([a-z_]+)\s*=", body)))
        self.assertEqual(written,
                         ["wheel_steering_enabled", "wheel_steering_heading_rad", "wheel_steering_neutral"],
                         "the applied verdict writes a field outside the wheel-steering three")
        self.assertRegex(body, r"if\s*\(!\s*_phase5_rollout_verdict\.authoritative\s*\)\s*\{\s*return;",
                         "the arbiter applies its verdict without checking that it is authoritative, so "
                         "a pre-landed cycle would overwrite the stock landing publish")

    def test_the_arbiter_does_not_compute_a_heading(self):
        """It arbitrates between three owners; a steering law here would be a second Phase 3."""
        source = ROLLOUT_SOURCE.read_text(encoding="utf-8")
        for banned in ("atan2", "sinf", "cosf", "wrap_pi", "matrix::", "Eulerf"):
            with self.subTest(banned=banned):
                self.assertNotIn(banned, source,
                                 "the arbiter computes a heading; it must only choose an owner")

    def test_the_heading_interval_mirrors_the_phase3_wire_validity_rule(self):
        """The interval is copied from `GroundAlignment::acceptRequest`; the copy must stay true.

        The arbiter re-applies the Phase 3 heading rule to the same number, so if that rule moves the
        arbiter has to move with it rather than quietly accept a heading Phase 3 would refuse.
        """
        source = GROUND_ALIGNMENT_SOURCE.read_text(encoding="utf-8")
        self.assertRegex(
            source,
            r"target_ground_heading_rad_ned\s*>\s*-M_PI_F\s*&&\s*request\.target_ground_heading_rad_ned\s*<=\s*M_PI_F",
            "the Phase 3 wire-validity heading interval moved; Phase5Rollout::kHeadingLimit_rad and "
            "the interval the harness checks are now stale")
        header = ROLLOUT_HEADER.read_text(encoding="utf-8")
        match = re.search(r"kHeadingLimit_rad\s*=\s*([0-9.]+)f", header)
        self.assertIsNotNone(match, "kHeadingLimit_rad left the arbiter")
        self.assertAlmostEqual(float(match.group(1)), 3.14159265358979323846, places=12,
                               msg="kHeadingLimit_rad is no longer pi")

    def test_the_status_topic_is_registered(self):
        """An arbitration nobody can observe is an arbitration nobody can review."""
        self.assertIn("Phase5RolloutStatus.msg", MSG_CMAKE.read_text(encoding="utf-8"),
                      "the rollout status topic is not in the uORB message list")

    def test_the_hold_outlives_the_cycle_it_is_reported_on(self):
        """`reset_pending` is the only field that separates a held release from a settled one.

        The wheel trio above it *is* cleared when the arbiter did not publish, because on those cycles
        there is no arbitration content to report. The hold is a different kind of field: `landed`
        bounces, and a hold started before the bounce is still owed after it, so a reader that saw the
        hold and then a cycle with nothing published has to be able to tell that it was carried rather
        than dropped. A refactor that moved this line into the clearing block would leave every
        behavioural check in this module green while removing the distinction the hold is audited by,
        so both the copy and its position outside the block are pinned here.
        """
        self.assertIn("bool reset_pending", ROLLOUT_STATUS_MSG.read_text(encoding="utf-8"),
                      "the status topic no longer carries the hold, so nothing can report it")

        publisher = MODE_MANAGER_SOURCE.read_text(encoding="utf-8").split(
            "FixedWingModeManager::publish_phase5_rollout_status(", 1)
        self.assertEqual(len(publisher), 2, "the rollout status publisher left the file")
        body = publisher[1].split("\n}\n", 1)[0]

        self.assertIn("status.reset_pending = _phase5_rollout_verdict.reset_pending;", body,
                      "the published status no longer reports whether a reset is still owed -- the "
                      "wheel reads as released-and-settled while a clear is still outstanding")

        clearing = body.split("if (!arbiter_owns_wheel) {", 1)
        self.assertEqual(len(clearing), 2, "a non-publishing cycle no longer clears the wheel trio")
        self.assertNotIn("reset_pending", clearing[1].split("\n\t}", 1)[0],
                         "the hold is now cleared with the wheel trio, so a hold spanning a cycle "
                         "the arbiter could not publish on becomes invisible to the operator")

    def test_the_commander_deferral_is_scoped_to_the_published_status(self):
        """The disarm decision reads the rollout status; it must not re-derive the condition.

        This test used to pin a `Commander::phase5_rollout_defers_landing_disarm()` predicate that
        read the topic on its own and returned "defer" whenever the topic said so. That predicate is
        superseded, and the reason is the whole of the Commander-side change: reading the topic is
        not the same as being able to account for it. A predicate that consults a latest-value topic
        cannot tell a live rollout from a message left behind by one that has stopped, and both of
        those have to *hold* the automatic landing disarm rather than release it. The decision now
        lives in `px4::Phase5DisarmAcceptance`, where it is a function of a session Commander itself
        admitted and of a status this build can account for.

        What has not changed, and is what this pins: Commander reads the arbiter's answers rather
        than re-deriving them, all three of the arbiter's questions are still consulted, the deferral
        reaches no disarm path of its own -- and the superseded predicate stays gone, so a second copy
        of the rule cannot come back unnoticed.
        """
        source = COMMANDER_SOURCE.read_text(encoding="utf-8")
        policy = ACCEPTANCE_HEADER.read_text(encoding="utf-8")

        self.assertNotIn("phase5_rollout_defers_landing_disarm", source,
                         "the superseded Commander-side predicate is back, so the deferral has two "
                         "implementations again")

        # Commander's decision is one call into the policy, over a record it owns -- not a re-derivation
        # of the rule, and not a reading of the topic that skips the session.
        self.assertIn("Acceptance::evaluate(_phase5_acceptance", source,
                      "Commander no longer routes the deferral through the acceptance policy")

        # All three questions are the arbiter's to answer; the policy only reads the answers, and
        # reads all three, because suppression and approval are different questions asked of the same
        # message.
        for field in ("session_active", "disarm_ready", "defer_disarm"):
            with self.subTest(field=field):
                self.assertIn("status." + field, policy,
                              "the policy no longer consults the arbiter's " + field)

        # Manual and emergency disarm are not the deferral's business: only the automatic
        # landing-disarm hysteresis may be suppressed.
        for banned in ("disarm(", "_param_com_disarm_man", "forced"):
            with self.subTest(banned=banned):
                self.assertNotIn(banned, policy,
                                 "the deferral reaches a disarm path it must not touch")

    def test_the_phase5_source_does_not_emit_a_throttle_or_longitudinal_setpoint(self):
        """Phase 5 is a steering and disarm scope only.

        The overlay forbids reusing Phase 3's fixed pre-takeoff propeller throttle, and the native
        landing controller keeps its own idle schedule. The arbiter's verdict must therefore carry
        wheel fields and nothing else -- a throttle or pitch field here would be a second longitudinal
        authority, which is exactly what the plan forbids.
        """
        source = ROLLOUT_SOURCE.read_text(encoding="utf-8")
        for banned in ("throttle", "airspeed", "pitch", "flap", "elevator", "attitude_sp"):
            with self.subTest(banned=banned):
                self.assertNotIn(banned, source,
                                 "the arbiter writes a longitudinal or aerodynamic setpoint")

    # --- the suite itself --------------------------------------------------------------------

    def test_no_simulator_entrypoint(self):
        module_source = Path(__file__).read_text(encoding="utf-8")
        build_body = module_source.split("def build_and_run_harness", 1)[1].split("\nclass ", 1)[0]
        self.assertEqual(len(re.findall(r"subprocess\.run\(", build_body)), 2,
                         "the suite gained a subprocess invocation; it must be reviewed")
        self.assertNotIn("shell=True", build_body)

    def test_the_harness_does_not_include_firmware_headers(self):
        harness = HARNESS_SOURCE.read_text(encoding="utf-8")
        includes = set(re.findall(r'^\s*#\s*include\s+(<[^>]+>|"[^"]+")', harness, flags=re.MULTILINE))
        self.assertEqual(includes, HARNESS_PERMITTED_INCLUDES,
                         "the harness can no longer be built without the firmware headers")


if __name__ == "__main__":
    unittest.main()
