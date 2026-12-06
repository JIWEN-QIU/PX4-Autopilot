#!/usr/bin/env python3
"""Plan step 6's evidence: the gate and the arbiter composed, cycle by cycle, on the host.

`phase5_evidence_admission_test.py` drives the gate; `phase5_rollout_snapshot_test.py` drives the
arbiter with hand-written inputs. Both can be green while the thing that actually decides whether a
vision heading reaches the wheel -- the mode manager's copy of a gate verdict into the arbiter's
evidence fields -- is wrong in either direction. That seam is what this suite executes, through
`phase5_neutral_reset_composition_harness.cpp`, and it is where the four claims plan step 6 names
actually live:

* **a release costs exactly one `wheel_steering_neutral` cycle.** Zero would leave the cached setpoint
  actuating; more than one would hold the wheel neutral for the whole rollout. The property only means
  something when the release is *caused by the gate* rather than by inputs a scenario chose, which is
  why the run measures how long a lease holds, when it lapses, and what happens for the next 190 cycles.
* **the takeoff ground roll is not a rollout window.** `FixedwingLandDetector` forces `landed` true
  there, so a gate written on `landed` alone would hand the whole roll -- Phase 3's own window -- to
  Phase 5. The run offers a message that is valid at *every* wire rule on each of 400 roll cycles and
  asserts nothing reaches the wheel.
* **a quiet bridge and a refused bridge are the same to the wheel and different to the operator.** Both
  cost one reset; only the refusal can be reported as a refusal, and it can only be reported at all
  because `evidence_received` crosses the seam separately from `evidence_valid`. The mutation
  `evidence_received_is_dropped_at_the_seam` below breaks exactly that field and nothing else.
* **the wheel is published on exactly the cycles the arbiter owns.** Checked over the whole 1,200-cycle
  corpus rather than over the cycles each scenario remembered to inspect.

The harness is compiled afresh on every run, never cached, so a stale binary cannot report on source
that has since changed. `-Werror` is on: a mutant that does not compile is an error in this suite, not
a silent pass, and each mutant is asserted to have compiled before it is run.

The model the harness drives is a *copy* of the manager's field mapping, which is a real drift risk.
`Phase5ModelMatchesProductionTest` closes it by holding every one of the harness's assignments to the
same pinned statement list that `phase5_evidence_validity_state_test.py` holds the manager to, so a
change to the call site that this model does not follow fails here rather than quietly making these
composition tests prove something about a mapping production does not use.
"""

import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

TEST_DIR = Path(__file__).resolve().parent
REPO_ROOT = TEST_DIR.parents[1]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"
RUNWAY_DIR = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "runway_takeoff"

HARNESS = TEST_DIR / "phase5_neutral_reset_composition_harness.cpp"
GATE_SOURCES = ("Phase5Evidence.cpp", "Phase5Rollout.cpp")

CXX = "g++"
COMPILER_FLAGS = ("-std=gnu++17", "-O1", "-Wall", "-Wextra", "-Werror")

CHECK_LINE = re.compile(r"^CHECK (?P<name>\S+) (?P<verdict>PASS|FAIL)(?: (?P<detail>.*))?$")
VALUE_LINE = re.compile(r"^VALUE (?P<name>\S+) (?P<value>\S+)$")
SUMMARY_LINE = re.compile(r"^SUMMARY checks=(?P<checks>\d+) failures=(?P<failures>\d+)$")
CHECK_CALL = re.compile(r'\bcheck\(\s*"(?P<name>[a-z0-9_]+)"')

# One assertion per claim, so a claim cannot be quietly dropped: the harness's emitted check set is
# compared for *equality* against this list, not merely for containment.
DECLARED_CHECKS = {
    # the takeoff ground roll
    "takeoff_roll_is_not_a_rollout_window",
    "takeoff_roll_costs_no_reset",
    "takeoff_roll_refuses_every_message_by_name",
    "takeoff_roll_is_publish_eligible_but_never_vision",
    "takeoff_roll_leaves_the_airborne_latch_unset",
    # the takeoff ground roll, as the two topics an operator reads report it
    "takeoff_roll_verdict_is_authoritative_though_the_topic_is_not_its_own",
    "takeoff_roll_status_does_not_claim_the_wheel",
    "takeoff_roll_published_wheel_content_is_the_takeoff_controllers",
    # an honest rollout
    "an_honest_rollout_is_admitted",
    "an_admitted_heading_is_the_one_the_bridge_sent",
    # the lease, and the one reset its expiry costs
    "the_granting_cycle_actuates_vision",
    "the_lease_holds_steering_for_exactly_its_declared_duration",
    "the_release_costs_exactly_one_reset",
    "the_release_is_held_until_the_controller_is_seen_to_read_it",
    "the_released_wheel_is_native_and_never_neutral_again",
    "a_quiet_release_is_reported_as_an_expiry",
    # the release the wheel controller never read
    "a_controller_that_missed_the_release_is_never_handed_a_heading",
    "the_wheel_stays_neutral_while_the_controller_is_not_reading",
    "a_controller_that_stopped_costs_one_reset_and_no_more",
    "the_hold_ends_when_the_controller_reads_again",
    "the_hold_costs_no_second_reset",
    # the bound the release above stops short of, which is a different terminal state rather than
    # more of the same: the sending stops, the fault latches, and visual authority is refused
    "the_bound_is_reached_with_the_obligation_still_unproven",
    "the_wheel_is_refused_after_the_bound",
    # fresh evidence arriving before the release has been read
    "the_release_precedes_the_fresh_evidence",
    "fresh_evidence_cannot_take_a_wheel_that_has_not_been_cleared",
    "the_evidence_takes_the_wheel_once_the_release_is_read",
    # a stream that is refused rather than absent
    "a_refused_rollout_starts_from_vision",
    "a_refused_stream_costs_one_reset_in_total",
    "a_refused_stream_is_reported_as_an_invalid_message_and_not_as_silence",
    "a_refused_stream_never_re_takes_the_wheel",
    "a_refused_stream_names_its_rule_on_every_cycle",
    "a_refused_stream_alarms_on_every_cycle",
    "a_refused_message_does_not_advance_the_accepted_sequence",
    "silence_and_refusal_release_the_wheel_the_same_way",
    # recovery
    "the_rollout_is_released_before_recovery",
    "the_hold_has_ended_before_recovery_is_tested",
    "a_refused_message_does_not_resume_visual_steering",
    "a_fresh_valid_message_resumes_visual_steering",
    "recovery_does_not_cost_another_reset",
    "recovery_supersedes_the_old_heading",
    # a session boundary
    "a_session_change_costs_the_reset_the_old_heading_was_owed",
    "the_new_session_does_not_inherit_the_old_heading",
    "the_new_session_carries_the_hold_the_boundary_started",
    "the_new_session_is_admitted_on_its_own_flight",
    # the whole corpus
    "the_wheel_is_published_on_exactly_the_owned_cycles",
    "vision_authority_always_carries_a_finite_heading",
    "a_reset_cycle_is_always_neutral_with_no_heading",
    "a_neutral_cycle_never_carries_a_heading",
    "a_cycle_the_arbiter_does_not_own_is_left_to_native",
    "the_composition_exercised_both_owners_and_both_kinds_of_release",
    # the topic, against the status that reports who wrote it
    "the_status_ownership_is_the_topic_ownership_on_every_cycle",
    "a_cycle_the_arbiter_owns_nothing_on_carries_no_arbiter_wheel_content",
    "the_landing_publish_carries_the_arbiter_without_a_second_writer",
}

# The quantities a reader would use to re-derive the conclusions. Pinned exactly: these are the
# measurements, and a change in any of them is a change in behaviour even when every boolean is fine.
PINNED_VALUES = {
    # A message valid at every wire rule, offered on every cycle of the takeoff ground roll.
    "takeoff_roll_cycles": 400,
    "takeoff_roll_messages_offered": 400,
    "takeoff_roll_refusals": 400,
    "takeoff_roll_not_airborne_refusals": 400,
    "takeoff_roll_vision_cycles": 0,
    "takeoff_roll_resets": 0,
    "takeoff_roll_alarms": 0,
    "takeoff_roll_publish_allowed_cycles": 400,
    # The divergence the status has to survive: the verdict claims the window on every cycle of the
    # roll, the frame on the topic is the takeoff controller's on every cycle of it, and the ownership
    # the status reports is therefore the arbiter's on none of them.
    "takeoff_roll_verdict_authoritative_cycles": 400,
    "takeoff_roll_topic_frames_written_by_the_takeoff_controller": 400,
    "takeoff_roll_status_claimed_ownership_cycles": 0,
    # A 200 ms lease sampled every 20 ms holds for the granting cycle plus ten, and the release is the
    # cycle after that -- eleventh. Then 189 cycles with no further reset.
    "quiet_vision_cycles_inside_the_lease": 10,
    "quiet_release_cycle": 11,
    "quiet_resets_total": 1,
    "quiet_vision_cycles_after_the_release": 0,
    "quiet_resets_after_the_release": 0,
    "quiet_alarm_cycles_after_the_release": 189,
    # The release is held on the topic for one cycle past the one it is published on: the hold ends
    # when the controller's heartbeat is seen twice, and the first of those two is the cycle after.
    "quiet_hold_cycles": 1,
    "quiet_vision_cycles_during_the_hold": 0,
    # A controller that stopped before the lease lapsed. The release is at cycle 10 and is never read:
    # every one of the 40 cycles after it carries the neutral, and no cycle of them carries a heading.
    # Forty rather than "however long it stays away" because the release is bounded now -- the bound
    # itself is the scenario below, and this one is deliberately inside it, where the claim being
    # pinned is still the one it always was: an unread release is never handed back.
    "missed_read_cycles": 50,
    "missed_read_release_cycle": 10,
    "missed_read_cycles_after_the_release": 40,
    "missed_read_neutral_cycles": 40,
    "missed_read_finite_heading_cycles": 0,
    "missed_read_vision_cycles": 0,
    "missed_read_resets": 1,
    "missed_read_resumed_native": 1,
    # The bound, spent in full. The release lands at cycle 10, the hundredth neutral frame is the one
    # on cycle 109, and the fault is entered on 110 -- after which the arbiter writes no heading and
    # admits no vision for the 90 cycles the scenario runs on. Three pins rather than one because the
    # frame count and the entry cycle are separate facts: the count is the rule, the cycle is what the
    # rule costs at a 20 ms period.
    "bound_neutral_frames": 100,
    "bound_reached_at": 110,
    "bound_cycles_after": 90,
    "bound_finite_heading_cycles": 0,
    "bound_vision_cycles": 0,
    # Fresh valid evidence arriving while the release is unread: 50 cycles on which the heading the
    # bridge sent may not reach the wheel, and then it does.
    "held_evidence_release_cycle": 1,
    "held_evidence_cycles": 50,
    "held_evidence_vision_cycles": 0,
    "held_evidence_finite_heading_cycles": 0,
    "held_evidence_admitted_heading": 1,
    "held_evidence_resets_total": 1,
    # The same shape, caused by a message the gate refuses on its lease-length rule.
    "refused_stream_cycles": 100,
    "refused_stream_named_refusals": 100,
    "refused_stream_alarm_cycles": 100,
    "refused_stream_resets_total": 1,
    "refused_stream_extra_resets": 0,
    "refused_stream_invalid_reason_cycles": 100,
    # One release per release event, across the whole corpus.
    "session_change_resets": 1,
    "session_change_vision_cycles": 0,
    "new_session_hold_carried": 1,
    "new_session_hold_vision_cycles": 0,
    "new_session_hold_heading_finite": 0,
    "new_session_resets_total": 1,
    "recovery_resets_total": 1,
    "recovery_heading_cycles": 1,
}

# Two minimums rather than pins, because they exist to keep the corpus honest: a run that stopped
# exercising vision, or stopped releasing anything, would satisfy every rule above vacuously.
MINIMUM_VALUES = {
    "total_cycles_observed": 1000,
    "composition_cycles_observed": 1000,
    "composition_vision_cycles": 1,
    "composition_reset_cycles": 1,
}

# Mutations of the *seam*, applied to the harness's model of the manager's copy. Each must compile --
# a mutant that fails to build proves nothing -- and then fail the check named beside it.
SEAM_MUTATIONS = (
    (
        "the_gate_verdict_is_ignored",
        "\trollout_inputs.evidence_fresh = verdict.evidence_fresh;\n"
        "\trollout_inputs.evidence_valid = verdict.evidence_valid;\n"
        "\trollout_inputs.evidence_session_matches = verdict.evidence_session_matches;\n"
        "\trollout_inputs.evidence_heading_rad_ned = verdict.evidence_heading_rad_ned;\n",
        "\trollout_inputs.evidence_fresh = true;\n"
        "\trollout_inputs.evidence_valid = true;\n"
        "\trollout_inputs.evidence_session_matches = true;\n"
        "\trollout_inputs.evidence_heading_rad_ned = kHeadingA_rad;\n",
        "takeoff_roll_is_not_a_rollout_window",
    ),
    (
        "evidence_received_is_dropped_at_the_seam",
        "\trollout_inputs.evidence_received = evidence_arrived;\n",
        # `&& false` rather than a bare `false` so the mutation is a change in what crosses the seam
        # and not also an unused-variable error: a mutant that fails to build would be indistinguishable
        # from a mutant this suite cannot catch.
        "\trollout_inputs.evidence_received = evidence_arrived && false;\n",
        "a_refused_stream_is_reported_as_an_invalid_message_and_not_as_silence",
    ),
)

# Mutations of the *telemetry*, applied to the harness's model of the status publisher. These are the
# two ways the ownership can stop describing the topic: reporting the verdict's own claim instead of
# the frame the wheel controller was handed, and reporting the arbitration's wheel fields on a cycle
# it published nothing on.
TELEMETRY_MUTATIONS = (
    (
        "the_status_ownership_takes_the_verdict_for_the_answer",
        "\tstatus.authoritative = Phase5Rollout::arbiterOwnsWheelContent(verdict, publisher);\n",
        # The plausible simplification: "the arbiter owns the wheel unless nobody published at all",
        # which treats a takeoff controller's frame as the arbiter's on the strength of its having
        # been written. Stated with `publisher` still read, so the mutant is a change in what the
        # polarity is and not also an unused-parameter error.
        "\tstatus.authoritative = verdict.authoritative"
        " && publisher != Phase5Rollout::PUBLISHER_ELSEWHERE;\n",
        "takeoff_roll_status_does_not_claim_the_wheel",
    ),
    (
        "the_wheel_fields_are_reported_without_an_owner",
        "\tif (!status.authoritative) {\n"
        "\t\tstatus.wheel_enabled = false;\n"
        "\t\tstatus.wheel_neutral = false;\n"
        "\t\tstatus.wheel_heading_rad = NAN;\n"
        "\t}\n",
        "",
        "a_cycle_the_arbiter_owns_nothing_on_carries_no_arbiter_wheel_content",
    ),
)


def read(path):
    return Path(path).read_text(encoding="utf-8")


# The only names on which the composition model may differ from the call site it mirrors. Each is a
# consequence of the model being a model: its arbiter inputs and its gate verdict are locals with the
# same left-hand field names, and the receive stamp is a field of its message struct rather than of
# the uORB sample the receiver publishes.
MODEL_RENAMES = (
    ("_phase5_evidence_verdict.", "verdict."),
    ("inputs.", "rollout_inputs."),
    ("evidence.timestamp", "evidence.receive_time_us"),
    ("_px4_boot_nonce", "flight.boot_nonce"),
    ("_landed_timestamp", "flight.landed_timestamp"),
)


def model_statement(call_site_statement):
    for source, target in MODEL_RENAMES:
        call_site_statement = call_site_statement.replace(source, target)

    return call_site_statement


def compile_harness(work_dir: Path, harness_path: Path) -> Path:
    binary = work_dir / "phase5_composition"
    argv = [CXX, *COMPILER_FLAGS, "-I", str(RUNWAY_DIR), "-o", str(binary), str(harness_path)]
    argv += [str(RUNWAY_DIR / name) for name in GATE_SOURCES]
    result = subprocess.run(argv, cwd=str(work_dir), capture_output=True, text=True)

    if result.returncode != 0:
        raise AssertionError(
            f"the composition harness did not compile:\n{result.stderr.strip()}"
        )

    return binary


def parse_output(stdout: str):
    checks, values = {}, {}

    for line in stdout.splitlines():
        check = CHECK_LINE.match(line)

        if check:
            checks[check.group("name")] = check.group("verdict") == "PASS"
            continue

        value = VALUE_LINE.match(line)

        if value:
            values[value.group("name")] = float(value.group("value"))

    summary = None

    for line in stdout.splitlines():
        match = SUMMARY_LINE.match(line)

        if match:
            summary = (int(match.group("checks")), int(match.group("failures")))

    return checks, values, summary


class CompositionRun:
    """One build-and-run of the harness, shared by every test in the class."""

    checks = None
    values = None
    summary = None
    stdout = ""
    returncode = None

    @classmethod
    def run(cls):
        if cls.checks is not None:
            return

        with tempfile.TemporaryDirectory(prefix="phase5_composition_") as directory:
            work_dir = Path(directory)
            binary = compile_harness(work_dir, HARNESS)
            result = subprocess.run([str(binary)], capture_output=True, text=True)

        cls.stdout = result.stdout
        cls.returncode = result.returncode
        cls.checks, cls.values, cls.summary = parse_output(result.stdout)


class Phase5CompositionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        CompositionRun.run()

    def test_the_composition_builds_and_passes(self):
        self.assertEqual(0, CompositionRun.returncode,
                         "the composition harness exited nonzero:\n"
                         + "\n".join(line for line in CompositionRun.stdout.splitlines()
                                     if line.startswith("CHECK")))
        self.assertIsNotNone(CompositionRun.summary, "the harness printed no SUMMARY line")
        checks, failures = CompositionRun.summary
        self.assertEqual(0, failures)
        self.assertGreater(checks, 0)
        self.assertTrue(all(CompositionRun.checks.values()),
                        "failing checks: "
                        + ", ".join(sorted(n for n, ok in CompositionRun.checks.items() if not ok)))

    def test_the_declared_check_set_is_exactly_the_one_the_source_emits(self):
        """Set equality, so a check cannot be dropped and cannot appear without being declared.

        The check set is read from the harness's source rather than from its output, because a passing
        harness prints only its `VALUE` lines and its `SUMMARY` -- `CHECK` appears solely on failure. A
        run with no output to parse is therefore not evidence that the checks ran, and `total_checks`,
        which the harness counts as it goes, is what pins the number that actually executed.
        """
        self.assertEqual(DECLARED_CHECKS, set(CHECK_CALL.findall(read(HARNESS))),
                         "the source emits a check name that is not declared here, or no longer "
                         "emits one that is")
        self.assertEqual(len(DECLARED_CHECKS), CompositionRun.values["total_checks"],
                         "the harness counted a different number of checks than it declares")
        self.assertEqual(CompositionRun.summary[0], CompositionRun.values["total_checks"])

    def test_the_pinned_measurements_are_unchanged(self):
        for name, expected in sorted(PINNED_VALUES.items()):
            with self.subTest(value=name):
                self.assertIn(name, CompositionRun.values,
                              f"the harness no longer reports {name}, so nothing pins it")
                self.assertEqual(expected, CompositionRun.values[name])

    def test_the_corpus_is_not_vacuous(self):
        """A run that never actuated vision or never released anything satisfies every rule above."""
        for name, minimum in sorted(MINIMUM_VALUES.items()):
            with self.subTest(value=name):
                self.assertIn(name, CompositionRun.values)
                self.assertGreaterEqual(CompositionRun.values[name], minimum)

    def test_the_takeoff_roll_never_reaches_the_wheel(self):
        """The claim, restated as the numbers rather than as the harness's own verdict."""
        values = CompositionRun.values
        self.assertEqual(400, values["takeoff_roll_messages_offered"])
        self.assertEqual(values["takeoff_roll_messages_offered"], values["takeoff_roll_refusals"],
                         "every message offered through the roll has to be refused")
        self.assertEqual(0, values["takeoff_roll_vision_cycles"])
        self.assertEqual(0, values["takeoff_roll_resets"])
        self.assertEqual(0, values["takeoff_roll_alarms"],
                         "a rollout that never actuated anything has not lost anything to alarm on")

    def test_the_lease_lasts_exactly_as_long_as_it_declared(self):
        values = CompositionRun.values
        self.assertEqual(10, values["quiet_vision_cycles_inside_the_lease"])
        self.assertEqual(11, values["quiet_release_cycle"],
                         "the release belongs on the first cycle after the lease lapses, not on it")
        self.assertEqual(1, values["quiet_resets_total"])
        self.assertEqual(0, values["quiet_resets_after_the_release"])
        self.assertEqual(0, values["quiet_vision_cycles_after_the_release"])

    def test_both_kinds_of_loss_cost_the_same_one_reset(self):
        values = CompositionRun.values
        self.assertEqual(1, values["quiet_resets_total"])
        self.assertEqual(1, values["recovery_resets_total"])
        self.assertEqual(1, values["refused_stream_resets_total"])
        self.assertEqual(0, values["refused_stream_extra_resets"],
                         "a stream that is refused for 100 straight cycles is one loss of steering, "
                         "not one per cycle")
        self.assertEqual(1, values["session_change_resets"],
                         "a session boundary costs exactly the reset the old heading was owed")


class Phase5SeamMutationTest(unittest.TestCase):
    """The seam checks, shown to bite by breaking the seam.

    Each mutant is a one-anchor edit to the harness's copy of the manager's mapping. It has to compile
    -- a mutant that does not build would otherwise look like a caught defect -- and then it has to
    fail a named check. This is the only way to show that the checks above are about the gate's verdict
    reaching the arbiter, rather than about the harness agreeing with itself.
    """

    def run_mutant(self, name, anchor, replacement, expected_failing_check):
        original = read(HARNESS)
        self.assertEqual(1, original.count(anchor),
                         f"the anchor for {name!r} appears {original.count(anchor)} times, so the "
                         "mutation would not be a single well-defined edit")
        mutated = original.replace(anchor, replacement)

        with tempfile.TemporaryDirectory(prefix=f"phase5_seam_{name}_") as directory:
            work_dir = Path(directory)
            mutant_path = work_dir / HARNESS.name
            mutant_path.write_text(mutated, encoding="utf-8")

            # Compiled in a directory that holds no headers, so the include search finds the unmutated
            # gate under RUNWAY_DIR and only the harness's own text differs.
            try:
                binary = compile_harness(work_dir, mutant_path)
            except AssertionError as error:
                self.fail(f"the mutant {name!r} did not compile, which proves nothing: {error}")

            result = subprocess.run([str(binary)], capture_output=True, text=True)

        checks, _, _ = parse_output(result.stdout)
        self.assertNotEqual(0, result.returncode, f"the mutant {name!r} was not detected at all")
        self.assertIn(expected_failing_check, checks, f"{name!r} changed which checks run")
        self.assertFalse(checks[expected_failing_check],
                         f"{name!r} did not fail {expected_failing_check!r}, which is the check that "
                         "exists to catch it")

    def test_a_gate_verdict_ignored_at_the_seam_is_caught(self):
        name, anchor, replacement, expected = SEAM_MUTATIONS[0]
        self.run_mutant(name, anchor, replacement, expected)

    def test_a_dropped_evidence_received_is_caught(self):
        name, anchor, replacement, expected = SEAM_MUTATIONS[1]
        self.run_mutant(name, anchor, replacement, expected)

    def test_a_status_that_takes_the_verdict_for_the_ownership_is_caught(self):
        self.run_mutant(*TELEMETRY_MUTATIONS[0])

    def test_a_status_that_reports_wheel_fields_without_an_owner_is_caught(self):
        self.run_mutant(*TELEMETRY_MUTATIONS[1])

    def test_the_telemetry_mutation_costs_the_takeoff_roll_and_nothing_else(self):
        """The blast radius, asserted: the copied ownership is caught *by the roll*.

        A mutation caught only because it broke something unrelated would leave the takeoff-roll
        telemetry claim itself unproven -- and the roll is the only window in the corpus where a
        verdict that claims the wheel and a topic that is not its own are both true at once.
        """
        name, anchor, replacement, _ = TELEMETRY_MUTATIONS[0]
        original = read(HARNESS)

        with tempfile.TemporaryDirectory(prefix="phase5_telemetry_radius_") as directory:
            work_dir = Path(directory)
            mutant_path = work_dir / HARNESS.name
            mutant_path.write_text(original.replace(anchor, replacement), encoding="utf-8")
            binary = compile_harness(work_dir, mutant_path)
            result = subprocess.run([str(binary)], capture_output=True, text=True)

        checks, values, _ = parse_output(result.stdout)
        self.assertFalse(checks["takeoff_roll_status_does_not_claim_the_wheel"])
        self.assertEqual(
            values["takeoff_roll_status_claimed_ownership_cycles"],
            values["takeoff_roll_cycles"],
            "with the takeoff frame taken for the arbiter's, the status must claim the wheel on every "
            "roll cycle -- otherwise the check above is passing for some other reason")

    def test_ignoring_the_verdict_costs_the_takeoff_roll_and_nothing_else(self):
        """The blast radius, asserted: a seam that ignores the gate is caught *by that claim*.

        A mutation caught only because it broke something unrelated would leave the takeoff-roll claim
        itself unproven.
        """
        name, anchor, replacement, _ = SEAM_MUTATIONS[0]
        original = read(HARNESS)

        with tempfile.TemporaryDirectory(prefix="phase5_seam_radius_") as directory:
            work_dir = Path(directory)
            mutant_path = work_dir / HARNESS.name
            mutant_path.write_text(original.replace(anchor, replacement), encoding="utf-8")
            binary = compile_harness(work_dir, mutant_path)
            result = subprocess.run([str(binary)], capture_output=True, text=True)

        checks, values, _ = parse_output(result.stdout)
        self.assertFalse(checks["takeoff_roll_is_not_a_rollout_window"])
        self.assertGreater(values["takeoff_roll_vision_cycles"], 0,
                           "with the verdict ignored, the roll must actually actuate vision -- "
                           "otherwise the check above is passing for some other reason")


class Phase5ModelMatchesProductionTest(unittest.TestCase):
    """The composition model is a copy of the manager's mapping, so the copy is held to it.

    `phase5_evidence_validity_state_test.py` pins the call site's transcription statement by
    statement. This class holds the harness to the same list. Without it the two could drift, and the
    composition tests above would keep passing while proving things about a mapping production does
    not use -- which is the failure mode a composition test is most prone to and least able to see.

    The model is allowed to differ only in the names recorded in `MODEL_RENAMES`: the arbiter's inputs
    are the local `rollout_inputs` rather than the member `inputs`, the gate's verdict is the local
    `verdict` rather than the member `_phase5_evidence_verdict`, the receive stamp is read from the
    message struct's own field, and the land detector's stamp is carried on the modelled `Flight`
    rather than on the manager. Any other divergence fails here.
    """

    @classmethod
    def setUpClass(cls):
        if str(TEST_DIR) not in sys.path:
            sys.path.insert(0, str(TEST_DIR))

        import phase5_evidence_validity_state_test as manager_pin
        cls.manager_pin = manager_pin
        # One normalised, comment-stripped, literal-blanked text of the harness. Membership is
        # terminator-anchored -- `statement;` -- because statements here are not extracted from a
        # single function body the way the sibling extracts them, so they can carry leading braces
        # from the block they follow. Requiring the terminating semicolon keeps the match exact
        # without pretending the surrounding text is clean.
        cls.code = manager_pin.normalise(manager_pin.strip_comments(read(HARNESS)))

    def assertTranscribed(self, call_site_statement, count=1):
        expected = model_statement(call_site_statement)
        self.assertEqual(count, self.code.count(f"{expected};"),
                         f"the composition model does not transcribe {expected!r} exactly {count} "
                         "time(s), so it no longer mirrors the call site")

    def test_the_gate_is_given_the_same_flight_inputs(self):
        for expected in self.manager_pin.FLIGHT_INPUTS:
            with self.subTest(statement=expected):
                self.assertTranscribed(expected)

    def test_the_message_is_transcribed_field_for_field(self):
        for expected in self.manager_pin.MESSAGE_FIELDS:
            with self.subTest(statement=expected):
                self.assertTranscribed(expected)

    def test_the_boot_identity_is_taken_from_the_flight(self):
        self.assertTranscribed(self.manager_pin.BOOT_NONCE_INPUT)

    def test_the_arbiter_is_given_the_same_verdict_fields(self):
        for field, source in sorted(self.manager_pin.VERDICT_COPIES.items()):
            with self.subTest(field=field):
                self.assertTranscribed(f"{field} = {source}")

    def test_the_receive_stamp_is_the_receivers_own(self):
        self.assertTranscribed(self.manager_pin.RECEIVE_STAMP)

    def test_the_status_model_derives_the_ownership_the_way_the_publisher_does(self):
        """The status model is a copy of the publisher, so the copy is held to it too.

        `publish_phase5_rollout_status` must not report the verdict's own `authoritative`: through the
        takeoff ground roll the verdict claims the window while the takeoff controller is the one
        writing the frame. A model that copied the verdict would leave the composition above proving an
        ownership the publisher never reports -- the drift this class exists to make impossible.
        """
        manager = read(PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.cpp")
        publisher = manager.split("FixedWingModeManager::publish_phase5_rollout_status", 1)[1]
        publisher = publisher.split("\n}\n", 1)[0]

        self.assertIn(
            "Phase5Rollout::arbiterOwnsWheelContent(_phase5_rollout_verdict, publisher)",
            publisher,
            "the status publisher no longer qualifies the verdict with the cycle's publisher")
        self.assertNotIn(
            "status.authoritative = _phase5_rollout_verdict.authoritative", publisher,
            "the status publisher copies the verdict's ownership, which another controller's frame "
            "can contradict")

        self.assertIn("Phase5Rollout::arbiterOwnsWheelContent(verdict, publisher)", read(HARNESS),
                      "the composition model no longer derives the ownership the way the publisher "
                      "does, so these composition tests prove nothing about the published topic")

    def test_the_gate_and_the_arbiter_are_each_evaluated_once(self):
        """Once each, in that order -- the arbiter's inputs are the gate's verdict for this cycle."""
        gate = "Phase5Evidence::evaluate(admission, flight.now_us, flight.evidence_state)"
        arbiter = "Phase5Rollout::evaluate(rollout_inputs, flight.now_us, flight.rollout_state)"
        self.assertEqual(1, self.code.count(gate), "the gate is not evaluated exactly once per cycle")
        self.assertEqual(1, self.code.count(arbiter),
                         "the arbiter is not evaluated exactly once per cycle")
        self.assertLess(self.code.index(gate), self.code.index(arbiter),
                        "the arbiter runs before the gate, so it reads a verdict from the previous "
                        "cycle and the composition proves nothing about this one")


if __name__ == "__main__":
    unittest.main()
