"""The Commander landing auto-disarm branch, run as the real module, one scenario per process.

`src/modules/commander/Phase5CommanderDisarmTest.cpp` is a PX4 functional test: it brings up the real
PX4 runtime, calls the production entry point `commander_main()`, and then drives the module the way a
vehicle does -- `vehicle_land_detected` for the landed estimate, `vehicle_command` for arming and
disarming, `action_request` for the kill switch, `ground_alignment_status` for a Phase 3 alignment,
and the Phase 5 handshake and rollout topics for a session. Nothing is stubbed and no Commander field
is written from the test.

**Why it is not a harness.** `test/phase5_commander_disarm_harness.cpp` executes the Commander-side
*policy* -- `Phase5DisarmAcceptance`, the admission, the clears -- and the production `Hysteresis`
that drives the two windows. What no harness can execute is the branch that consumes the policy:
the order of the tests in `Commander::handleAutoDisarm()`, which parameter owns which phase, the
re-check between the approval and the disarm, and whether the emergency paths reach the gate at all.
Those are properties of the module, and this is the module running.

**One process per scenario.** Commander's task, its parameters and its armed-generation counter are
process-global, and every scenario needs them in a known state -- a parameter a previous scenario moved
would change what the next one measures, and the scenarios deliberately arm and disarm. Each is
therefore launched with `--gtest_filter` in its own process, and the list is fixed here and compared
against the binary in both directions, so a scenario that was renamed or added on the C++ side fails
here rather than silently changing what "the branch is covered" means.

**What a green run here does not claim.** The mode manager is not running, so the ground-release
boundary itself -- the geometry validation, the hold, the ack consumption -- is covered by
`test/phase5_navigator_landing_binding_test.py`, which runs the real `FixedWingModeManager`, and by
`test/phase5_phase3_differential_test.py`. Four mission-completion scenarios additionally publish
valid mission and navigation inputs, wait for Commander's actual navigation health, request the
built-in AUTO_MISSION through vehicle_command, and assert the mode Commander publishes. They exercise
stop-before-finish, finish-before-stop, stale approval at finish, and stock dwell with no accepted
session through the real handleAutoDisarm branch. No Commander field or health gate is overridden.
This proves Commander ordering under supplied mission-result inputs, not Navigator physically flying
the mission or the complete Manager-to-Commander runtime chain.

**What this module does not do.** It does not build the binary, it does not touch the production tree,
and it does not start a simulator. The build is a separate, recorded command.
"""

import os
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
PX4_DIR = Path(__file__).resolve().parents[1]

# The functional test's target name. `px4_add_functional_gtest` strips the trailing `Test` from the
# source stem, so `Phase5CommanderDisarmTest.cpp` becomes the ninja target
# `functional-Phase5CommanderDisarm` and the file `build/px4_sitl_test/functional-Phase5CommanderDisarm`.
TARGET = "functional-Phase5CommanderDisarm"
BINARY = PX4_DIR / "build" / "px4_sitl_test" / TARGET
SOURCE = PX4_DIR / "src" / "modules" / "commander" / "Phase5CommanderDisarmTest.cpp"

# The gtest suite name, as `TEST_F(CommanderFixture, ...)` declares it.
SUITE = "CommanderFixture"

# **The list of situations, in the order they are written.** Each is one process, and each is a
# distinct branch of `handleAutoDisarm` or a distinct way into it. Changing this tuple is changing
# what the suite claims to cover, which is why it is a literal here and compared against the binary.
SCENARIOS = (
    # No Phase 5 session anywhere: the stock landing dwell, unmodified.
    "the_stock_landing_dwell_disarms_with_no_phase5_session",
    # Landed from the moment it arms, so the takeoff latch never sets: the landing dwell is not the
    # window that applies, and must not be the one that fires.
    "a_flight_that_never_takes_off_is_not_ended_by_the_landing_dwell",
    # `COM_DISARM_PRFLT` on its own, as the baseline the next scenario is a deviation from.
    "the_preflight_window_ends_a_flight_that_sits_armed_on_the_ground",
    # The same window with a provably running Phase 3 alignment holding it open, and the ordinary
    # window running down once the proof stops.
    "a_proven_alignment_holds_the_preflight_window_and_lets_it_run_down",
    # The decision the change exists for: a deferring rollout holds the dwell, and an approved stop
    # releases it through the ordinary disarm.
    "a_deferring_rollout_holds_the_dwell_until_it_approves_the_stop",
    # The dangerous direction: the rollout goes quiet and the dwell must not take over.
    "a_rollout_that_goes_silent_does_not_hand_back_to_the_dwell",
    # The same danger by a different route: a well formed status naming *another* flight, saying its
    # own session is over, is not a statement about this one and must not end the session -- and the
    # status that does name this flight must end it without releasing an expired dwell, which is
    # asserted as a floor on when the disarm can happen rather than by watching for it.
    "a_foreign_status_holds_the_session_and_a_verified_exit_restarts_the_dwell",
    # Emergency paths, which are not the gate's business.
    "the_kill_switch_disarms_through_an_active_phase5_hold",
    "a_commanded_disarm_is_not_gated_on_the_rollout",
    # The rollout's own report that its stop cannot be measured.
    "an_unmeasurable_stop_holds_the_dwell_with_no_way_through",
    # What an approval has to name: `disarm_ready` is a bool every attempt on this boot also wrote, so
    # the release it is an approval of -- transaction and arm cycle -- is what makes it this flight's.
    "an_approval_bound_to_another_release_does_not_disarm",
    # And what it has to rest on: a current status over a ground-speed sample that is no longer
    # current is a claim about a moment the vehicle has left, and the disarm is re-validated on it.
    "an_approval_resting_on_a_stale_sample_does_not_disarm",
    # The handshake is serviced whether or not an auto-disarm is configured, because the boundary
    # holds the takeoff on the answer and the parameters are not about the takeoff.
    "the_release_is_answered_with_both_auto_disarms_disabled",
    # A republished alignment frame is not a running alignment: freshness alone would let a wedged
    # publisher refresh the preflight timer forever.
    "a_republished_alignment_frame_does_not_hold_the_preflight_window",
    # The identity latch is reset by an arm cycle, or the correction stops correcting after the first
    # flight of the vehicle's life.
    "a_new_alignment_is_proven_again_after_a_new_arm_cycle",
    # Which release the binding is on, decided by the requester's own attempt counter rather than by
    # the order the requests arrived in: an earlier attempt does not replace what is installed, and a
    # later one is adopted. Both are measured on the vehicle -- which release the landing auto-disarm
    # actually acts on -- because the installed id is not otherwise visible from outside Commander.
    "an_earlier_attempt_does_not_replace_the_installed_release",
    "a_later_attempt_is_adopted_and_the_earlier_one_stops_being_installed",
    # A transaction that does not derive from the attempt on its own request is refused, and the
    # coherent request for the same attempt is admitted, so the refusal is of the pairing and not of
    # the attempt.
    "a_transaction_that_does_not_derive_from_its_attempt_is_refused",
    # Real Commander mission-completion gates, appended in C++ registration order.
    "mission_completion_after_stop_consumes_only_fresh_approval",
    "stop_after_mission_completion_never_uses_stock_dwell",
    "mission_completion_does_not_revive_stale_stop_approval",
    "stock_dwell_waits_for_actual_mission_completion",
)

# The command a reader needs to make the binary exist. Quoted in the failure rather than executed:
# building is the runner's recorded step, not a side effect of a test.
BUILD_COMMAND = "make px4_sitl_test && ninja -C build/px4_sitl_test %s" % TARGET

# One scenario's own bound. The slowest waits out the kill switch's own five second hysteresis before
# it can conclude anything; the bound is several times that, and its purpose is to turn a hang into a
# failure rather than to be tight.
RUN_TIMEOUT_SECONDS = 180

# Where the raw per-scenario logs go. Defaults to a fresh temporary directory whose path is printed,
# so a reader of the verifier's captured output can find them; the environment variable overrides it
# when a run wants them kept somewhere specific.
EVIDENCE_ENV = "PHASE5_COMMANDER_INTEGRATION_EVIDENCE_DIR"

_LISTED = re.compile(r"^\s{2}(?P<name>\S+)\s*$")
# Anchored per line, not per string: gtest prints these in the middle of a stream that starts with the
# runtime's own banner, so a bare `^`/`$` would only ever match the first and last lines and every
# check below would be vacuous.
_RUN = re.compile(r"^\[ RUN      \] %s\.(?P<name>\S+)\s*$" % re.escape(SUITE), re.MULTILINE)
_PASSED_ONE = re.compile(r"^\[  PASSED  \] 1 test\.\s*$", re.MULTILINE)
_RUNNING_ONE = re.compile(r"^\[==========\] Running 1 test from 1 test suite\.\s*$", re.MULTILINE)


def _evidence_dir():
    override = os.environ.get(EVIDENCE_ENV)

    if override:
        directory = Path(override)
        directory.mkdir(parents=True, exist_ok=True)
        return directory

    directory = Path(tempfile.mkdtemp(prefix="phase5_commander_disarm_"))
    print("phase5 commander disarm evidence: %s" % directory)
    return directory


def _launch(scenario, evidence_dir):
    """Run one scenario in its own process and return the record of what actually happened.

    The record is the point: real cwd, real argv, real exit status, and the raw streams. Nothing here
    is summarised, because a wrapper that paraphrased its own evidence would be the one place in this
    chain where a run could be reported as something it was not.
    """
    argv = [str(BINARY), "--gtest_filter=%s.%s" % (SUITE, scenario)]
    log = evidence_dir / ("%s.log" % scenario)

    try:
        result = subprocess.run(
            argv,
            cwd=str(PX4_DIR),
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=RUN_TIMEOUT_SECONDS,
        )
    except subprocess.TimeoutExpired as expired:
        # A timeout is a failure, not an error to be re-raised past the record: the log has to exist so
        # the next reader can see where it stopped.
        stdout = (expired.stdout or b"").decode("utf-8", "replace")
        stderr = (expired.stderr or b"").decode("utf-8", "replace")
        _write_log(log, argv, None, stdout, stderr)
        raise AssertionError(
            "%s did not finish within %d s; its output is in %s"
            % (scenario, RUN_TIMEOUT_SECONDS, log)
        )

    stdout = result.stdout.decode("utf-8", "replace")
    stderr = result.stderr.decode("utf-8", "replace")
    _write_log(log, argv, result.returncode, stdout, stderr)

    return {
        "scenario": scenario,
        "cwd": str(PX4_DIR),
        "argv": argv,
        "exit_code": result.returncode,
        "stdout": stdout,
        "stderr": stderr,
        "log": str(log),
    }


def _write_log(path, argv, exit_code, stdout, stderr):
    """The raw record, header first so the exact invocation travels with the output it produced."""
    header = [
        "cwd=%s" % PX4_DIR,
        "argv=%s" % " ".join(argv),
        "exit_code=%s" % ("timeout" if exit_code is None else exit_code),
    ]
    path.write_text("\n".join(header) + "\n" + stdout + stderr, encoding="utf-8")


def _listed_scenarios(stdout):
    """The scenario names `--gtest_list_tests` printed, in the order it printed them."""
    names = []
    in_suite = False

    for line in stdout.splitlines():
        if line.startswith("%s." % SUITE):
            in_suite = True
            continue

        if not in_suite:
            continue

        match = _LISTED.match(line)

        if match:
            names.append(match.group("name"))

        elif line.strip() and not line.startswith(" "):
            in_suite = False

    return names


class Phase5CommanderDisarmIntegrationTest(unittest.TestCase):
    """One process per scenario, and a fixed list checked against what the binary really lists."""

    @classmethod
    def setUpClass(cls):
        cls.evidence_dir = _evidence_dir()

    def test_the_source_is_the_one_the_target_builds(self):
        """The binary and the source have to be the same build, or the run proves another revision."""
        self.assertTrue(SOURCE.is_file(), "the Commander disarm test source is missing: %s" % SOURCE)

        self.assertTrue(
            BINARY.is_file(),
            "the Commander disarm functional test binary is missing: %s\n"
            "it is built as a ninja target and is not collected by the test runner. Build it with:\n"
            "  cd %s\n  %s" % (BINARY, PX4_DIR, BUILD_COMMAND),
        )

        self.assertTrue(
            BINARY.stat().st_mtime >= SOURCE.stat().st_mtime,
            "%s is older than %s, so the binary is not a build of the source under test"
            % (BINARY, SOURCE),
        )

    def test_the_binary_lists_exactly_the_planned_scenarios(self):
        """Both directions. A missing scenario is uncovered work; an extra one is a changed claim."""
        result = subprocess.run(
            [str(BINARY), "--gtest_list_tests"],
            cwd=str(PX4_DIR),
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=RUN_TIMEOUT_SECONDS,
        )
        stdout = result.stdout.decode("utf-8", "replace")
        listed = _listed_scenarios(stdout)

        self.assertEqual(result.returncode, 0, "listing the scenarios failed:\n%s" % stdout)
        self.assertEqual(
            listed,
            list(SCENARIOS),
            "the binary's scenario list is not the declared list; listed=%r declared=%r"
            % (listed, list(SCENARIOS)),
        )

    def test_a_scenario_name_that_does_not_exist_runs_nothing(self):
        """The negative control for the filter, without which every launch below proves nothing.

        If `--gtest_filter` were ignored -- a wrong suite name, a binary that ran everything regardless
        -- then "one test ran and passed" would be satisfied by a run of some other test. The control is
        the same invocation with a name that cannot match: it has to execute zero tests.
        """
        result = subprocess.run(
            [str(BINARY), "--gtest_filter=%s.this_scenario_does_not_exist" % SUITE],
            cwd=str(PX4_DIR),
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=RUN_TIMEOUT_SECONDS,
        )
        stdout = result.stdout.decode("utf-8", "replace")

        self.assertIn(
            "0 tests from 0 test suites",
            stdout,
            "a name that matches no scenario still ran something, so --gtest_filter is not being "
            "honoured and the per-scenario runs below cannot be attributed:\n%s" % stdout,
        )

    def test_every_scenario_runs_alone_and_passes(self):
        """Each scenario in its own process, with its own bound, its own exit status and its own log."""
        records = []

        for scenario in SCENARIOS:
            with self.subTest(scenario=scenario):
                record = _launch(scenario, self.evidence_dir)
                records.append(record)

                self.assertEqual(
                    record["exit_code"],
                    0,
                    "%s exited %s; full log: %s\n%s"
                    % (scenario, record["exit_code"], record["log"], record["stdout"]),
                )

                # Exit status alone is not enough. A filtered-away scenario exits 0 having run nothing,
                # and a scenario that aborted before its assertions could still exit 0 on some paths --
                # so the run has to show one test started, one test passed, and no failure line.
                executed = _RUN.findall(record["stdout"])

                self.assertEqual(
                    executed,
                    [scenario],
                    "%s did not execute exactly its own scenario; the test that ran was %r. "
                    "Full log: %s" % (scenario, executed, record["log"]),
                )
                self.assertRegex(record["stdout"], _RUNNING_ONE)
                self.assertRegex(record["stdout"], _PASSED_ONE)
                self.assertNotIn(
                    "[  FAILED  ]",
                    record["stdout"],
                    "%s reported a failure; full log: %s\n%s"
                    % (scenario, record["log"], record["stdout"]),
                )

        self.assertEqual(len(records), len(SCENARIOS))
        # Named once at the end, so the evidence directory reaches the verifier's captured output even
        # when every assertion above passed.
        print("ran %d Commander disarm scenarios, one process each, from %s"
              % (len(records), self.evidence_dir))


if __name__ == "__main__":
    unittest.main(verbosity=2)
