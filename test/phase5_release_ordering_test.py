"""The Phase 5 ground release, with the mode manager and Commander both running, one scenario per process.

`src/modules/fw_mode_manager/Phase5ReleaseOrderingTest.cpp` is a PX4 functional test: it brings up the
real PX4 runtime, calls the production entry points `commander_main()` and `fw_mode_manager_main()`, and
lets the two run on their own tasks over the real topics. Nothing is stubbed: the acknowledgement the
boundary installs is the one Commander really publishes, in answer to the request the boundary really
sends.

**Why it is not a harness, and why the two existing suites were not enough.** Every other Phase 5 test
drives one side of this boundary with the other side played by the harness -- the binding harness reads
`test/phase5_navigator_landing_binding_harness.cpp`'s own words, "the harness plays Commander here", and
the Commander functional suite records that "the mode manager is not running". Both are honest about it,
and both leave the same gap: neither can say what the *pair* does when their cycles interleave, which is
the interval the release ordering is a statement about.

**One process per scenario.** Commander's armed-generation counter, its admission state and the
parameter store are process-global, and every scenario deliberately arms, asks and -- in one case --
changes the flight while the pair is mid-handshake. Each is therefore launched with `--gtest_filter` in
its own process, and the list is fixed here and compared against the binary in both directions, so a
scenario that was renamed or added on the C++ side fails here rather than silently changing what "the
release ordering is covered" means.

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
# source stem, so `Phase5ReleaseOrderingTest.cpp` becomes the ninja target
# `functional-Phase5ReleaseOrdering` and the file `build/px4_sitl_test/functional-Phase5ReleaseOrdering`.
TARGET = "functional-Phase5ReleaseOrdering"
BINARY = PX4_DIR / "build" / "px4_sitl_test" / TARGET
SOURCE = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "Phase5ReleaseOrderingTest.cpp"

# The gtest suite name, as `TEST_F(ReleaseOrderingFixture, ...)` declares it.
SUITE = "ReleaseOrderingFixture"

# **The list of situations, in the order they are written.** Each is one process. Changing this tuple is
# changing what the suite claims to cover, which is why it is a literal here and compared against the
# binary.
SCENARIOS = (
    # The finding's core: a valid geometry, an armed Commander shown the same geometry, and a vehicle
    # the land detector calls airborne. One cycle, and the boundary must hold -- with nothing in front of
    # `_runway_takeoff.init()` on that cycle, the roll would otherwise start with no release at all.
    "a_matching_geometry_alone_never_starts_the_roll",
    # The positive control, and the delay: the answer Commander really gives is what opens the roll, and
    # it arrives a cycle later than the ask because Commander answers from the committed record.
    "the_confirmation_the_real_commander_gives_is_what_starts_the_roll",
    # The other refusal: Commander answers, and the answer is no. `REFUSAL_GEOMETRY`, published, is what
    # separates "Commander said no" from "Commander is not running".
    "a_refused_installation_never_starts_the_roll",
    # The interval between the confirmation and the initialization, with a flight ending inside it: the
    # accepted answer is still on the topic, still fresh, and must not be usable for the new flight.
    "a_confirmation_that_outlives_its_flight_never_starts_the_roll",
    # The same interval with the flight still the same flight: the vehicle was disarmed after the answer
    # was committed, so the arm cycle the acceptance was granted in is over even though every name the
    # answer carries -- boot, session, transaction, geometry -- is still this vehicle's. The binding the
    # boundary needs is Commander's current lifecycle, not the answer's own account of it.
    "a_confirmation_that_outlives_its_arm_cycle_never_starts_the_roll",
    # The missed edge: the disarm and the re-arm both happen between two of the module's position-driven
    # cycles, so the boundary's own name for the flight never moves and an arm-*generation* comparison
    # against a value it cached itself would agree with itself. The stamp of the arm cycle is the fact
    # the answer cannot manufacture, and the hold has to rest on that. The roll is closed first, with a
    # non-takeoff setpoint, because the gate is only reachable with it closed -- and that staging is
    # asserted to have moved nothing but the roll.
    "a_confirmation_from_a_cycle_the_boundary_never_saw_never_starts_the_roll",
)

# The command a reader needs to make the binary exist. Quoted in the failure rather than executed:
# building is the runner's recorded step, not a side effect of a test.
BUILD_COMMAND = "make px4_sitl_test && ninja -C build/px4_sitl_test %s" % TARGET

# One scenario's own bound. A scenario runs up to forty boundary cycles, each of which waits on a queued
# `Run()` and on Commander's own task; the bound is several times what that can take, and its purpose is
# to turn a hang into a failure rather than to be tight.
RUN_TIMEOUT_SECONDS = 180

# Where the raw per-scenario logs go. Defaults to a fresh temporary directory whose path is printed, so a
# reader of the verifier's captured output can find them; the environment variable overrides it when a
# run wants them kept somewhere specific.
EVIDENCE_ENV = "PHASE5_RELEASE_ORDERING_EVIDENCE_DIR"

_LISTED = re.compile(r"^\s{2}(?P<name>\S+)\s*$")
# Anchored per line, not per string: gtest prints these in the middle of a stream that starts with the
# runtime's own banner, so a bare `^`/`$` would only ever match the first and last lines and every check
# below would be vacuous.
_RUN = re.compile(r"^\[ RUN      \] %s\.(?P<name>\S+)\s*$" % re.escape(SUITE), re.MULTILINE)
_PASSED_ONE = re.compile(r"^\[  PASSED  \] 1 test\.\s*$", re.MULTILINE)
_RUNNING_ONE = re.compile(r"^\[==========\] Running 1 test from 1 test suite\.\s*$", re.MULTILINE)


def _evidence_dir():
    override = os.environ.get(EVIDENCE_ENV)

    if override:
        directory = Path(override)
        directory.mkdir(parents=True, exist_ok=True)
        return directory

    directory = Path(tempfile.mkdtemp(prefix="phase5_release_ordering_"))
    print("phase5 release ordering evidence: %s" % directory)
    return directory


def _launch(scenario, evidence_dir):
    """Run one scenario in its own process and return the record of what actually happened.

    The record is the point: real cwd, real argv, real exit status, and the raw streams. Nothing here is
    summarised, because a wrapper that paraphrased its own evidence would be the one place in this chain
    where a run could be reported as something it was not.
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


class Phase5ReleaseOrderingTest(unittest.TestCase):
    """One process per scenario, and a fixed list checked against what the binary really lists."""

    @classmethod
    def setUpClass(cls):
        cls.evidence_dir = _evidence_dir()

    def test_the_source_is_the_one_the_target_builds(self):
        """The binary and the source have to be the same build, or the run proves another revision."""
        self.assertTrue(SOURCE.is_file(), "the release ordering test source is missing: %s" % SOURCE)

        self.assertTrue(
            BINARY.is_file(),
            "the release ordering functional test binary is missing: %s\n"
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

        If `--gtest_filter` were ignored -- a wrong suite name, a binary that ran everything regardless --
        then "one test ran and passed" would be satisfied by a run of some other test. The control is the
        same invocation with a name that cannot match: it has to execute zero tests.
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
        print("ran %d release ordering scenarios, one process each, from %s"
              % (len(records), self.evidence_dir))


if __name__ == "__main__":
    unittest.main(verbosity=2)
