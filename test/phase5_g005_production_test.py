"""The Phase 5 consumer lifecycle, run as the real module, one scenario per process.

`Phase5G005LifecycleTest.cpp` is a PX4 functional test: it brings up the real PX4 runtime, calls the
production entry point `fw_att_control_main()`, lets the real `wq:nav_and_controllers` thread run the
real queued `Run()`, stops the module through the real `stop` command and starts it again as a second
object. Nothing about it can be observed from a Python test that only reads sources, and nothing about
it can be observed from a C++ test that fakes its own schedule.

So this module is the wrapper the plan asks for, and it exists for four reasons:

  * **The scenarios run at all.** The functional test is built as a ninja target, not collected by the
    test runner, so a suite that was written and never built would otherwise look exactly like a suite
    that passes. This module owns the binary, checks it is there, and fails with the command that
    builds it if it is not.

  * **They run one to a process.** The facility under test is process-global, and its whole subject is
    what survives between module lifetimes *inside one process*. Two scenarios sharing a process would
    each be reading the other's residue, and every cross-scenario claim would be unsound. Each
    scenario is therefore launched with `--gtest_filter` in its own process, and the C++ side asserts
    the pristine precondition rather than skipping.

  * **The list is fixed and checked in both directions.** The plan names the six situations this
    suite has to cover; `SCENARIOS` is that list, and it is compared against what the binary actually
    lists. A scenario renamed on the C++ side, or an extra one added, fails here rather than silently
    changing what "the lifecycle is covered" means.

  * **A run that did nothing is not a pass.** Exit status alone cannot tell a scenario that ran and
    passed from one that was filtered away, so every launch is required to have *executed exactly one
    test* -- one `[ RUN ]` line, one `[ PASSED ] 1 test.` and no `[ FAILED ]` -- and the filter itself
    is negative-controlled with a name that matches nothing.

What this module deliberately does not do: it does not build the binary, it does not touch the
production tree, and it does not start a simulator. The build is a separate, recorded command (see the
module docstring of the C++ file for what it is and what it costs).
"""

import os
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
PX4_DIR = Path(__file__).resolve().parents[1]
TEST_DIR = Path(__file__).resolve().parent

# The functional test's target name. `px4_add_functional_gtest` strips the trailing `Test` from the
# source stem, so `Phase5G005LifecycleTest.cpp` becomes the ninja target `functional-Phase5G005Lifecycle`
# and the file `build/px4_sitl_test/functional-Phase5G005Lifecycle`.
TARGET = "functional-Phase5G005Lifecycle"
BINARY = PX4_DIR / "build" / "px4_sitl_test" / TARGET
SOURCE = PX4_DIR / "src" / "modules" / "fw_att_control" / "Phase5G005LifecycleTest.cpp"

# The gtest suite name, as `TEST(Phase5G005Lifecycle, ...)` declares it.
SUITE = "Phase5G005Lifecycle"

# **The plan's list, in the plan's order.** Six situations, each one process. Changing this tuple is
# changing what the suite claims to cover, which is exactly why it is a literal here and compared
# against the binary rather than derived from it.
SCENARIOS = (
    "no_ownership_create_and_rebuild",
    "held_ownership_then_exit_and_rebuild",
    "differing_allocation_and_storage_residue",
    "old_topic_read_before_new_instance_registration",
    "init_failure_gets_no_grantable_registration",
    "consumer_and_manager_rebuilt_in_either_order",
)

# The command a reader needs to make the binary exist. Quoted in the failure rather than executed:
# building is the runner's recorded step, not a side effect of a test.
BUILD_COMMAND = "make px4_sitl_test && ninja -C build/px4_sitl_test %s" % TARGET

# One scenario's own bound. The slowest is the one that has to wait out PX4's forced-stop timeout on a
# module whose first cycle never ran; 120 s is several times that, and the point of the bound is to turn
# a hang into a failure rather than to be tight.
RUN_TIMEOUT_SECONDS = 120

# Where the raw per-scenario logs go. Defaults to a fresh temporary directory whose path is printed, so
# a reader of the verifier's captured output can find them; `PHASE5_G005_EVIDENCE_DIR` overrides it when
# a run wants them kept somewhere specific.
EVIDENCE_ENV = "PHASE5_G005_EVIDENCE_DIR"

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

    directory = Path(tempfile.mkdtemp(prefix="phase5_g005_lifecycle_"))
    print("phase5 g005 lifecycle evidence: %s" % directory)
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


class Phase5G005LifecycleWrapperTest(unittest.TestCase):
    """One process per scenario, and a fixed list checked against what the binary really lists."""

    @classmethod
    def setUpClass(cls):
        cls.evidence_dir = _evidence_dir()

    def test_the_source_is_the_one_the_target_builds(self):
        """The binary and the source have to be the same build, or the run proves another revision."""
        self.assertTrue(SOURCE.is_file(), "the lifecycle test source is missing: %s" % SOURCE)

        self.assertTrue(
            BINARY.is_file(),
            "the lifecycle functional test binary is missing: %s\n"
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
            "the binary's scenario list is not the plan's list; listed=%r planned=%r"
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
        print("ran %d lifecycle scenarios, one process each, from %s"
              % (len(records), self.evidence_dir))


if __name__ == "__main__":
    unittest.main(verbosity=2)
