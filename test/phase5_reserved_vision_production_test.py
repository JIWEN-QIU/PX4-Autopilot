"""The reserved-vision and consumer-rebuild protocol, run on the host against the real sources.

`Phase5Rollout.cpp` holds two things the plan treats as one: the arbiter that decides a reserved
heading may drive the wheel, and the registration facility that decides *whose* heading it is. The
protocol between them -- reserve before the first publish, consume under the reserved token, clear
completely, report a receipt that names the ledger's own binding, and close an obligation whose
consumer was rebuilt only on a proof that the rebuilt consumer cleared the residue -- is the part a
firmware build cannot check and a simulator would exercise too slowly to be read.

So this suite compiles `phase5_reserved_vision_harness.cpp` against the production
`Phase5Rollout.cpp`, the production `fw_wheel_controller.cpp` and the real `geo.cpp`, and runs the
harness once per scenario in a fresh process. What makes that mean something:

  * **The facility under test is the production one.** The harness reimplements no rule; the suite
    asserts the compiled translation units are the production paths and not the pre-change copies
    preserved for the differential.

  * **Each scenario is non-vacuous.** A scenario that stopped mid-way would still print `failures=0`.
    Every scenario has a floor on its check count, the run as a whole has a floor, and every
    `RegistryRefusal` code and every `WheelObligation` state the ledger can return is required to
    appear in the assertions actually printed.

  * **The scenarios are deterministic.** Each is run twice in a fresh process and the two outputs must
    be byte-identical -- the facility is process-global, so a scenario that leaked state into its own
    second run would make every cross-scenario claim in the harness unsound.

  * **A misspelled scenario is an error, not a pass.** The name the driver asks for is checked to have
    been rejected, so a rename cannot turn the suite green by running nothing.

  * **Every step-11 scenario is accounted for, and nothing else is.** The plan names the situations
    this suite has to cover; the mapping below binds each one to the scenario that covers it, in both
    directions, so a scenario that covers nothing the plan asked for is visible.

  * **The production wiring is asserted where it cannot be executed.** The manager and the consumer
    are firmware objects and cannot be linked here, so the call sites that reserve, report, close and
    alarm are read out of their real sources: the facility is reached through its process-wide
    accessor, the consumer's report is filled from the facility's own records rather than from what
    the consumer believes, and the complete clear is one inline definition with one caller.

The suite starts no simulator, touches no baseline copy, and writes only inside its own temporary
directory.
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
FW_ATT_DIR = PX4_DIR / "src" / "modules" / "fw_att_control"

ROLLOUT_HEADER = RUNWAY_DIR / "Phase5Rollout.h"
ROLLOUT_SOURCE = RUNWAY_DIR / "Phase5Rollout.cpp"
WHEEL_HEADER = FW_ATT_DIR / "fw_wheel_controller.h"
WHEEL_SOURCE = FW_ATT_DIR / "fw_wheel_controller.cpp"
GEO_SOURCE = PX4_DIR / "src" / "lib" / "geo" / "geo.cpp"

MANAGER_SOURCE = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.cpp"
CONSUMER_SOURCE = FW_ATT_DIR / "FixedwingAttitudeControl.cpp"
CONSUMER_HEADER = FW_ATT_DIR / "FixedwingAttitudeControl.hpp"

HARNESS_SOURCE = TEST_DIR / "phase5_reserved_vision_harness.cpp"

# The pre-change tree preserved for the differential. The harness must not be built against it: a
# reserved-vision suite compiled against the code that has no facility would not compile at all, and
# a differential compiled against the tree under test would pass forever.
BASELINE_DIR = REPO_ROOT / "outputs" / "phase5_g005_implementation" / "baseline"

LIST_LINE = re.compile(r"^SCENARIO (?P<name>\S+)$")
HEADER_LINE = re.compile(r"^PHASE5_RESERVED_VISION v1 scenarios=(?P<count>\d+)$")
CHECK_LINE = re.compile(r"^CHECK (?P<name>\S+) (?P<verdict>PASS|FAIL)(?: (?P<detail>.*))?$")
SUMMARY_LINE = re.compile(r"^SUMMARY scenario=(?P<name>\S+) checks=(?P<checks>\d+) failures=(?P<failures>\d+)$")
EXPECTED_TOKEN = re.compile(r"expected=(?P<token>[a-z_]+)")

# The arbiter's own claims, cross-checked against the ledger on every cycle it evaluates. These are
# printed as they are found and are not `CHECK` lines, so a scenario which tripped one would still
# summarise `failures=0` -- which is why the driver refuses any scenario that printed one.
VIOLATION_PREFIX = "VIOLATION "

# The scenarios the harness declares. Pinned here rather than read off the binary so that deleting a
# scenario is a failure and not a smaller run: this list is what the plan asked to be covered.
REQUIRED_SCENARIOS = (
    "first_frame_after_reservation",
    "same_token_update_is_one_ownership",
    "foreign_and_closed_tokens_refused",
    "allocation_refused_but_update_accepted",
    "receipt_closes_and_repeats",
    "old_receipt_cannot_close_new_obligation",
    "foreign_receipt_refused",
    "old_receipt_refused_after_rebuild",
    "consumer_self_clean_first",
    "manager_delay_and_dropped_cleanup_frames",
    "send_cap_latches_and_refuses_new_owner",
    "rebuild_proof_both_orders",
    "missing_teardown_proof_keeps_obligation",
    "rebuild_that_never_owned_is_grantable",
    "process_identity_settled_once",
    "restart_inherits_nothing",
    "complete_clear_and_native_nan",
)

# The step-11 wording on the left, the scenarios that discharge it on the right, plus the two
# questions the review rounds separated (R5's first-frame-after-reservation, R4's rebuild closure).
# Every scenario above has to be claimed by at least one row, so this is a covering both ways.
SCENARIO_COVERAGE = {
    "first-frame consumption after reservation": ("first_frame_after_reservation",),
    "same-token valid-update consumption": (
        "first_frame_after_reservation",
        "same_token_update_is_one_ownership",
    ),
    "foreign/closed-token refusal": ("foreign_and_closed_tokens_refused",),
    "allocating a new owner is not the same gate as consuming a reserved one": (
        "allocation_refused_but_update_accepted",
    ),
    "the receipt closes the obligation and repeats idempotently": ("receipt_closes_and_repeats",),
    "old receipts arriving first": (
        "old_receipt_cannot_close_new_obligation",
        "old_receipt_refused_after_rebuild",
        "foreign_receipt_refused",
    ),
    "consumer autonomous expiry": ("consumer_self_clean_first",),
    "Manager delay": ("manager_delay_and_dropped_cleanup_frames",),
    "dropped cleanup frames": ("manager_delay_and_dropped_cleanup_frames",),
    "the send cap": ("send_cap_latches_and_refuses_new_owner",),
    "both object-rebuild orders": ("rebuild_proof_both_orders",),
    "a full process restart": ("restart_inherits_nothing", "process_identity_settled_once"),
    "init failure": ("missing_teardown_proof_keeps_obligation",),
    "lost proof": ("missing_teardown_proof_keeps_obligation",),
    "a rebuild that never owned Phase 5": ("rebuild_that_never_owned_is_grantable",),
    "a module rebuild is not a process restart": ("process_identity_settled_once",),
    "after neutral the native NAN takes over and a non-finite rate must not return the old output": (
        "complete_clear_and_native_nan",
    ),
}

# Every refusal code the ledger can return, and where each is produced. `capacity` is listed apart:
# it is reachable only from a wrapped token counter or from a full proof record table, and the second
# is structurally out of reach while a single obligation is open (see the test that documents it), so
# it is asserted to exist in the source rather than manufactured in a scenario.
REQUIRED_REFUSAL_TOKENS = (
    "ok",
    "no_process",
    "no_consumer",
    "consumer_not_grantable",
    "stale_instance",
    "process_mismatch",
    "obligation_open",
    "token_mismatch",
    "token_closed",
    "fault_latched",
    "no_obligation",
    "purpose",
)
STRUCTURALLY_UNREACHABLE_REFUSAL = "capacity"

# The obligation states the ledger can be in. `none` is asserted numerically by the restart scenario
# (`a_restart_has_no_obligation expected=0 actual=0`) because a fresh ledger has no token to name.
REQUIRED_OBLIGATION_TOKENS = (
    "possibly_owned",
    "active",
    "owed",
    "closed_ack",
    "closed_by_rebuild",
    "fault",
)
NUMERICALLY_ASSERTED_OBLIGATION = "none"

# Floors that make a truncated run visible. The 17 scenarios print 276 checks between them; the
# smallest prints 8. The floors sit well below the real numbers so that an added check is never a
# failure, and well above what a scenario that returned early would print.
MINIMUM_CHECKS_PER_SCENARIO = 8
MINIMUM_TOTAL_CHECKS = 250

COMPILE_TIMEOUT_SECONDS = 300
RUN_TIMEOUT_SECONDS = 120

# The three state fields as the header has always declared them: no initialiser on any of them. The
# plan's declaration revert puts them back to exactly these, so they are pinned as text here.
WHEEL_STATE_DECLARATIONS = (
    "float _last_output;",
    "float _integrator;",
    "float _body_rate_setpoint;",
)

# Each write in `clear_phase5_owned_state()`, and the one check in the complete-clear scenario that
# stops passing when that write is deleted. The three are named together because the control is the
# point: two of the checks above read the clear back through calls that return a *different* field, so
# without a build that removes each write in turn there is nothing saying the checks are about the
# clear rather than about the scenario happening to start from zero.
CLEAR_WRITES = (
    ("_last_output = 0.f;", "the_complete_clear_removes_the_old_output"),
    ("_body_rate_setpoint = 0.f;", "the_complete_clear_removes_the_cached_setpoint"),
    ("_integrator = 0.f;", "the_complete_clear_removes_the_integrator"),
)

CLEAR_SCENARIO = "complete_clear_and_native_nan"

_BUILD = {}


def _strip_line_comments(source):
    """The source with `//` comments removed, so brace matching is not confused by prose."""
    return re.sub(r"//[^\n]*", "", source)


def _function_body(source, marker):
    """The brace-matched body of the function whose definition contains `marker`.

    Read by matching braces rather than by line number: a line number would fail on any edit above,
    which is the edit most likely to matter, and would say nothing about whether the body still does
    what is asserted of it.
    """
    stripped = _strip_line_comments(source)
    start = stripped.index(marker)
    brace = stripped.index("{", start)
    depth = 0

    for index in range(brace, len(stripped)):
        if stripped[index] == "{":
            depth += 1
        elif stripped[index] == "}":
            depth -= 1

            if depth == 0:
                return stripped[brace:index + 1]

    raise AssertionError("the body of %r was never closed" % marker)


def _board_include_dir(work_dir):
    """A directory holding `px4_boardconfig.h`, and where it came from.

    The header is generated by a build, so a build tree that already has one is preferred -- that is
    the configuration the firmware is actually compiled against. Without one, the three constants
    these host-compiled sources read are supplied directly rather than skipped: the alternative is a
    suite that cannot run until something else has.
    """
    generated = PX4_DIR / "build" / "px4_sitl_default" / "px4_boardconfig.h"

    if generated.is_file():
        return generated.parent, "generated"

    stub = Path(work_dir) / "board_stub"
    stub.mkdir()
    (stub / "px4_boardconfig.h").write_text(
        "#pragma once\n"
        "#define BOARD_NUM_IO_TIMERS 0\n"
        "#define PX4_NUMBER_I2C_BUSES 0\n"
        "#define BOARD_NUM_SPI_CFG_HW_VERSIONS 0\n"
    )
    return stub, "stub"


def build_harness():
    """Compile the harness once per process and return (path, record of how it was built)."""
    if _BUILD:
        return _BUILD["binary"], _BUILD["record"]

    for path in (ROLLOUT_SOURCE, ROLLOUT_HEADER, WHEEL_SOURCE, WHEEL_HEADER, GEO_SOURCE, HARNESS_SOURCE):
        if not path.is_file():
            raise AssertionError("the source this suite links is missing at %s" % path)

    work_dir = tempfile.mkdtemp(prefix="phase5_reserved_vision_")
    board_dir, board_source = _board_include_dir(work_dir)
    binary = Path(work_dir) / "reserved_vision_harness"

    argv = [
        "g++",
        "-std=gnu++17",
        "-O1",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-I", str(board_dir),
        "-I", str(PX4_DIR / "platforms" / "common" / "include"),
        "-I", str(PX4_DIR / "src"),
        "-I", str(PX4_DIR / "src" / "lib"),
        "-I", str(PX4_DIR / "src" / "lib" / "matrix"),
        "-I", str(FW_ATT_DIR),
        "-I", str(PX4_DIR / "src" / "modules" / "fw_mode_manager"),
        "-I", str(RUNWAY_DIR),
        "-o", str(binary),
        str(HARNESS_SOURCE),
        str(ROLLOUT_SOURCE),
        str(WHEEL_SOURCE),
        str(GEO_SOURCE),
    ]

    result = subprocess.run(
        argv,
        cwd=str(REPO_ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=COMPILE_TIMEOUT_SECONDS,
    )

    if result.returncode != 0:
        raise AssertionError(
            "the reserved-vision harness did not compile:\n%s"
            % result.stdout.decode("utf-8", "replace")
        )

    _BUILD["binary"] = binary
    _BUILD["record"] = {"argv": argv, "board_source": board_source, "sources": [str(HARNESS_SOURCE),
                                                                               str(ROLLOUT_SOURCE),
                                                                               str(WHEEL_SOURCE),
                                                                               str(GEO_SOURCE)]}
    return _BUILD["binary"], _BUILD["record"]


def _run(argv, timeout_seconds=RUN_TIMEOUT_SECONDS):
    """Run the harness binary and return (returncode, stdout, stderr) as text."""
    result = subprocess.run(
        argv,
        cwd=str(REPO_ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        timeout=timeout_seconds,
    )
    return (result.returncode,
            result.stdout.decode("utf-8", "replace"),
            result.stderr.decode("utf-8", "replace"))


def _without_clear_write(header, write):
    """The header with one assignment deleted from `clear_phase5_owned_state()`'s body.

    Matched inside the clear's own brace-matched body rather than by whole-file text, because
    `_integrator = 0.f;` also appears in `reset_integrator()`: a whole-file substitution would delete
    Phase 3's reset as well and the control would then be measuring two changes at once.
    """
    marker = "void clear_phase5_owned_state()"
    body = _function_body(header, marker)
    line = "\t\t" + write + "\n"

    if body.count(line) != 1:
        raise AssertionError(
            "the clear's body does not contain exactly one %r to remove (%d matches)"
            % (write, body.count(line))
        )

    if header.count(body) != 1:
        raise AssertionError("the clear's body could not be located verbatim in the header")

    return header.replace(body, body.replace(line, ""), 1)


def build_mutant_harness(write):
    """Compile the harness against a header with one of the clear's writes removed.

    The mutant directory goes on the include path ahead of the module directory, and the mutant's own
    translation unit is compiled in place of the module's, so the only thing that differs from the
    real build is the one deleted statement.
    """
    work_dir = Path(tempfile.mkdtemp(prefix="phase5_reserved_vision_mutant_"))
    mutant_dir = work_dir / "mutant_fw_att_control"
    mutant_dir.mkdir()

    for name in ("fw_wheel_controller.h", "fw_wheel_controller.cpp", "FixedwingAttitudeControl.cpp"):
        (mutant_dir / name).write_bytes((FW_ATT_DIR / name).read_bytes())

    (mutant_dir / "fw_wheel_controller.h").write_text(
        _without_clear_write(_source(WHEEL_HEADER), write), encoding="utf-8"
    )

    board_dir, _ = _board_include_dir(work_dir)
    binary = work_dir / "reserved_vision_mutant"

    argv = [
        "g++", "-std=gnu++17", "-O1", "-Wall", "-Wextra", "-Werror",
        "-I", str(board_dir),
        "-I", str(PX4_DIR / "platforms" / "common" / "include"),
        "-I", str(PX4_DIR / "src"),
        "-I", str(PX4_DIR / "src" / "lib"),
        "-I", str(PX4_DIR / "src" / "lib" / "matrix"),
        "-I", str(mutant_dir),
        "-I", str(PX4_DIR / "src" / "modules" / "fw_mode_manager"),
        "-I", str(RUNWAY_DIR),
        "-o", str(binary),
        str(HARNESS_SOURCE),
        str(ROLLOUT_SOURCE),
        str(mutant_dir / "fw_wheel_controller.cpp"),
        str(GEO_SOURCE),
    ]

    result = subprocess.run(
        argv, cwd=str(REPO_ROOT), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        timeout=COMPILE_TIMEOUT_SECONDS,
    )

    if result.returncode != 0:
        raise AssertionError(
            "the mutant harness for %r did not compile, so the control proves nothing about the "
            "check it is meant to fail:\n%s"
            % (write, result.stdout.decode("utf-8", "replace"))
        )

    return binary


def list_scenarios():
    """The scenario names the binary declares, in the order it declares them."""
    binary, _ = build_harness()
    returncode, stdout, _ = _run([str(binary), "list"])

    if returncode != 0:
        raise AssertionError("the harness did not list its scenarios: exit %d" % returncode)

    header = None
    names = []

    for line in stdout.splitlines():
        header_match = HEADER_LINE.match(line)

        if header_match:
            header = int(header_match.group("count"))
            continue

        name_match = LIST_LINE.match(line)

        if name_match:
            names.append(name_match.group("name"))

    if header is None:
        raise AssertionError("the harness printed no scenario header:\n%s" % stdout)

    if header != len(names):
        raise AssertionError("the harness announced %d scenarios and listed %d" % (header, len(names)))

    return names


def run_scenario(name):
    """Run one scenario in a fresh process and return (returncode, stdout, stderr)."""
    binary, _ = build_harness()
    return _run([str(binary), name])


def parse_checks(stdout):
    """The (name, verdict, detail) of every CHECK line in a scenario's output."""
    checks = []

    for line in stdout.splitlines():
        match = CHECK_LINE.match(line)

        if match:
            checks.append((match.group("name"), match.group("verdict"), match.group("detail") or ""))

    return checks


def parse_summary(stdout):
    """The (scenario, checks, failures) a scenario reported, or None if it reported none."""
    for line in stdout.splitlines():
        match = SUMMARY_LINE.match(line)

        if match:
            return match.group("name"), int(match.group("checks")), int(match.group("failures"))

    return None


def collect_expected_tokens():
    """Every `expected=<token>` the scenarios print, with the checks that printed them.

    The harness's refusal and obligation assertions render the code they expect by name, so the union
    of these tokens is a direct statement of which ledger outcomes were actually exercised -- not of
    which ones the scenario names suggest.
    """
    tokens = {}

    for scenario in list_scenarios():
        returncode, stdout, _ = run_scenario(scenario)

        if returncode != 0:
            raise AssertionError("scenario %s exited %d while collecting coverage" % (scenario, returncode))

        for name, _verdict, detail in parse_checks(stdout):
            for token in EXPECTED_TOKEN.findall(detail):
                tokens.setdefault(token, []).append("%s/%s" % (scenario, name))

    return tokens


def _source(path):
    return path.read_text(encoding="utf-8")


class Phase5ReservedVisionProductionTest(unittest.TestCase):
    """The protocol, run against the production facility and the real wheel controller."""

    @classmethod
    def setUpClass(cls):
        build_harness()

    # --- the harness itself ---------------------------------------------------------------------

    def test_the_harness_includes_only_headers_it_can_resolve_on_the_host(self):
        """A firmware-only include would take these claims off the host and into a build."""
        source = _source(HARNESS_SOURCE)
        includes = set(re.findall(r'^#include\s+(?P<header>[<"][^>"]+[>"])', source, re.MULTILINE))

        self.assertEqual(
            includes,
            {"<cmath>", "<cstdint>", "<cstdio>", "<cinttypes>", "<string>",
             '"Phase5Rollout.h"', '"fw_wheel_controller.h"'},
            "the harness includes a header outside the pinned set: %s" % sorted(includes),
        )

        # And the two project headers it does include resolve to the files it is compiled against,
        # so "it included the arbiter" is a statement about the tree under test.
        for path in (ROLLOUT_HEADER, WHEEL_HEADER):
            self.assertTrue(path.is_file(), "%s is missing" % path)

    def test_the_harness_declares_exactly_the_required_scenarios(self):
        self.assertEqual(list_scenarios(), list(REQUIRED_SCENARIOS))

    def test_the_step_11_scenarios_are_all_present_and_all_claimed(self):
        """The plan's list and the harness's list have to cover each other."""
        declared = set(list_scenarios())

        for phrase, scenarios in SCENARIO_COVERAGE.items():
            for scenario in scenarios:
                self.assertIn(scenario, declared,
                              "%r is discharged by %s, which the harness does not declare"
                              % (phrase, scenario))

        claimed = {scenario for scenarios in SCENARIO_COVERAGE.values() for scenario in scenarios}
        unclaimed = sorted(declared - claimed)

        self.assertEqual(unclaimed, [],
                         "these scenarios cover nothing the plan asked for: %s" % unclaimed)

    def test_a_scenario_name_that_does_not_exist_is_refused(self):
        """Otherwise a renamed scenario would make this suite pass by running nothing."""
        binary, _ = build_harness()
        returncode, stdout, stderr = _run([str(binary), "no_such_scenario_exists"])

        self.assertEqual(returncode, 2, "an unknown scenario exited %d" % returncode)
        self.assertIn("unknown scenario", stderr)
        self.assertEqual(parse_summary(stdout), None,
                         "an unknown scenario still reported a summary:\n%s" % stdout)

    def test_the_binary_links_the_production_sources(self):
        """The differential's baseline is a legitimate input elsewhere; it is not one here."""
        _, record = build_harness()

        for source in (str(HARNESS_SOURCE), str(ROLLOUT_SOURCE), str(WHEEL_SOURCE), str(GEO_SOURCE)):
            self.assertIn(source, record["sources"])

        for argument in record["argv"]:
            self.assertNotIn(str(BASELINE_DIR), argument,
                             "the build reads the pre-change tree at %s" % argument)

        self.assertIn(record["board_source"], ("generated", "stub"))

    # --- the scenarios ---------------------------------------------------------------------------

    def test_every_scenario_passes_in_a_fresh_process(self):
        for scenario in list_scenarios():
            with self.subTest(scenario=scenario):
                returncode, stdout, stderr = run_scenario(scenario)
                summary = parse_summary(stdout)

                self.assertIsNotNone(summary, "scenario %s printed no summary:\n%s%s"
                                     % (scenario, stdout, stderr))
                name, checks, failures = summary
                self.assertEqual(name, scenario)
                self.assertEqual(failures, 0, "scenario %s reported %d failed checks:\n%s"
                                 % (scenario, failures, stdout))
                self.assertEqual(returncode, 0, "scenario %s exited %d" % (scenario, returncode))
                self.assertEqual(
                    [check for check in parse_checks(stdout) if check[1] == "FAIL"], [],
                    "scenario %s printed a failed check:\n%s" % (scenario, stdout),
                )
                self.assertEqual(checks, len(parse_checks(stdout)),
                                 "scenario %s printed %d checks and summarised %d"
                                 % (scenario, len(parse_checks(stdout)), checks))

                violations = [line for line in stdout.splitlines() if line.startswith(VIOLATION_PREFIX)]
                self.assertEqual(violations, [],
                                 "scenario %s tripped its own ledger cross-check without failing:\n%s"
                                 % (scenario, "\n".join(violations)))

    def test_no_scenario_is_vacuous(self):
        """A scenario that returned early would print `failures=0` and prove nothing."""
        total = 0

        for scenario in list_scenarios():
            with self.subTest(scenario=scenario):
                _, stdout, _ = run_scenario(scenario)
                summary = parse_summary(stdout)
                self.assertIsNotNone(summary, "scenario %s printed no summary" % scenario)
                _, checks, _ = summary
                self.assertGreaterEqual(checks, MINIMUM_CHECKS_PER_SCENARIO,
                                        "scenario %s asserted only %d things" % (scenario, checks))
                total += checks

        self.assertGreaterEqual(total, MINIMUM_TOTAL_CHECKS,
                                "the whole battery asserted only %d things" % total)

    def test_every_reachable_ledger_refusal_is_exercised(self):
        """Each refusal the ledger can return is asserted to have been seen, by name."""
        tokens = collect_expected_tokens()

        for token in REQUIRED_REFUSAL_TOKENS:
            self.assertIn(token, tokens,
                          "no scenario asserted the %r refusal; it is reachable and untested" % token)

    def test_every_obligation_state_is_exercised(self):
        tokens = collect_expected_tokens()
        observed = set(tokens)

        for token in REQUIRED_OBLIGATION_TOKENS:
            self.assertIn(token, observed,
                          "no scenario asserted the %r obligation state" % token)

    def test_the_obligation_none_state_is_asserted_by_a_fresh_ledger(self):
        """`none` has no token to print, so it is asserted as the numeric zero a restart reads."""
        _, stdout, _ = run_scenario("restart_inherits_nothing")

        self.assertIn("CHECK a_restart_has_no_obligation PASS expected=0 actual=0", stdout)

    def test_the_capacity_latch_is_present_but_unreachable_from_a_single_obligation(self):
        """The one refusal no scenario can produce, and why.

        `capacity` comes from two places: a token counter that wrapped, which nothing outside the
        facility can drive, and a full proof-record table in `retireConsumer`. The table is the one
        that looks reachable and is not: a record is written only for the instance that owns the
        *open* obligation, the registry never reuses an instance number, and both closure routes
        consume the matching record -- so with a single obligation open at a time there is at most one
        record outstanding and the bound cannot be reached. It is defence in depth, and it is asserted
        here as present rather than faked in a scenario.
        """
        source = _source(ROLLOUT_SOURCE)

        self.assertIn("REGISTRY_REFUSED_CAPACITY", source)
        self.assertIn("_state.next_token == UINT64_MAX", source)
        self.assertIn("retired_count >= kMaxRetiredRecords", source)

        # The bound is real and named, so the guard it protects is not a placeholder.
        header = _source(ROLLOUT_HEADER)
        self.assertIn("kMaxRetiredRecords", header)

        # And the capacity the table holds is reclaimed, so a long flight cannot accumulate records
        # towards a bound whose reachability this test denies.
        _, stdout, _ = run_scenario("rebuild_that_never_owned_is_grantable")
        self.assertIn("the_proof_capacity_is_reclaimed", stdout)

    def test_the_scenarios_are_deterministic(self):
        """A scenario that varied between two runs would make every cross-scenario claim unsound."""
        for scenario in list_scenarios():
            with self.subTest(scenario=scenario):
                first_code, first, _ = run_scenario(scenario)
                second_code, second, _ = run_scenario(scenario)

                self.assertEqual(first_code, second_code)
                self.assertEqual(first, second,
                                 "scenario %s ran differently twice" % scenario)

    # --- the production wiring, which cannot be linked on the host -------------------------------

    def test_the_manager_reserves_and_closes_through_the_facility(self):
        """The manager's four ledger duties, read out of the source that performs them."""
        source = _source(MANAGER_SOURCE)
        update = _function_body(source, "FixedWingModeManager::update_phase5_rollout(")
        ledger = _function_body(source, "FixedWingModeManager::settle_phase5_wheel_ledger(")
        alarms = _function_body(source, "FixedWingModeManager::raise_phase5_rollout_alarms(")
        status = _function_body(source, "FixedWingModeManager::publish_phase5_rollout_status(")

        # The process identity is settled and the ledger handed to the arbiter on the one path that
        # builds the inputs, so the arbiter cannot be evaluating against an unsettled facility.
        self.assertIn("phase5WheelConsumerRegistry().settleProcessIdentity(", update)
        self.assertIn("inputs.phase5_registry = &", update)

        # The closure routes. A receipt is read from the topic, and it is only offered to the ledger
        # if the registration did not move while it was being read.
        self.assertIn("registry.recordReceipt(receipt, now, refusal)", ledger)
        self.assertIn("registrationUnchanged(before, after)", ledger)
        self.assertIn("registry.rebuildProofHeld()", ledger)
        self.assertIn("registry.offerRebuildProof(now, refusal)", ledger)

        # The receipt is assembled from the frame's fields and not from anything the manager
        # believes, and the topic is read between the two snapshots rather than before them.
        before = ledger.index("const RegistrationSnapshot before = registry.snapshot();")
        fill = ledger.index("receipt.owner_token = frame.wheel_consumer_owner_token;")
        after = ledger.index("const RegistrationSnapshot after = registry.snapshot();")
        close = ledger.index("registry.recordReceipt(receipt, now, refusal)")
        self.assertLess(before, fill)
        self.assertLess(fill, after)
        self.assertLess(after, close)

        # A frame that claims no purpose, carries no result or names no token is not a receipt. This
        # is what keeps the Phase 3 baseline, the disabled build and every idle cycle out of the path.
        self.assertIn("frame.wheel_consumer_purpose == landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_PHASE5_CLEANUP", ledger)
        self.assertIn("frame.wheel_consumer_result != landing_gear_wheel_s::WHEEL_CONSUMER_RESULT_NONE", ledger)
        self.assertIn("frame.wheel_consumer_owner_token != 0", ledger)

        # A fault is raised to the operator, not only recorded on the topic: the status topic is
        # ULog-only, and an alarm nobody can see is not an alarm.
        self.assertIn("events::send(", alarms)
        self.assertIn("events::Log::Emergency", alarms)
        self.assertIn("PX4_ERR(", alarms)
        self.assertIn("registry_fault", alarms)

        # The status carries the ledger's own view of itself -- the process, the instance, the rebuild
        # sequence -- which is how a reader learns the current instance without being told it.
        self.assertIn("registry.processId()", status)
        self.assertIn("registry.consumerInstance()", status)
        self.assertIn("registry.rebuildSequence()", status)

    def test_the_manager_never_takes_an_instance_from_a_receipt(self):
        """The ledger decides identity; a receipt only has to agree with what the ledger wrote.

        `recordReceipt` compares the instance a report names against the binding the ledger wrote when
        it allocated -- not against the current instance, which is a value the report could not
        establish. The routes that *do* read the live instance are the ones that have to: a receipt
        cannot close an obligation whose consumer has been replaced, so the two live-object routes
        require the binding's instance to still be the current one before they act at all.
        """
        source = _source(ROLLOUT_SOURCE)
        record = _function_body(source, "Phase5WheelConsumerRegistry::recordReceipt(")

        self.assertIn("receipt.consumer_instance != _state.binding.consumer_instance", record)
        self.assertIn("_state.rebuild_sequence != _state.binding_rebuild_seq", record)
        self.assertNotIn("_state.current_instance", record,
                         "the receipt route reads the live instance instead of the recorded binding")

        # The complete clear requires the live object: the binding's instance must still be the one
        # the facility has, so a rebuilt consumer cannot discharge the old obligation with a receipt.
        cleanup = _function_body(source, "Phase5WheelConsumerRegistry::completeCleanup(")
        self.assertIn("_state.binding.consumer_instance != _state.current_instance", cleanup)

        # The rebuild proof binds both ends: the instance the obligation was reserved for, against the
        # recorded binding, and the instance that is live now, against the ledger's own current one.
        rebuild = _function_body(source, "Phase5WheelConsumerRegistry::offerRebuildProof(")
        self.assertIn("_state.rebuild_proof.old_instance != _state.binding.consumer_instance", rebuild)
        self.assertIn("_state.rebuild_proof.new_instance != _state.current_instance", rebuild)
        self.assertIn("_state.registration != CONSUMER_GRANTABLE", rebuild)

        # And the closure keeps the binding rather than re-binding it to the new instance: the token
        # that was reserved names the consumer that held the heading, and it stays that way.
        self.assertNotIn("_state.binding.owner_token =", rebuild)
        self.assertNotIn("_state.binding.consumer_instance =", rebuild)
        self.assertIn("_state.obligation = OBLIGATION_CLOSED_BY_REBUILD;", rebuild)

    def test_the_consumer_reports_from_the_facilitys_own_records(self):
        """Every field of the report is the ledger's answer to "who am I", not the consumer's."""
        source = _source(CONSUMER_SOURCE)
        run = _function_body(source, "FixedwingAttitudeControl::run_phase5_wheel_consumer(")
        settle = _function_body(source, "FixedwingAttitudeControl::settle_phase5_registration(")
        cleared = _function_body(source, "FixedwingAttitudeControl::clear_phase5_owned_wheel(")

        # The report is cleared first, so a cycle that reports nothing cannot be read as a receipt for
        # the cycle before it.
        clear = run.index("_phase5_report_purpose = landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_LEGACY;")
        clear_result = run.index("_phase5_report_result = landing_gear_wheel_s::WHEEL_CONSUMER_RESULT_NONE;")
        copy_status = run.index("_phase5_rollout_status_sub.copy(&status)")
        self.assertLess(clear, copy_status)
        self.assertLess(clear_result, copy_status)

        # A frame that names no Phase 5 purpose, or no token, is the baseline: nothing is matched and
        # nothing is cleared.
        self.assertIn("status.frame_purpose == phase5_rollout_status_s::FRAME_PURPOSE_LEGACY", run)
        self.assertIn("status.ownership_token == 0", run)

        # A stale status is refused before the clear, because the clear is a write.
        staleness = run.index("hrt_elapsed_time(&status.timestamp) >= runwaytakeoff::Phase5Rollout::kRunwayControlFreshnessUs")
        consume = run.index("consumeVision(status.ownership_token, now)")
        self.assertLess(staleness, consume)

        # The identity on the frame comes from the facility, and the vision report carries no result,
        # so it cannot be read as a receipt.
        self.assertIn("_phase5_report_process_id = _phase5_registry->processId();", run)
        self.assertIn("_phase5_report_instance = _phase5_registry->consumerInstance();", run)
        self.assertIn("_phase5_report_result = landing_gear_wheel_s::WHEEL_CONSUMER_RESULT_NONE;", run)

        # The complete clear: the cached heading, and the three controller fields behind it, and both
        # only for an obligation this object actually held under this token. One definition, called from
        # every route that releases the wheel.
        self.assertIn("_steering_wheel_yaw_setpoint = NAN;", cleared)
        self.assertIn("_wheel_ctrl.clear_phase5_owned_state();", cleared)
        self.assertIn("_phase5_had_ownership = false;", cleared)
        self.assertIn("_phase5_owned_token = 0;", cleared)
        self.assertIn("_phase5_lease_deadline_us = 0;", cleared)
        self.assertIn("_phase5_had_ownership && status.ownership_token == _phase5_owned_token", run)

        # The receipt is the facility's to build, and an empty one is not reported: an obligation
        # nothing can close stays open for the route that can.
        self.assertIn("_phase5_registry->completeCleanup(status.ownership_token,", run)
        self.assertIn("if (receipt.owner_token == 0)", run)

        # The consumer's own identity is taken by the first cycle it runs, before anything can be
        # reserved against it, and the grant is asked for from the same place. Not from the constructor:
        # a grant taken there is handed to an object whose callback registration may still fail, which
        # is an object that never runs a cycle -- see `test_the_registration_is_taken_by_the_first_cycle`.
        first_cycle = _function_body(source, "void FixedwingAttitudeControl::Run()")
        self.assertIn("settle_phase5_registration();", first_cycle)
        self.assertIn("_phase5_registry->beginConsumer(now);", settle)

        # And the residue it may be carrying is cleared before it says it is grantable -- but only when
        # the facility's own record says there is residue to clear.
        self.assertIn("if (_phase5_registry->residueMarked()) {", settle)
        self.assertIn("clear_phase5_owned_wheel();", settle)
        marker_index = settle.index("_phase5_registry->residueMarked()")
        clear_index = settle.index("clear_phase5_owned_wheel();")
        init_index = settle.index("_phase5_registry->consumerInitialised(")
        self.assertLess(marker_index, clear_index,
                        "the residue was cleared before the facility was asked whether there was any")
        self.assertLess(clear_index, init_index,
                        "the consumer registered as grantable before clearing its residue")

    def test_the_status_names_the_frame_it_describes(self):
        """F1's premise: a non-LEGACY purpose is written only for a frame the arbiter put on the topic.

        The consumer pairs the status with the control frame by publication stamp. That is only a frame
        identity because the manager writes both in one cycle with one `now`, and because the purpose and
        the token are gated on the same fact the wheel fields are -- the arbiter owning the content of
        the frame that reached the topic. If either half were missing the stamp would match a frame the
        status was not written about, and the whole pairing would be a coincidence.
        """
        manager = _source(MANAGER_SOURCE)

        wheel = manager.index("publish_phase5_rollout_wheel_control(now);")
        status = manager.index("publish_phase5_rollout_status(now, phase5_rollout_wheel_publisher());")
        self.assertLess(wheel, status, "the status is published before the frame it describes")

        self.assertIn("fw_runway_control.timestamp = now;", _function_body(
            manager, "FixedWingModeManager::publish_phase5_rollout_wheel_control("))
        publish_status = _function_body(manager, "FixedWingModeManager::publish_phase5_rollout_status(")
        self.assertIn("status.timestamp = now;", publish_status)

        # The purpose and the token are written only on a cycle the arbiter owns the frame's content.
        owns = publish_status.index("if (arbiter_owns_wheel) {")
        purpose = publish_status.index("status.frame_purpose = _phase5_rollout_verdict.frame_purpose;")
        token = publish_status.index("status.ownership_token = _phase5_rollout_verdict.ownership_token;")
        self.assertLess(owns, purpose)
        self.assertLess(owns, token)
        self.assertIn("const bool arbiter_owns_wheel = Phase5Rollout::arbiterOwnsWheelContent(", publish_status)

        # And every wheel frame this module publishes carries that cycle's `now`, whichever controller
        # wrote it -- so a frame published by a stock landing controller carrying the arbitration's
        # fields is identified by the same stamp as the arbiter's own.
        stamps = re.findall(r"^[ \t]*(\w*runway_control)\.timestamp = ([^;]+);", manager, re.MULTILINE)
        self.assertGreaterEqual(len(stamps), 5, "the wheel topic's publish sites moved: %s" % stamps)
        self.assertEqual({value for _, value in stamps}, {"now"},
                         "a wheel frame is stamped with something other than the cycle's now: %s" % stamps)

    def test_the_consumption_is_bound_to_the_frame_it_actuates(self):
        """F1: the arbitration's identity and purpose are matched against the frame the cycle steers.

        A purpose and a token say what the arbitration decided. On their own they say nothing about
        which frame reached this controller, so a status from an earlier cycle, a frame another
        controller published, or a reservation whose consumer has gone all read the same way. The frame
        is therefore handed to the cycle rather than copied again inside it, the pairing is computed
        before the ledger is asked anything, and a frame that cannot be paired releases the wheel
        instead of being steered.
        """
        source = _source(CONSUMER_SOURCE)
        cycle = _function_body(source, "void FixedwingAttitudeControl::Run()")
        run = _function_body(source, "FixedwingAttitudeControl::run_phase5_wheel_consumer(")
        header = _source(CONSUMER_HEADER)

        # One copy of the frame, and it is the caller's: the object the branches below actuate.
        self.assertIn(
            "void FixedwingAttitudeControl::run_phase5_wheel_consumer(const fixed_wing_runway_control_s &runway_control)",
            source)
        self.assertNotIn("_fixed_wing_runway_control_sub.copy(", run)
        self.assertIn("run_phase5_wheel_consumer(runway_control);", cycle)

        # The pairing is the stamp, and it is established before the ledger is asked to consume.
        bound = run.index("const bool frame_bound = (runway_control.timestamp == status.timestamp);")
        consume = run.index("consumeVision(status.ownership_token, now)")
        self.assertLess(bound, consume, "the ledger was asked to consume before the frame was identified")
        self.assertIn("if (frame_bound", run)
        guarded = run.index("if (frame_bound")
        self.assertLess(guarded, consume,
                        "the consumption is not guarded by the frame identity")

        # A frame that cannot be paired, or whose consumption the ledger refuses, is a refusal of the
        # wheel: the release runs before the cycle returns, so the cached heading cannot be actuated.
        refused = run.index("_phase5_frame_refused = true;")
        release = run.index("release_phase5_wheel();", refused)
        returns = run.index("return;", release)
        self.assertLess(refused, release)
        self.assertLess(release, returns)

        # And the wheel block reads it, in the one new arm of a chain whose other three are Phase 3's.
        arm = cycle.index("if (_phase5_frame_refused) {")
        hold = cycle.index("_steering_wheel_yaw_setpoint = euler_angles.psi();", arm)
        latch = cycle.index("_steering_wheel_yaw_setpoint = runway_control.wheel_steering_heading_rad;", arm)
        self.assertLess(arm, hold)
        self.assertLess(hold, latch, "a refused frame is latched before it is refused")

        # Phase 3's own arms are untouched and still reachable: the neutral reset, the heading latch and
        # the manual fallback.
        self.assertEqual(cycle.count("_wheel_ctrl.reset_integrator();"), 3,
                         "the three Phase 3 integrator resets no longer make it into the cycle")
        self.assertIn("if (runway_control_recent && runway_control.wheel_steering_neutral) {", cycle)
        self.assertIn("wheel_u = _manual_control_setpoint.yaw;", cycle)
        self.assertIn("_phase5_frame_refused{false}", header)

    def test_the_lease_outlives_a_manager_that_stops_publishing(self):
        """F2: the heading comes out of the wheel on this object's own schedule, not the manager's.

        The manager is free to be late, to stop, or to have its cleanup frame dropped. The consumer's
        three early returns -- no status at all, a status too old to act on, and one that names no
        Phase 5 purpose -- are exactly the cycles on which nothing is covering the heading, so the
        deadline is checked before any of them and the release carries its own receipt.
        """
        source = _source(CONSUMER_SOURCE)
        run = _function_body(source, "FixedwingAttitudeControl::run_phase5_wheel_consumer(")
        release = _function_body(source, "FixedwingAttitudeControl::release_phase5_wheel(")
        cleared = _function_body(source, "FixedwingAttitudeControl::clear_phase5_owned_wheel(")
        cycle = _function_body(source, "void FixedwingAttitudeControl::Run()")

        # Set on the granted frame and nowhere else, with the same bound this module already uses to
        # call a status stale.
        self.assertEqual(run.count("_phase5_lease_deadline_us = "), 1,
                         "the lease is refreshed somewhere other than the granted frame")
        self.assertIn("_phase5_lease_deadline_us = now + runwaytakeoff::Phase5Rollout::kRunwayControlFreshnessUs;", run)
        self.assertIn("_phase5_lease_deadline_us = 0;", cleared)

        # Checked before every early return the cycle has, and before the refresh it guards: a lease
        # that were renewed ahead of the check could never lapse.
        lease = run.index("if (_phase5_had_ownership && _phase5_lease_deadline_us != 0 && hrt_absolute_time() >= _phase5_lease_deadline_us) {")
        self.assertLess(lease, run.index("_phase5_lease_deadline_us = now + "),
                        "the lease is refreshed before it is checked")

        # The only check that comes first is the detached-facility one, and it is not a path that can
        # keep a heading: with no facility attached no lease was ever taken to lapse.
        self.assertLess(run.index("if (_phase5_registry == nullptr) {"), lease)
        self.assertEqual(run.count("_phase5_lease_deadline_us = now + "), 1,
                         "the lease is refreshed after the check that is meant to come first")

        for later in ("_phase5_rollout_status_sub.copy(&status)",
                      "status.frame_purpose == phase5_rollout_status_s::FRAME_PURPOSE_LEGACY",
                      "hrt_elapsed_time(&status.timestamp) >= runwaytakeoff::Phase5Rollout::kRunwayControlFreshnessUs",
                      "const bool frame_bound"):
            self.assertLess(lease, run.index(later),
                            "the lease was not checked before %r, so that path can keep the heading" % later)

        # The release is this object's own, under the token it actually held, and it closes the ledger
        # with the result that is true of it -- the clear is the act being reported.
        self.assertIn("if (!_phase5_had_ownership) {", release)
        guard = release.index("if (!_phase5_had_ownership) {")
        self.assertLess(guard, release.index("clear_phase5_owned_wheel();"))
        self.assertIn("const uint64_t token = _phase5_owned_token;", release)
        self.assertLess(release.index("const uint64_t token = _phase5_owned_token;"),
                        release.index("clear_phase5_owned_wheel();"),
                        "the token the receipt is asked under was read after it was cleared")
        self.assertIn("_phase5_registry->completeCleanup(token, runwaytakeoff::CLEANUP_COMPLETED)", release)
        self.assertIn("_phase5_report_purpose = landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_PHASE5_CLEANUP;", release)
        self.assertIn("_phase5_report_result = landing_gear_wheel_s::WHEEL_CONSUMER_RESULT_COMPLETED;", release)
        self.assertIn("if (receipt.owner_token == 0) {", release)

        # The receipt is published on the frame of the same cycle as the clear it attests: the cycle
        # runs before the report is written, and the report before the publish.
        self.assertLess(cycle.index("run_phase5_wheel_consumer(runway_control);"),
                        cycle.index("_landing_gear_wheel.wheel_consumer_purpose = _phase5_report_purpose;"))
        self.assertLess(cycle.index("_landing_gear_wheel.wheel_consumer_result = _phase5_report_result;"),
                        cycle.index("_landing_gear_wheel_pub.publish(_landing_gear_wheel);"))

    def test_the_registration_is_taken_by_the_first_cycle_and_not_before(self):
        """F4: nothing is written to the ledger until the object is known to be running.

        A grant taken from the constructor is handed to an object whose callback registration may still
        fail -- an object that never runs a cycle, which is precisely the consumer a heading could be
        reserved into and never acted on. `init()` has the mirror-image problem: it returns before the
        object is running. The first `Run()` is the earliest point that is neither, and the residue
        clear is gated on the facility's own record rather than on this object's belief about itself.
        """
        source = _source(CONSUMER_SOURCE)
        ctor = _function_body(source, "FixedwingAttitudeControl::FixedwingAttitudeControl(")
        init = _function_body(source, "FixedwingAttitudeControl::init()")
        dtor = _function_body(source, "FixedwingAttitudeControl::~FixedwingAttitudeControl(")
        settle = _function_body(source, "FixedwingAttitudeControl::settle_phase5_registration(")
        cycle = _function_body(source, "void FixedwingAttitudeControl::Run()")

        # No ledger write, and no clear, before the object is running.
        for forbidden in ("beginConsumer(", "consumerInitialised(", "retireConsumer(",
                          "clear_phase5_owned_wheel()", "settle_phase5_registration()"):
            self.assertNotIn(forbidden, ctor,
                             "the constructor writes the ledger before the object runs: %s" % forbidden)
            self.assertNotIn(forbidden, init,
                             "init() writes the ledger before the object runs: %s" % forbidden)

        # The first cycle takes the instance, asks whether there is residue, clears it if there is, and
        # asks for the grant -- in that order.
        begin = settle.index("_phase5_registry->beginConsumer(now);")
        marker = settle.index("if (_phase5_registry->residueMarked()) {")
        clear = settle.index("clear_phase5_owned_wheel();")
        grant = settle.index("_phase5_registry->consumerInitialised(now)")
        self.assertLess(begin, marker)
        self.assertLess(marker, clear, "the residue was cleared without the facility's record saying so")
        self.assertLess(clear, grant, "the grant was asked for before the residue was cleared")
        self.assertIn("settle_phase5_registration();", cycle)

        # The retirement happens on the exit path of a cycle, on the same thread that has been writing
        # the ledger; the destructor is the backstop for a deletion on any other thread and does nothing
        # on the ordinary path.
        retire = cycle.index("_phase5_registry->retireConsumer(hrt_absolute_time());")
        self.assertLess(cycle.index("if (should_exit()) {"), retire)
        self.assertLess(retire, cycle.index("exit_and_cleanup(desc);"))
        self.assertIn("_phase5_registration_settled && !_phase5_retired", dtor)

    def test_the_ledger_has_one_writer_by_confinement_and_says_so_when_it_does_not(self):
        """F5: the writers are excluded by confinement, and the ledger detects the day that stops being true.

        A counter tells a reader it read something torn; it does not stop two writers from being inside
        the ledger at once, and it says nothing about the ordinary fields they both touch. What excludes
        them is that every path reaching the facility runs on one work queue -- including the consumer's
        registration lifecycle, which is why that moved into `Run()` -- and `openSnapshot` latches a
        refusal if it ever finds a writer already inside. The mechanism is asserted here as far as it can
        be without executing two threads, which is the configuration production must not have.
        """
        source = _source(ROLLOUT_SOURCE)
        header = _source(ROLLOUT_HEADER)
        manager = _source(MANAGER_SOURCE)
        consumer = _source(CONSUMER_SOURCE)

        # Both writers are items on the same work queue...
        self.assertIn("px4::wq_configurations::nav_and_controllers", manager)
        self.assertIn("ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)", consumer)

        # ... and the consumer's lifecycle runs inside that queue's item, not on the thread that builds
        # the object.
        cycle = _function_body(consumer, "void FixedwingAttitudeControl::Run()")
        ctor = _function_body(consumer, "FixedwingAttitudeControl::FixedwingAttitudeControl(")
        self.assertIn("settle_phase5_registration();", cycle)
        self.assertNotIn("beginConsumer(", ctor)
        begin = cycle.index("settle_phase5_registration();")
        self.assertLess(cycle.index("if (should_exit()) {"), begin)

        # Every mutating entry point brackets itself exactly once, and nothing else does: that is what
        # makes the detector able to see two writers, and it is why it cannot see them where there are
        # none.
        mutators = ("settleProcessIdentity", "reserveVision", "markOwed", "recordReceipt",
                    "offerRebuildProof", "latchFault", "beginConsumer", "consumerInitialised",
                    "retireConsumer", "consumeVision")

        for name in mutators:
            body = _function_body(source, "Phase5WheelConsumerRegistry::%s(" % name)
            self.assertEqual(body.count("openSnapshot();"), 1,
                             "%s does not bracket the ledger exactly once" % name)
            self.assertLess(body.index("openSnapshot();"), body.index("closeSnapshot();"))

        self.assertEqual(source.count("openSnapshot();"), len(mutators),
                         "the ledger is bracketed somewhere other than one call per mutating entry point")
        self.assertNotIn("openSnapshot();",
                         _function_body(source, "Phase5WheelConsumerRegistry::completeCleanup("),
                         "the read-only closure path takes a writer's bracket")

        # The detector itself: an odd counter found on entry is a second writer, and the ledger stops
        # granting rather than carrying on over a state nobody wrote as one.
        opened = _function_body(source, "void Phase5WheelConsumerRegistry::openSnapshot()")
        self.assertIn("previous & 1u", opened)
        self.assertIn("latchFaultLocked(REGISTRY_REFUSED_OVERLAP);", opened)
        self.assertIn("REGISTRY_REFUSED_OVERLAP = 13,", header)
        self.assertIn('case REGISTRY_REFUSED_OVERLAP: return "overlap";', source)

        # And the reasoning is written where the next reader will need it, because the confinement is
        # the whole of the mechanism and a header that did not say so would invite a lock instead.
        self.assertIn("wq:nav_and_controllers", header)

    def test_an_owed_obligation_cannot_be_revived_by_vision(self):
        """F3: a heading the ledger has demanded back cannot be re-reserved by the same arbitration.

        The registry's own closure rules, asserted where they are enforced rather than where they are
        assumed: re-affirming is limited to the two states a heading can still be actuating in, and a
        consumption of an owed token is refused. Both are the difference between a token that carries a
        heading and a token that has been told to give one back.
        """
        source = _source(ROLLOUT_SOURCE)
        reserve = _function_body(source, "Phase5WheelConsumerRegistry::reserveVision(")
        consume = _function_body(source, "Phase5WheelConsumerRegistry::consumeVision(")

        # Re-affirming an existing reservation names the two actuating states and nothing else.
        reaffirm = reserve.index("OBLIGATION_POSSIBLY_OWNED || _state.obligation == OBLIGATION_ACTIVE")
        self.assertNotIn("OBLIGATION_OWED",
                         reserve[:reserve.index("} else if (obligationIsOpen()) {")],
                         "an owed obligation is re-affirmed as if it were still actuating")
        self.assertLess(reaffirm, reserve.index("} else if (obligationIsOpen()) {"))
        self.assertIn("result = refuse(REGISTRY_REFUSED_OBLIGATION_OPEN);", reserve)

        # And an owed token cannot be consumed: the checks that would otherwise pass are exactly the
        # ones an owed token passes, so the refusal has to be its own arm.
        owed = consume.index("_state.obligation == OBLIGATION_OWED")
        self.assertIn("result = refuse(REGISTRY_REFUSED_OBLIGATION_OPEN);", consume[owed:])
        self.assertLess(consume.index("_state.binding.owner_token == 0"), owed)
        self.assertLess(owed, consume.index("_state.obligation = OBLIGATION_ACTIVE;"),
                        "an owed obligation can still be graduated back to active")

        # The arbiter's own release waits for the ledger, too: a stale heartbeat proves the cached
        # heading is gone from the controller, not that the obligation is closed, and releasing the hold
        # on it would leave the obligation with nothing carrying it.
        advance = _function_body(source, "Phase5Rollout::advanceResetAcks(")
        self.assertIn("const bool ledger_still_owes =", advance)
        self.assertIn("obligation == OBLIGATION_OWED", advance)
        self.assertLess(advance.index("const bool ledger_still_owes ="),
                        advance.index("state.neutral_owed = false;"),
                        "the hold is released before the ledger is asked whether it still owes")

    def test_each_clear_write_is_the_only_thing_standing_under_its_check(self):
        """Three builds, three deletions, three failures -- and the matching one in each.

        A check that a scenario would have passed anyway is not a check. Two of the three complete-clear
        checks read the clear back through calls that return a different field than the one they are
        named after, so the only way to know each write is load-bearing is to delete it and watch the
        check that names it stop passing. The mutant has to *compile* -- a control that failed to build
        would prove nothing -- and the scenario has to run to its summary, so a failure is a failing
        assertion rather than a crash.
        """
        unmutated = dict((name, verdict) for name, verdict, _ in parse_checks(
            run_scenario(CLEAR_SCENARIO)[1]
        ))

        for write, expected_check in CLEAR_WRITES:
            with self.subTest(write=write):
                self.assertIn(
                    expected_check, unmutated,
                    "the check %r does not exist in %s, so this control names nothing"
                    % (expected_check, CLEAR_SCENARIO),
                )
                self.assertEqual(
                    unmutated[expected_check], "PASS",
                    "the check %r already fails before its write is removed" % expected_check,
                )

                binary = build_mutant_harness(write)
                returncode, stdout, stderr = _run([str(binary), CLEAR_SCENARIO])

                # The mutant is *supposed* to exit non-zero -- a scenario with a failing check does --
                # so the failure that would make this control meaningless is a crash, which shows up as
                # a scenario that never reached its summary line.
                self.assertIn(
                    "SCENARIO_BEGIN %s" % CLEAR_SCENARIO, stdout,
                    "the mutant for %r never started the scenario: exit %d\n%s\n%s"
                    % (write, returncode, stdout[-2000:], stderr[-2000:]),
                )

                summary = parse_summary(stdout)
                self.assertIsNotNone(
                    summary,
                    "the mutant for %r exited %d without reaching its summary line, so it crashed "
                    "rather than reporting a failing check:\n%s\n%s"
                    % (write, returncode, stdout[-2000:], stderr[-2000:]),
                )
                _name, checks, failures = summary
                self.assertGreaterEqual(
                    failures, 1,
                    "removing %r from the clear changed nothing, so the check that names it does not "
                    "measure it" % write,
                )

                verdicts = dict((name, verdict) for name, verdict, _ in parse_checks(stdout))
                self.assertEqual(
                    verdicts.get(expected_check), "FAIL",
                    "removing %r left %r passing, so that check is not standing on this write: %s"
                    % (write, expected_check, sorted(n for n, v in verdicts.items() if v == "FAIL")),
                )

                # And the mutant is the same battery: the deletion must not have changed which checks
                # the scenario declares, or the failure above could be a scenario that stopped early.
                self.assertEqual(
                    sorted(verdicts), sorted(unmutated),
                    "the mutant for %r ran a different set of checks than the unmutated build" % write,
                )

    def test_the_complete_clear_is_one_definition_with_one_caller(self):
        """R3: the fields are private, so the clear is a named method, not a field write elsewhere.

        `reset_integrator()` clears one field and is Phase 3's; `control_bodyrate()` returns the old
        output on a non-finite input and is Phase 3's. The Phase 5 clear is a third thing that has to
        reach all three fields, and the shape that makes it auditable is one inline definition, reached
        from one place in the consumer -- which is now the consumer's own single definition of the
        complete clear, so that every route that releases the wheel releases all of it.
        """
        header = _source(WHEEL_HEADER)
        source = _source(WHEEL_SOURCE)

        body = _function_body(header, "void clear_phase5_owned_state()")
        self.assertIn("_last_output = 0.f;", body)
        self.assertIn("_integrator = 0.f;", body)
        self.assertIn("_body_rate_setpoint = 0.f;", body)

        # And the declarations are the pre-change ones: no initialiser on any of the three, so the
        # clear is a defined write rather than a return to a declared starting value. Asserting this
        # next to the clear is the point -- the class does not declare these fields neutral, so the
        # only thing that makes a wheel neutral after a Phase 5 ownership is this method, and a
        # declaration that grew an initialiser again would be a second, uncoordinated answer to the
        # same question. Compared verbatim against the copy preserved at step 1 rather than described,
        # so "the same declarations" means the same bytes.
        baseline_header = _source(
            BASELINE_DIR / "PX4-Autopilot" / "src" / "modules" / "fw_att_control"
            / "fw_wheel_controller.h"
        )

        def declarations(text):
            return [line.strip() for line in text.splitlines()
                    if line.strip() in WHEEL_STATE_DECLARATIONS]

        self.assertEqual(
            declarations(header), list(WHEEL_STATE_DECLARATIONS),
            "the three state declarations are not the pre-change ones; each must carry no initialiser",
        )
        self.assertEqual(
            declarations(header), declarations(baseline_header),
            "the three state declarations differ from the copy preserved at step 1, so the plan's "
            "declaration revert is not in force",
        )

        # Phase 3's own reset is untouched: still one field, still the declaration it was, and still
        # the call the neutral, non-finite and expiry branches make. The clear above is a third thing
        # rather than a replacement, and the branches that were there are still the ones running.
        self.assertEqual(header.count("void reset_integrator() { _integrator = 0.f; }"), 1)
        self.assertEqual(_source(CONSUMER_SOURCE).count("_wheel_ctrl.reset_integrator();"), 3,
                         "the Phase 3 branches no longer make their three integrator resets")
        self.assertNotIn("reset_integrator", source)

        # One definition across the tree, and one caller: the consumer's Phase 5 path.
        definitions = []
        callers = []

        for path in PX4_DIR.joinpath("src").rglob("*"):
            if path.suffix not in (".h", ".hpp", ".cpp"):
                continue

            text = _source(path)

            if "clear_phase5_owned_state" not in text:
                continue

            for line in text.splitlines():
                if "void clear_phase5_owned_state()" in line:
                    definitions.append((path, line.strip()))
                elif "clear_phase5_owned_state();" in line:
                    callers.append((path, line.strip()))

        self.assertEqual([path for path, _ in definitions], [WHEEL_HEADER],
                         "the clear is defined in more than one place")
        self.assertEqual({path for path, _ in callers}, {CONSUMER_SOURCE},
                         "the clear is called from somewhere other than the consumer: %s" % callers)
        self.assertEqual(len(callers), 1,
                         "the consumer should reach the controller's clear from exactly one place -- the "
                         "one definition of the complete clear: %s" % callers)

        # The header's declaration of the consumer's own entry point, so the two files agree.
        self.assertIn("#include \"../fw_mode_manager/runway_takeoff/Phase5Rollout.h\"",
                      _source(CONSUMER_HEADER))

    def test_the_phase3_baseline_is_proved_elsewhere_by_execution(self):
        """This suite covers the Phase 5 protocol. It does not claim Phase 3 is unchanged.

        That claim belongs to the differential, which compiles a fixed battery against the preserved
        pre-change sources and against the tree under test and requires the two traces to be
        byte-identical. It is asserted here only so that the two halves cannot both be missing: this
        suite would still pass with the differential deleted, and the differential is what makes the
        "Phase 3 behaviour is preserved" statement an execution result rather than a reading.
        """
        baseline_runway = BASELINE_DIR / "PX4-Autopilot" / "src" / "modules" / "fw_mode_manager" / "runway_takeoff"

        for path in (TEST_DIR / "phase5_phase3_differential_test.py",
                     TEST_DIR / "phase5_phase3_differential_harness.cpp",
                     baseline_runway / "Phase5Rollout.cpp",
                     baseline_runway / "Phase5Rollout.h"):
            self.assertTrue(path.is_file(), "the differential's inputs are incomplete: %s missing" % path)

        # And the two trees are genuinely different, so a differential that compared one tree with
        # itself would be visible here as well.
        self.assertIn("Phase5WheelConsumerRegistry", _source(ROLLOUT_HEADER))
        self.assertNotIn("Phase5WheelConsumerRegistry", _source(baseline_runway / "Phase5Rollout.h"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
