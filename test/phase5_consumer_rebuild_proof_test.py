"""The consumer-rebuild closure, run on the host against the production facility.

The reserved-vision suite covers how a heading is reserved, attributed and consumed. This one covers
what happens to the obligation when the object that held the heading is destroyed: the wrong closures
that must be refused, the terminal state that is allowed to close it, and the states that must stay
shut when no truthful closure exists.

It compiles `phase5_consumer_rebuild_proof_harness.cpp` against the production `Phase5Rollout.cpp`
alone -- the facility is the whole subject here, so nothing else is linked -- and runs each scenario
in a fresh process, for the same reason the reserved-vision suite does: the facility is one per
process, so a process is the only honest model of a fresh flight.

What makes the run mean something:

  * **The wrong closures are refused on their own terms.** The old instance's receipt (stale, because
    a rebuild moved the object sequence), the new instance's own receipt (the facility will not even
    build one for a token the binding does not attribute to it), and a hand-assembled receipt naming
    the new instance (refused on its instance). Each is a different way to attribute a heading to the
    wrong object, and each is asserted separately because a single "refused" would not say which.

  * **The token is never re-bound.** Asserted at both moments it could happen: while the closed
    obligation still holds the ledger's slot, and after a new ownership has taken it.

  * **The unprovable states fault rather than sit open.** An instance that never retired and a second
    rebuild landing on an unconsumed proof are both asserted to keep the fault, to close nothing, and
    -- for the second -- to be caught by a branch that exists because this suite found the state it
    prevents (see `test_the_second_rebuild_gap_is_latched_rather_than_left_open`).

  * **A new owner is possible at the ledger and requires fresh evidence at the arbiter.** The ledger's
    side is asserted by execution here; the arbiter's side is asserted against its source, because the
    two together are what the plan means by "after closure, fresh evidence is still required".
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
ROLLOUT_SOURCE = RUNWAY_DIR / "Phase5Rollout.cpp"
ROLLOUT_HEADER = RUNWAY_DIR / "Phase5Rollout.h"

MANAGER_SOURCE = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.cpp"
CONSUMER_SOURCE = PX4_DIR / "src" / "modules" / "fw_att_control" / "FixedwingAttitudeControl.cpp"

HARNESS_SOURCE = TEST_DIR / "phase5_consumer_rebuild_proof_harness.cpp"

BASELINE_DIR = REPO_ROOT / "outputs" / "phase5_g005_implementation" / "baseline"

HEADER_LINE = re.compile(r"^PHASE5_CONSUMER_REBUILD_PROOF v1 scenarios=(?P<count>\d+)$")
LIST_LINE = re.compile(r"^SCENARIO (?P<name>\S+)$")
CHECK_LINE = re.compile(r"^CHECK (?P<name>\S+) (?P<verdict>PASS|FAIL)(?: (?P<detail>.*))?$")
SUMMARY_LINE = re.compile(r"^SUMMARY scenario=(?P<name>\S+) checks=(?P<checks>\d+) failures=(?P<failures>\d+)$")

# The scenarios this suite owns. Pinned so that deleting one is a failure rather than a smaller run.
REQUIRED_SCENARIOS = (
    "rebuild_chain_closes_every_round_by_proof",
    "rebuild_during_cleanup_hold_closes_by_proof",
    "new_instance_cannot_close_with_a_receipt",
    "the_closed_binding_is_never_rebound",
    "unretired_instance_latches_and_proves_nothing",
    "second_rebuild_before_the_proof_is_read",
    "rebuilds_without_ownership_stay_benign",
    "module_rebuild_does_not_reopen_a_latched_ledger",
)

# What each scenario is here to refuse or to prove, so that a scenario which stopped asserting its
# own subject is visible: the check names below have to appear in that scenario's output.
REQUIRED_CHECKS = {
    "rebuild_chain_closes_every_round_by_proof": (
        "round_3_takes_the_next_token",
        "the_teardown_record_was_reclaimed",
        "the_closure_is_by_rebuild",
        "three_rounds_allocated_three_tokens",
    ),
    "rebuild_during_cleanup_hold_closes_by_proof": (
        "the_heading_is_owed",
        "the_stale_receipt_is_refused_as_stale",
        "the_receipt_left_the_obligation_owed",
        "the_owed_heading_closed_by_rebuild",
    ),
    "new_instance_cannot_close_with_a_receipt": (
        "the_new_instance_gets_no_receipt_for_the_old_token",
        "the_relabelled_receipt_is_refused_as_stale",
        "the_obligation_is_untouched_by_both",
    ),
    "the_closed_binding_is_never_rebound": (
        "the_closed_binding_keeps_the_reserved_token",
        "the_closed_binding_keeps_the_old_instance",
        "the_old_token_is_no_longer_even_a_closed_token",
        "the_new_ownership_names_the_live_instance",
    ),
    "unretired_instance_latches_and_proves_nothing": (
        "the_object_over_an_unretired_one_is_not_grantable",
        "no_proof_was_saved",
        "a_new_owner_is_refused_after_the_fault",
        "the_obligation_cannot_be_closed",
    ),
    "second_rebuild_before_the_proof_is_read": (
        "the_second_rebuild_is_not_grantable",
        "the_second_rebuild_latched_the_fault",
        "the_proof_was_not_overwritten",
        "the_obligation_stays_shut",
    ),
    "rebuilds_without_ownership_stay_benign": (
        "a_benign_rebuild_writes_no_teardown_record",
        "a_benign_rebuild_saves_no_proof",
        "the_first_ownership_is_the_first_token",
    ),
    "module_rebuild_does_not_reopen_a_latched_ledger": (
        "the_process_identity_did_not_change",
        "the_module_rebuild_was_recorded",
        "the_fault_survived_the_module_rebuild",
        "a_zero_identity_changed_nothing",
    ),
}

# Floors against a truncated run. The eight scenarios print 152 checks between them; the smallest
# prints 8.
MINIMUM_CHECKS_PER_SCENARIO = 8
MINIMUM_TOTAL_CHECKS = 130

COMPILE_TIMEOUT_SECONDS = 300
RUN_TIMEOUT_SECONDS = 120

_BUILD = {}
_RESULTS = {}


def _strip_line_comments(source):
    return re.sub(r"//[^\n]*", "", source)


def _function_body(source, marker):
    """The brace-matched body of the function whose definition contains `marker`."""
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


def _source(path):
    return path.read_text(encoding="utf-8")


def _board_include_dir(work_dir):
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
    if _BUILD:
        return _BUILD["binary"], _BUILD["record"]

    for path in (ROLLOUT_SOURCE, ROLLOUT_HEADER, HARNESS_SOURCE):
        if not path.is_file():
            raise AssertionError("the source this suite links is missing at %s" % path)

    work_dir = tempfile.mkdtemp(prefix="phase5_consumer_rebuild_proof_")
    board_dir, board_source = _board_include_dir(work_dir)
    binary = Path(work_dir) / "consumer_rebuild_proof_harness"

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
        "-I", str(PX4_DIR / "src" / "modules" / "fw_mode_manager"),
        "-I", str(RUNWAY_DIR),
        "-o", str(binary),
        str(HARNESS_SOURCE),
        str(ROLLOUT_SOURCE),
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
            "the consumer-rebuild harness did not compile:\n%s"
            % result.stdout.decode("utf-8", "replace")
        )

    _BUILD["binary"] = binary
    _BUILD["record"] = {"argv": argv, "board_source": board_source}
    return binary, _BUILD["record"]


def _run(argv, timeout_seconds=RUN_TIMEOUT_SECONDS):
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


def list_scenarios():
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


def scenario_result(name):
    """Run one scenario once and keep the result, so a suite run does not rebuild the same output."""
    if name not in _RESULTS:
        binary, _ = build_harness()
        _RESULTS[name] = _run([str(binary), name])

    return _RESULTS[name]


def parse_checks(stdout):
    checks = []

    for line in stdout.splitlines():
        match = CHECK_LINE.match(line)

        if match:
            checks.append((match.group("name"), match.group("verdict")))

    return checks


def parse_summary(stdout):
    for line in stdout.splitlines():
        match = SUMMARY_LINE.match(line)

        if match:
            return match.group("name"), int(match.group("checks")), int(match.group("failures"))

    return None


class Phase5ConsumerRebuildProofTest(unittest.TestCase):
    """The rebuild closure, run against the production facility."""

    @classmethod
    def setUpClass(cls):
        build_harness()

    # --- the harness itself ---------------------------------------------------------------------

    def test_the_harness_includes_only_headers_it_can_resolve_on_the_host(self):
        source = _source(HARNESS_SOURCE)
        includes = set(re.findall(r'^#include\s+(?P<header>[<"][^>"]+[>"])', source, re.MULTILINE))

        self.assertEqual(
            includes,
            {"<cstdint>", "<cstdio>", "<cinttypes>", "<string>", '"Phase5Rollout.h"'},
            "the harness includes a header outside the pinned set: %s" % sorted(includes),
        )

    def test_the_harness_declares_exactly_the_required_scenarios(self):
        self.assertEqual(list_scenarios(), list(REQUIRED_SCENARIOS))

    def test_a_scenario_name_that_does_not_exist_is_refused(self):
        binary, _ = build_harness()
        returncode, stdout, stderr = _run([str(binary), "no_such_scenario_exists"])

        self.assertEqual(returncode, 2)
        self.assertIn("unknown scenario", stderr)
        self.assertEqual(parse_summary(stdout), None)

    def test_the_binary_links_the_production_facility(self):
        """This suite's subject is the facility, so the facility is what has to be linked."""
        _, record = build_harness()

        self.assertIn(str(HARNESS_SOURCE), record["argv"])
        self.assertIn(str(ROLLOUT_SOURCE), record["argv"])
        self.assertEqual(len(record["argv"]) - record["argv"].index(str(HARNESS_SOURCE)), 2,
                         "the harness should link exactly one translation unit beside itself")

        for argument in record["argv"]:
            self.assertNotIn(str(BASELINE_DIR), argument)

    # --- the scenarios ---------------------------------------------------------------------------

    def test_every_scenario_passes_in_a_fresh_process(self):
        for scenario in list_scenarios():
            with self.subTest(scenario=scenario):
                returncode, stdout, stderr = scenario_result(scenario)
                summary = parse_summary(stdout)

                self.assertIsNotNone(summary, "scenario %s printed no summary:\n%s%s"
                                     % (scenario, stdout, stderr))
                name, checks, failures = summary
                self.assertEqual(name, scenario)
                self.assertEqual(failures, 0, "scenario %s reported %d failures:\n%s"
                                 % (scenario, failures, stdout))
                self.assertEqual(returncode, 0, "scenario %s exited %d" % (scenario, returncode))
                self.assertEqual(checks, len(parse_checks(stdout)),
                                 "scenario %s printed %d checks and summarised %d"
                                 % (scenario, len(parse_checks(stdout)), checks))

    def test_each_scenario_asserts_the_thing_it_is_here_for(self):
        """A scenario that still passes after losing its own subject would look exactly like this."""
        for scenario, required in REQUIRED_CHECKS.items():
            _, stdout, _ = scenario_result(scenario)
            names = {name for name, _ in parse_checks(stdout)}

            for name in required:
                self.assertIn(name, names,
                              "scenario %s no longer asserts %r" % (scenario, name))

    def test_no_scenario_is_vacuous(self):
        total = 0

        for scenario in list_scenarios():
            with self.subTest(scenario=scenario):
                _, stdout, _ = scenario_result(scenario)
                summary = parse_summary(stdout)
                self.assertIsNotNone(summary, "scenario %s printed no summary" % scenario)
                _, checks, _ = summary
                self.assertGreaterEqual(checks, MINIMUM_CHECKS_PER_SCENARIO,
                                        "scenario %s asserted only %d things" % (scenario, checks))
                total += checks

        self.assertGreaterEqual(total, MINIMUM_TOTAL_CHECKS,
                                "the whole battery asserted only %d things" % total)

    def test_the_scenarios_are_deterministic(self):
        for scenario in list_scenarios():
            with self.subTest(scenario=scenario):
                binary, _ = build_harness()
                first_code, first, _ = _run([str(binary), scenario])
                second_code, second, _ = _run([str(binary), scenario])

                self.assertEqual(first_code, second_code)
                self.assertEqual(first, second, "scenario %s ran differently twice" % scenario)

    def test_a_closure_in_this_suite_is_always_the_proof_route(self):
        """Every closure asserted here is a proof's, never a receipt's.

        `CLOSED_ACK` is closed by a receipt and `CLOSED_BY_REBUILD` by a rebuild proof. A scenario that
        asserted only "closed" would pass with either route, and telling the two apart is the single
        thing this suite exists for -- so no scenario here is allowed to observe a receipt closure.
        """
        for scenario in list_scenarios():
            _, stdout, _ = scenario_result(scenario)

            for name, verdict in parse_checks(stdout):
                self.assertIn(verdict, ("PASS", "FAIL"))

            self.assertNotIn("actual=closed_ack", stdout,
                             "scenario %s observed a receipt closing the obligation" % scenario)

        # The chain names the route it closed by, and counts the receipts that did not close it.
        closer = scenario_result("rebuild_chain_closes_every_round_by_proof")[1]
        self.assertIn("expected=closed_by_rebuild actual=closed_by_rebuild", closer)
        self.assertIn("three_rounds_closed_without_a_receipt PASS expected=0 actual=0", closer)

        # The scenario that tries the receipt route has to show it failing, not show it never tried:
        # both receipts are refused and the heading is still the active owner's afterwards.
        receipt = scenario_result("new_instance_cannot_close_with_a_receipt")[1]
        self.assertIn("the_relabelled_receipt_is_refused_as_stale PASS expected=stale_instance "
                      "actual=stale_instance", receipt)
        self.assertIn("the_obligation_is_untouched_by_both PASS expected=active actual=active", receipt)

    # --- the production behaviour this suite found and pinned -------------------------------------

    def test_the_second_rebuild_gap_is_latched_rather_than_left_open(self):
        """The branch this suite's scenario 6 forced, and why it is a branch rather than a widening.

        Two rebuilds before the manager reads the first proof used to leave the ledger in a state no
        route could discharge: the proof named an object that was no longer live, so
        `offerRebuildProof` refused it on the instance; the receipt route needs the binding's instance
        to be the live one, which a rebuild ends; and `reserveVision` refused a new owner over the
        still-open obligation. Nothing faulted, nothing alarmed, and the wheel had no visual steering
        for the rest of the flight -- an open ledger with no alarm is the one outcome this facility is
        not allowed to produce.

        The three ways out were: overwrite the proof onto the newest instance, accept a proof about a
        replaced object, or fault. The first two re-bind the obligation to a consumer that did not
        exist when the heading was reserved, which is the attribution error the whole state exists to
        prevent, so the branch faults -- the plan's own answer for a closure that cannot be proven.
        """
        source = _source(ROLLOUT_SOURCE)
        body = _function_body(source, "Phase5WheelConsumerRegistry::consumerInitialised(")

        # The branch sits inside the proof-saving block, after the teardown test and the first-save
        # test, so it can only be reached by an object that was constructed over residue with an
        # obligation open and a proof already held.
        self.assertIn("_state.rebuild_proof.present == 0", body)
        self.assertIn("_state.rebuild_proof.new_instance != _state.current_instance", body)

        guard = body.index("_state.rebuild_proof.new_instance != _state.current_instance")

        after = body[guard:]
        self.assertIn("latchFaultLocked(REGISTRY_REFUSED_STALE_INSTANCE);", after)
        self.assertIn("grantable = false;", after)

        # The proof is neither overwritten nor discarded: the save is behind `present == 0` and
        # nothing after the guard writes to it.
        self.assertNotIn("_state.rebuild_proof.present = 1", after)
        self.assertNotIn("_state.rebuild_proof.new_instance =", after)

        # And the behaviour is asserted by execution, which is what makes the branch reachable rather
        # than defensive: scenario 6 reaches it and the fault is observed.
        _, stdout, _ = scenario_result("second_rebuild_before_the_proof_is_read")
        self.assertIn("the_second_rebuild_latched_the_fault PASS expected=1 actual=1", stdout)
        self.assertIn("expected=fault actual=fault", stdout)

    def test_a_proof_is_saved_once_and_rests_on_a_proven_teardown(self):
        """The proof's own preconditions, read out of the facility that writes it."""
        body = _function_body(_source(ROLLOUT_SOURCE),
                              "Phase5WheelConsumerRegistry::consumerInitialised(")

        # The teardown has to be in the table, unconsumed, from this process and for the instance the
        # binding names. Anything less and the object that may still be writing the wheel was never
        # shown to have stopped.
        self.assertIn("_state.retired[i].consumed == 0", body)
        self.assertIn("_state.retired[i].teardown_proven != 0", body)
        self.assertIn("_state.retired[i].process_id == _state.process_id", body)
        self.assertIn("_state.retired[i].instance == old_instance", body)

        # And the proof is written from the ledger's own records: the instance the heading was
        # reserved for, the instance live now, the token, the object sequence and the process.
        for field in ("_state.rebuild_proof.process_id = _state.process_id;",
                      "_state.rebuild_proof.old_instance = old_instance;",
                      "_state.rebuild_proof.new_instance = _state.current_instance;",
                      "_state.rebuild_proof.owner_token = _state.binding.owner_token;",
                      "_state.rebuild_proof.rebuild_sequence = _state.rebuild_sequence;"):
            self.assertIn(field, body)

        # `old_instance` is the binding's instance rather than the live one, which is what lets the
        # proof be refused if the obligation has since moved to another owner.
        self.assertIn("const uint32_t old_instance = _state.binding.consumer_instance;", body)

    def test_the_closure_keeps_the_binding_and_releases_the_proof(self):
        body = _function_body(_source(ROLLOUT_SOURCE),
                              "Phase5WheelConsumerRegistry::offerRebuildProof(")

        self.assertIn("_state.obligation = OBLIGATION_CLOSED_BY_REBUILD;", body)
        self.assertIn("_state.residue_marker = 0;", body)
        self.assertIn("_state.rebuild_proof.present = 0;", body)
        self.assertIn("consumeRetiredRecords(_state.binding.owner_token);", body)

        # The binding is read here -- the token and the reserved instance are what the proof is
        # checked against -- and never written. A closure that re-bound either to the new instance
        # would let a heading reserved for one object be reported closed by another, which is the
        # exact error `the_closed_binding_is_never_rebound` asserts against by execution.
        self.assertIsNone(re.search(r"_state\.binding(\.\w+)?\s*=", body),
                          "offerRebuildProof writes the binding it is closing")

    def test_a_new_owner_is_possible_at_the_ledger_and_requires_fresh_evidence_at_the_arbiter(self):
        """The two halves of "after closure, fresh evidence is still required".

        The ledger's half is asserted by execution above: a closure leaves the slot free and a new
        reservation takes the next token. The arbiter's half is that nothing reaches `reserveVision`
        unless this cycle's evidence was usable, so a closure does not by itself hand the wheel to
        whatever heading happens to be on the topic.
        """
        source = _source(ROLLOUT_SOURCE)

        # The gate: received, fresh, valid, for this session, finite and inside the heading limit.
        for term in ("inputs.evidence_received", "inputs.evidence_fresh", "inputs.evidence_valid",
                     "inputs.evidence_session_matches", "std::isfinite(inputs.evidence_heading_rad_ned)",
                     "inputs.evidence_heading_rad_ned > -kHeadingLimit_rad",
                     "inputs.evidence_heading_rad_ned <= kHeadingLimit_rad"):
            self.assertIn(term, source, "the evidence gate no longer checks %s" % term)

        # And the reservation is asked for from inside that gate, after the manual-override test.
        gate = source.index("if (evidence_usable && !inputs.manual_override && inputs.phase5_registry != nullptr) {")
        reserve = source.index("inputs.phase5_registry->reserveVision(")
        self.assertLess(gate, reserve)
        self.assertIn("vision_granted = refusal == REGISTRY_OK;", source)

    def test_the_consumer_revokes_its_identity_on_the_way_out(self):
        """The teardown the whole proof rests on has to actually be performed.

        It is performed by the cycle that stops running, which is the thread that has been writing the
        ledger all along; the destructor is the backstop for a deletion that happens anywhere else, and
        it does nothing on the ordinary path. `init()` has nothing to revoke: the registration is taken
        by the first `Run()`, so an object whose callbacks never registered never took an instance, and a
        consumer that never ran is not a consumer that has to give the wheel back.
        """
        source = _source(CONSUMER_SOURCE)
        destructor = _function_body(source, "FixedwingAttitudeControl::~FixedwingAttitudeControl(")
        init = _function_body(source, "FixedwingAttitudeControl::init(")
        cycle = _function_body(source, "void FixedwingAttitudeControl::Run()")
        settle = _function_body(source, "FixedwingAttitudeControl::settle_phase5_registration(")

        self.assertIn("_phase5_registry->retireConsumer(", cycle)
        self.assertIn("_phase5_registry->retireConsumer(", destructor)
        self.assertIn("_phase5_registry = nullptr;", destructor)

        # The retirement is on the exit path, between the callback coming down and the module going
        # away, and only for an object that took an instance.
        exit_path = cycle.index("if (should_exit()) {")
        self.assertLess(exit_path, cycle.index("_att_sub.unregisterCallback();"))
        self.assertLess(cycle.index("_att_sub.unregisterCallback();"),
                        cycle.index("_phase5_registry->retireConsumer("))
        self.assertLess(cycle.index("_phase5_registry->retireConsumer("),
                        cycle.index("exit_and_cleanup(desc);"))
        self.assertIn("_phase5_registration_settled && !_phase5_retired", destructor)
        self.assertIn("_phase5_registration_settled && !_phase5_retired", cycle)

        # And a failed initialisation has nothing to revoke, which is why it revokes nothing.
        self.assertNotIn("retireConsumer(", init)
        self.assertNotIn("beginConsumer(", init)

        # The residue a rebuilt object may be carrying is cleared before it asks to be grantable, with
        # the ownership it believed it had forgotten at the same time, and only when the facility's own
        # record says there is residue.
        self.assertIn("if (_phase5_registry->residueMarked()) {", settle)
        clear = settle.index("clear_phase5_owned_wheel();")
        initialised = settle.index("consumerInitialised(")
        self.assertLess(clear, initialised)
        cleared = _function_body(source, "FixedwingAttitudeControl::clear_phase5_owned_wheel(")
        self.assertIn("_phase5_had_ownership = false;", cleared)
        self.assertIn("_phase5_owned_token = 0;", cleared)

    def test_the_manager_offers_the_proof_from_a_stable_registration(self):
        """The proof lives in the facility, so the pair can only bracket a ledger that was still."""
        body = _function_body(_source(MANAGER_SOURCE),
                              "FixedWingModeManager::settle_phase5_wheel_ledger(")

        self.assertIn("registry.rebuildProofHeld()", body)

        held = body.index("registry.rebuildProofHeld()")
        before = body.index("const RegistrationSnapshot before = registry.snapshot();", held)
        after = body.index("const RegistrationSnapshot after = registry.snapshot();", before)
        offer = body.index("registry.offerRebuildProof(now, refusal)", after)

        self.assertLess(held, before)
        self.assertLess(before, after)
        self.assertLess(after, offer)

        # The pair is required to be unchanged before the proof is offered, and the refusal is not
        # retried this cycle: the proof is held until it can be read against one stable state.
        self.assertIn("if (registrationUnchanged(before, after)) {", body)


if __name__ == "__main__":
    unittest.main(verbosity=2)
