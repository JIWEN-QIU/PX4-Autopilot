#!/usr/bin/env python3
"""Phase 5 reconstruction, driven by production code rather than by a model of it.

`scripts/phase5_reconstruct.py` exists so that the transformed geometry, the changes of wheel
authority, the loss and recovery of visual evidence, and the disarm decision can be read back from
telemetry. What it cannot check about itself is whether the fields it indexes are the fields
production actually fills: fed rows written by a test author, it reconstructs the test author's
opinion of a flight, and agrees with itself perfectly.

So the rows here come from executing production. `phase5_operator_reconstruction_driver.cpp`
compiles the real arbiter, the real landing plan, the real derivation, the real overlay and the real
session record, drives them through five whole rollouts, and prints one line per telemetry sample.
The driver does not assert that its own transcription of each topic is correct: it *declares* every
row field as a `MAPPING <topic> <field> <production expression>` line, and this module resolves each
declared expression in the production file that owns the topic. A field the driver fills from a
verdict member production no longer assigns is a failure here rather than a drift nobody sees.

Three things are pinned, in increasing strength:

  * **the run.** The driver compiles under `-Wall -Wextra -Werror`, exits zero, and every check it
    declared passed. A driver that could not build the state it meant to build has produced no
    evidence about anything.
  * **the mapping.** Every expression resolves, every field the reconstruction reads is mapped, and
    the driver emits no topic it has not mapped. The last two are extracted from
    `scripts/phase5_reconstruct.py` rather than listed, so a field added to the tool arrives here as
    a mapping the driver is missing instead of as a name nobody declared.
  * **the reconstruction.** Each of the five cases reconstructs without refusal, and the transitions
    it reports are the ones the case is about -- the geometry revision that moved, the acquisition
    of the wheel and its release, the alarm that stopped a stop, the disarm and which path performed
    it. Then four negative controls mutate rows production actually produced and check that the
    matching refusal appears, each paired with the control that the unmutated rows do not.

Nothing here starts a simulator or a vehicle: the policy types are header-only precisely so they can
be executed on the host, and the include set the driver is allowed is pinned below because a stray
`#include` would move the whole thing out of test reach.
"""

import json
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[2]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"
TEST_DIR = Path(__file__).resolve().parent

RUNWAY_TAKEOFF = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "runway_takeoff"
COMMANDER_DIR = PX4_DIR / "src" / "modules" / "commander"
DRIVER_SOURCE = TEST_DIR / "phase5_operator_reconstruction_driver.cpp"
RECONSTRUCT_SOURCE = REPO_ROOT / "scripts" / "phase5_reconstruct.py"

# The production translation units the driver links. The policy types it drives are header-only and
# free of PX4 headers; these five are the *inputs* to that policy -- the arbiter, the plan, the
# geometric derivation the plan calls, the overlay that rewrites the items, and the session record.
PRODUCTION_SOURCES = (
    "Phase5Rollout.cpp",
    "Phase5LandingPlan.cpp",
    "LandingGeometry.cpp",
    "Phase5MissionOverlay.cpp",
    "LandingSession.cpp",
)

# What the driver may include. It is compiled with nothing but the standard headers and the five
# project ones above, so a firmware header creeping in would break the build rather than silently
# move the policy out of host test reach. Pinned as a set so an include cannot be added quietly.
PERMITTED_INCLUDES = {
    "<cmath>", "<cstdarg>", "<cstdint>", "<cstdio>", "<cstring>", "<string>", "<vector>",
    '"LandingGeometry.h"', '"LandingSession.h"',
    '"Phase5DisarmAcceptance.h"', '"Phase5LandingPlan.h"', '"Phase5Rollout.h"',
}

# Where each mapped topic's fields are assigned. Written out per topic rather than derived: a topic
# whose producer moved is a failure here rather than a mapping that quietly resolves somewhere else.
TOPIC_PRODUCERS = {
    "phase5_rollout_status": PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.cpp",
    "phase5_landing_target": PX4_DIR / "src" / "modules" / "navigator" / "mission.cpp",
    "phase5_disarm_decision": COMMANDER_DIR / "Commander.cpp",
}

# The five cases the approved plan names, and the scenario labels the driver prints for them.
EXPECTED_SCENARIOS = (
    "nominal",
    "invalid_geometry",
    "vision_loss_recovery",
    "stale_speed",
    "mission_completion",
)

MAPPING_LINE = re.compile(r"^MAPPING (?P<topic>\S+) (?P<field>\S+) (?P<expression>.+)$")
MAPPINGS_BANNER_LINE = re.compile(r"^MAPPINGS (?:begin|end)$")
ROW_LINE = re.compile(r"^ROW (?P<topic>\S+) (?P<payload>\{.*\})$")
SCENARIO_LINE = re.compile(r"^SCENARIO (?P<name>\S+)$")
SCENARIO_END_LINE = re.compile(r"^SCENARIO_END (?P<name>\S+) (?P<cycles>\d+)$")
CHECK_LINE = re.compile(r"^CHECK (?P<name>\S+) (?P<verdict>PASS|FAIL)(?: (?P<detail>.*))?$")
SUMMARY_LINE = re.compile(r"^SUMMARY checks=(?P<checks>\d+) failures=(?P<failures>\d+)$")
INCLUDE_LINE = re.compile(r"^#include\s+(\"[^\"]+\"|<[^>]+>)", re.MULTILINE)

BLOCK_COMMENT = re.compile(r"/\*.*?\*/", re.DOTALL)
LINE_COMMENT = re.compile(r"//[^\n]*")

# The three ways the reconstruction names a field: as a literal argument to `_field`, as a literal in
# the tuple `_transitions` compares, and as a literal in the tuples the operator cross-check walks.
FIELD_LITERAL = re.compile(r'_field\(\s*[A-Za-z_][A-Za-z0-9_.\[\]()]*\s*,\s*"([^"]+)"')
TRANSITION_FIELDS = re.compile(r"_transitions\(\s*[A-Za-z_][A-Za-z0-9_]*\s*,\s*\(([^)]*)\)")
QUOTED = re.compile(r'"([^"]*)"')
LOWERCASE_NAME = re.compile(r"^[a-z][a-z0-9_]*$")

if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from scripts.phase5_reconstruct import (  # noqa: E402
    REFUSAL_DISARM_UNACCOUNTED,
    REFUSAL_OPERATOR_DISAGREEMENT,
    REFUSAL_SEQUENCE_REGRESSION,
    REFUSAL_SESSION_CHANGE,
    reconstruct,
)


def without_comments(text):
    """C++ source with its comments removed, and its line count preserved.

    A mapping resolved against a comment would be a mapping resolved against prose: the production
    explanation of a field is exactly the kind of place the field's name appears without it being
    assigned. Newlines inside a removed block comment are kept so that any line reported later still
    refers to the line it came from.
    """
    def keep_newlines(match):
        return "\n" * match.group(0).count("\n")

    return LINE_COMMENT.sub("", BLOCK_COMMENT.sub(keep_newlines, text))


def statements_assigning(text, field):
    """Every C++ statement in `text` that *writes* `.<field>`.

    The write test is the part that matters. A statement may read a field as well as write it -- the
    `strncpy` that fills `reason_token` reads `plan.reason` in its own arguments -- so a scan that
    accepted any mention would let a mapping be validated against a read of the very field next door.
    A member is taken to be a write target when it is followed by `=` (and not `==`) or by the comma
    that separates the destination from the arguments of `strncpy`/`snprintf`.

    Statements are taken to end at a `;`, because that is where production puts them, and the
    expression a mapping names may sit on a continuation line: the `snprintf` that formats a token
    wraps its arguments across two. Comparing against the whole statement rather than one line keeps
    that working without loosening the requirement that the expression and the write are the same
    statement.
    """
    token = re.compile(r"\." + re.escape(field) + r"\s*(?:=(?!=)|,)")
    lines = text.splitlines()
    for index, line in enumerate(lines):
        if not token.search(line):
            continue
        statement = []
        cursor = index
        while cursor < len(lines):
            statement.append(lines[cursor])
            if ";" in lines[cursor]:
                break
            cursor += 1
        yield "\n".join(statement)


def unresolved_mappings(mappings, sources):
    """The mappings whose declared expression does not resolve in their producer's source.

    Split out from the test that uses it so that the resolution can itself be exercised: a check that
    has only ever seen correct input has not been shown to reject anything.
    """
    unresolved = []
    for topic, field, expression in mappings:
        source = sources.get(topic)
        if source is None:
            unresolved.append(f"{topic}.{field}: no producer declared for {topic}")
            continue
        statements = list(statements_assigning(source, field))
        if not statements:
            unresolved.append(f"{topic}.{field}: no statement assigns .{field}")
        elif not any(expression in statement for statement in statements):
            unresolved.append(f"{topic}.{field}: no statement assigning .{field} contains "
                              f"{expression!r}")
    return unresolved


def function_body(text, name):
    """The source of `def name(...)`, up to the next top-level `def`."""
    start = text.index("def %s(" % name)
    end = text.find("\ndef ", start + 1)
    return text[start:end if end != -1 else len(text)]


def fields_the_reconstruction_reads():
    """Every field name `scripts/phase5_reconstruct.py` indexes a record by.

    Extracted from the tool rather than listed here, so that a field added to the reconstruction
    arrives in this suite as a field the driver does not map -- which is a failure -- instead of as a
    name nobody declared and nobody checks.
    """
    text = RECONSTRUCT_SOURCE.read_text(encoding="utf-8")
    names = set(FIELD_LITERAL.findall(text))

    for group in TRANSITION_FIELDS.findall(text):
        names.update(QUOTED.findall(group))

    # The operator cross-check names its fields in a tuple walked by a `for`, which no call-shaped
    # pattern reaches. Its body is scanned for lowercase identifiers instead; the message and topic
    # names it also mentions are filtered by their prefix and their case.
    body = function_body(text, "_cross_check_operator")
    names.update(name for name in QUOTED.findall(body)
                 if LOWERCASE_NAME.match(name) and not name.startswith("phase5_"))

    return names


class DriverRun:
    """One compile-and-run of the production driver, parsed into rows per scenario."""

    def __init__(self, compile_argv, run_argv, compile_result, run_result):
        self.compile_argv = compile_argv
        self.run_argv = run_argv
        self.compile_result = compile_result
        self.run_result = run_result
        self.output = run_result.stdout.decode("utf-8", "replace")

        self.mappings = []
        self.mapping_banners = []
        self.checks = {}
        self.scenarios = {}
        self.scenario_cycles = {}
        self.summary = None
        self.unparsed = []
        self._parse()

    def _parse(self):
        scenario = None
        for raw in self.output.splitlines():
            line = raw.strip()
            if not line:
                continue

            if MAPPINGS_BANNER_LINE.match(line):
                # The declaration block's delimiters. Recorded rather than ignored so that a
                # mapping printed outside the block is visible as a missing delimiter below rather
                # than as a mapping that quietly joined the block.
                self.mapping_banners.append(line)
                continue

            match = MAPPING_LINE.match(line)
            if match:
                self.mappings.append((match.group("topic"), match.group("field"),
                                      match.group("expression")))
                continue

            match = SCENARIO_LINE.match(line)
            if match:
                scenario = match.group("name")
                self.scenarios[scenario] = {}
                continue

            match = SCENARIO_END_LINE.match(line)
            if match:
                self.scenario_cycles[match.group("name")] = int(match.group("cycles"))
                scenario = None
                continue

            match = ROW_LINE.match(line)
            if match:
                if scenario is None:
                    self.unparsed.append(line)
                    continue
                topic = match.group("topic")
                self.scenarios[scenario].setdefault(topic, []).append(json.loads(match.group("payload")))
                continue

            match = CHECK_LINE.match(line)
            if match:
                self.checks[match.group("name")] = (
                    match.group("verdict") == "PASS", match.group("detail") or "")
                continue

            match = SUMMARY_LINE.match(line)
            if match:
                self.summary = (int(match.group("checks")), int(match.group("failures")))
                continue

            self.unparsed.append(line)

    @property
    def failed_checks(self):
        return sorted(name for name, (passed, _) in self.checks.items() if not passed)

    @property
    def mapped_fields(self):
        return {field for _, field, _ in self.mappings}

    @property
    def mapped_topics(self):
        return {topic for topic, _, _ in self.mappings}

    @property
    def emitted_topics(self):
        return {topic for rows in self.scenarios.values() for topic in rows}

    def datasets(self, scenario):
        """The scenario's rows as `topic -> records`, freshly copied so a test may mutate them."""
        return {topic: [dict(row) for row in rows]
                for topic, rows in self.scenarios[scenario].items()}


def build_and_run_driver(timeout_seconds=900):
    """Compile the production policy with the driver and run it.

    Built on every run rather than cached on disk: a stale binary would let this suite pass against
    production source that no longer exists, which is the one failure it exists to prevent.
    """
    work_dir = tempfile.mkdtemp(prefix="phase5_operator_reconstruction_")
    try:
        binary = Path(work_dir) / "phase5_operator_reconstruction_driver"
        compile_argv = [
            "g++", "-std=gnu++17", "-O1", "-Wall", "-Wextra", "-Werror",
            "-I", str(RUNWAY_TAKEOFF),
            "-I", str(COMMANDER_DIR),
            "-o", str(binary),
            str(DRIVER_SOURCE),
        ] + [str(RUNWAY_TAKEOFF / name) for name in PRODUCTION_SOURCES]

        compile_result = subprocess.run(
            compile_argv, cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout_seconds)

        if compile_result.returncode != 0:
            raise AssertionError(
                "the Phase 5 reconstruction driver did not compile against production:\n"
                + compile_result.stdout.decode("utf-8", "replace"))

        run_result = subprocess.run(
            [str(binary)], cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout_seconds)

        return DriverRun(compile_argv, [str(binary)], compile_result, run_result)
    finally:
        shutil.rmtree(work_dir, ignore_errors=True)


_DRIVER_RUN = None
_DRIVER_ERROR = None


def driver_run():
    """The one compile-and-run this module shares, whatever subset of tests is selected."""
    global _DRIVER_RUN, _DRIVER_ERROR
    if _DRIVER_RUN is None and _DRIVER_ERROR is None:
        try:
            _DRIVER_RUN = build_and_run_driver()
        except Exception as error:  # noqa: BLE001 - reported by whichever test asks for it
            _DRIVER_ERROR = error
    if _DRIVER_ERROR is not None:
        raise _DRIVER_ERROR
    return _DRIVER_RUN


def reconstruct_scenario(scenario, datasets=None, operator=None):
    data = driver_run().datasets(scenario) if datasets is None else datasets
    return reconstruct(data, operator=operator)


def refusal_codes(result):
    return [refusal.code for refusal in result.refusals]


class DriverRunTest(unittest.TestCase):
    """The driver ran, and it built the state it meant to build."""

    @classmethod
    def setUpClass(cls):
        cls.driver = driver_run()

    def test_the_driver_compiled_and_exited_zero(self):
        self.assertEqual(0, self.driver.compile_result.returncode)
        self.assertEqual(
            0, self.driver.run_result.returncode,
            "the driver reported a failing check:\n" + self.driver.output)

    def test_the_mapping_declaration_block_is_bounded(self):
        self.assertEqual(["MAPPINGS begin", "MAPPINGS end"], self.driver.mapping_banners,
                         "the driver prints part of a mapping block, so a field it meant to declare "
                         "may be missing from the resolution below")

    def test_the_run_produced_no_line_the_parser_did_not_understand(self):
        self.assertEqual([], self.driver.unparsed,
                         "the driver printed a line this suite cannot read, so rows or checks may "
                         "be missing from every assertion below")

    def test_every_check_the_driver_declared_passed(self):
        self.assertEqual([], self.driver.failed_checks,
                         "the driver's own checks failed:\n" + self.driver.output)
        self.assertTrue(self.driver.checks, "the driver declared no checks at all")

    def test_the_summary_agrees_with_the_checks_that_were_printed(self):
        self.assertIsNotNone(self.driver.summary, "the driver printed no summary")
        checks, failures = self.driver.summary
        self.assertEqual(len(self.driver.checks), checks)
        self.assertEqual(0, failures)
        self.assertEqual(len(self.driver.failed_checks), failures)

    def test_the_five_cases_the_plan_names_were_all_produced(self):
        self.assertEqual(list(EXPECTED_SCENARIOS), list(self.driver.scenarios),
                         "a case the plan requires is missing, or the driver added one nobody "
                         "declared and nobody asserts on")

    def test_every_case_carries_both_required_topics(self):
        for scenario in EXPECTED_SCENARIOS:
            with self.subTest(scenario=scenario):
                for topic in ("phase5_rollout_status", "phase5_disarm_decision"):
                    self.assertTrue(self.driver.scenarios[scenario].get(topic),
                                    f"{scenario} produced no {topic} rows, so there is nothing to "
                                    f"reconstruct")

    def test_the_driver_is_built_from_nothing_but_the_standard_headers_and_the_policy(self):
        includes = set(INCLUDE_LINE.findall(DRIVER_SOURCE.read_text(encoding="utf-8")))
        self.assertEqual(PERMITTED_INCLUDES, includes)


class EveryReportedFieldHasAProducerTest(unittest.TestCase):
    """`MAPPING` is a declaration, and a declaration that nothing resolves is a comment."""

    @classmethod
    def setUpClass(cls):
        cls.driver = driver_run()
        cls.mappings = cls.driver.mappings
        cls.sources = {}
        for topic, producer in TOPIC_PRODUCERS.items():
            cls.sources[topic] = without_comments(producer.read_text(encoding="utf-8"))

    def test_every_mapped_topic_names_a_producer_that_exists(self):
        self.assertEqual(set(TOPIC_PRODUCERS), self.driver.mapped_topics,
                         "a mapped topic has no producer declared here, so nothing resolves its "
                         "fields")
        for topic, producer in TOPIC_PRODUCERS.items():
            with self.subTest(topic=topic):
                self.assertTrue(producer.is_file(), f"{producer} is missing")

    def test_every_mapping_expression_is_assigned_in_its_producers_source(self):
        self.assertEqual([], unresolved_mappings(self.mappings, self.sources),
                         "the driver fills a row field from something production no longer "
                         "assigns, so the telemetry it models is not the telemetry PX4 produces")

    def test_the_resolution_rejects_a_mapping_production_does_not_support(self):
        """The check above, shown to be able to fail.

        Three ways a mapping can be wrong: an expression no assignment contains, a field with no
        assignment at all, and -- the one that matters most here -- a field name that appears only
        inside a longer name. `reason` is a real field and `reason_token` is a real field, so a
        resolution that matched substrings would accept a `reason` mapping written against
        `target.reason_token` and report a value production never assigned to `reason`.
        """
        topic = "phase5_landing_target"
        self.assertEqual(
            [f"{topic}.reason: no statement assigning .reason contains 'definitely_not_present('"],
            unresolved_mappings([(topic, "reason", "definitely_not_present(")], self.sources))
        self.assertEqual([f"{topic}.no_such_field: no statement assigns .no_such_field"],
                         unresolved_mappings([(topic, "no_such_field", "anything")], self.sources))
        self.assertEqual(["phase5_no_such_topic.owner: no producer declared for phase5_no_such_topic"],
                         unresolved_mappings([("phase5_no_such_topic", "owner", "x")], self.sources))
        self.assertEqual(
            [f"{topic}.reason: no statement assigning .reason contains 'reason_token'"],
            unresolved_mappings([(topic, "reason", "reason_token")], self.sources),
            "a mapping named an expression that only appears inside another field's name")

    def test_every_field_the_reconstruction_reads_is_mapped(self):
        read = fields_the_reconstruction_reads()
        self.assertTrue(read, "nothing was extracted from the reconstruction tool; the scan is "
                              "broken rather than the mapping complete")
        self.assertEqual(set(), read - self.driver.mapped_fields,
                         "the reconstruction indexes a field the driver never maps to a production "
                         "expression, so the reconstruction's answer for it is the driver author's "
                         "opinion rather than production's value")

    def test_the_reconstruction_reads_the_topics_the_driver_emits(self):
        """A guard on the scan above rather than on the driver.

        If the tool started reading a fourth topic, the extraction would still succeed and the
        coverage claim would silently become a claim about three topics out of four.
        """
        self.assertEqual({"phase5_rollout_status", "phase5_disarm_decision", "phase5_landing_target"},
                         self.driver.emitted_topics)

    def test_the_driver_emits_no_topic_it_has_not_mapped(self):
        self.assertEqual(self.driver.mapped_topics, self.driver.emitted_topics)


class ReconstructionTest(unittest.TestCase):
    """What the telemetry says each case did, read back through the production rows."""

    def reconstruct(self, scenario, datasets=None, operator=None):
        result = reconstruct_scenario(scenario, datasets=datasets, operator=operator)
        self.assertTrue(result.reconstructed,
                        f"{scenario} was refused: {refusal_codes(result)}")
        return result

    def owner_transitions(self, result):
        return [(entry["before"], entry["after"])
                for entry in result.ownership if entry["field"] == "owner"]

    def quality_transitions(self, result):
        return [(entry["before"], entry["after"]) for entry in result.evidence]

    def test_every_case_reconstructs_without_a_refusal(self):
        for scenario in EXPECTED_SCENARIOS:
            with self.subTest(scenario=scenario):
                result = reconstruct_scenario(scenario)
                self.assertEqual([], refusal_codes(result))
                self.assertTrue(result.reconstructed)
                self.assertEqual(41, result.identity["armed_session_id"])
                self.assertNotEqual(0, result.identity["px4_boot_nonce"])

    def test_every_case_reported_the_same_landing_geometry(self):
        """The plan is the mission's, not the rollout's.

        All five cases fly the same uploaded pattern, and four of them get something wrong with the
        rollout: the geometry is refused, the vision is lost, the speed goes stale, the session ends.
        The derivation is not a party to any of that -- it reads the mission -- so those failures must
        leave it exactly where it was. A case whose geometry moved because the rollout did would mean
        the two are one signal, and the operator reading either one alone would be misled.

        One revision per case is the other half: the target is republished every cycle, and the
        reconstruction collapses the repeats, so 70 cycles of an unchanged plan are one revision.
        """
        nominal = self.reconstruct("nominal").geometry
        self.assertEqual(1, nominal["revision_count"])
        for scenario in ("vision_loss_recovery", "stale_speed", "mission_completion"):
            with self.subTest(scenario=scenario):
                geometry = self.reconstruct(scenario).geometry
                self.assertEqual(1, geometry["revision_count"])
                revision = geometry["revisions"][0]
                self.assertTrue(revision["valid"])
                self.assertEqual("none", revision["reason_token"])
                self.assertEqual(nominal["revisions"][0]["effective"], revision["effective"])

    # --- the nominal rollout ---------------------------------------------------------------------

    def test_the_geometry_reports_what_was_uploaded_beside_what_is_flown(self):
        geometry = self.reconstruct("nominal").geometry
        # One revision, not one per cycle: the navigator republishes the same geometry on every
        # cycle, and the reconstruction collapses a repeat into the revision it repeats.
        self.assertEqual(1, geometry["revision_count"])
        revision = geometry["revisions"][0]
        self.assertTrue(revision["valid"])
        # `"none"` is production's own token for a validated derivation -- `reasonToken(REASON_NONE)`
        # is the last arm of the derivation's chain -- and not a value the tool failed to fill. It is
        # asserted as the token rather than as a falsy value so that a revision whose reason the tool
        # lost would show up here instead of passing as an absence.
        self.assertEqual("none", revision["reason_token"])
        self.assertTrue(revision["loiter_moved"] and revision["land_moved"],
                        "the hand-placed upload was not moved, so the two readings below cannot be "
                        "told apart")
        self.assertIsNone(revision["uploaded"]["tangent"],
                          "an uploaded tangent does not exist; filling it from the effective one "
                          "would make the two readings agree by construction")
        self.assertIsNotNone(revision["effective"]["tangent"])
        self.assertNotEqual(revision["uploaded"]["loiter"], revision["effective"]["loiter"])
        self.assertNotEqual(revision["uploaded"]["land"], revision["effective"]["land"])

    def test_the_acquisition_of_the_wheel_is_a_transition_and_not_a_level(self):
        self.assertEqual([("native", "vision")], self.owner_transitions(self.reconstruct("nominal")))
        self.assertEqual([("none", "live")], self.quality_transitions(self.reconstruct("nominal")))

    def test_the_stop_was_verified_and_the_disarm_recorded_as_a_phase5_stop(self):
        result = self.reconstruct("nominal")
        self.assertEqual([], result.stop["stop_evidence_alarm_edges"],
                         "a stop with live vision and settled speed alarmed")
        self.assertEqual(1, len(result.stop["disarm_ready_edges"]))
        self.assertEqual(1, len(result.stop["landed_edges"]))
        self.assertEqual(0, result.stop["speed_invalid_cycles"])
        self.assertEqual(0.0, result.stop["final"]["ground_speed_m_s"])

        self.assertTrue(result.disarm["executed_ever"])
        self.assertTrue(result.disarm["requested_by_rollout"])
        performed = result.disarm["executed"][0]
        self.assertTrue(performed["is_phase5_stop"],
                        "the disarm the rollout asked for was not attributed to the Phase 5 stop")
        self.assertEqual("landing", performed["reason_token"])
        self.assertGreater(result.disarm["suppression_cycles"], 0,
                           "Commander never suppressed its own landing disarm, so the hold this "
                           "whole feature is about never existed")

    # --- a refused landing geometry --------------------------------------------------------------

    def test_a_refused_geometry_reports_the_reason_and_no_effective_target(self):
        geometry = self.reconstruct("invalid_geometry").geometry
        self.assertEqual(1, geometry["revision_count"])
        revision = geometry["revisions"][0]
        self.assertFalse(revision["valid"])
        self.assertEqual("mission_items_unavailable", revision["reason_token"])
        self.assertIsNotNone(revision["uploaded"]["land"],
                             "the upload is still reported on a refusal; it is what was asked for")
        self.assertEqual([None, None], revision["effective"]["land"])
        self.assertEqual([None, None], revision["effective"]["tangent"])

    def test_a_refused_geometry_never_grants_the_wheel_to_vision(self):
        result = self.reconstruct("invalid_geometry")
        self.assertNotIn("vision", [after for _, after in self.owner_transitions(result)],
                         "a rollout with no accepted geometry steered from vision")
        self.assertEqual([], result.ownership)

    def test_a_refused_geometry_does_not_suppress_a_verified_stop(self):
        """The geometry gates the vision, and the arbiter never reads it.

        `Phase5Rollout::Inputs` carries speed, the landed flag and the dwell, and no plan at all, so
        a refused landing geometry cannot reach the stop criterion. Recorded rather than assumed,
        because "the refusal left the stop alone" and "the refusal quietly disabled the rollout"
        look identical from outside.
        """
        result = self.reconstruct("invalid_geometry")
        self.assertTrue(result.disarm["executed_ever"])
        self.assertTrue(result.disarm["requested_by_rollout"])
        self.assertTrue(result.disarm["executed"][0]["is_phase5_stop"])

    # --- vision lost and recovered ---------------------------------------------------------------

    def test_the_loss_and_the_recovery_are_both_reported_as_transitions(self):
        result = self.reconstruct("vision_loss_recovery")
        self.assertEqual([("vision", "neutral_reset"), ("neutral_reset", "native"),
                          ("native", "vision")],
                         self.owner_transitions(result))
        self.assertEqual([("live", "expired"), ("expired", "live")],
                         self.quality_transitions(result))

    def test_the_release_names_an_expiry_and_the_recovery_a_live_sample(self):
        """The two edges are told apart by the admission state, not by the quality value alone."""
        result = self.reconstruct("vision_loss_recovery")
        released, recovered = result.evidence
        self.assertFalse(released["evidence_fresh"])
        self.assertFalse(released["evidence_valid"])
        self.assertEqual("evidence_expired", released["reason_token"])
        self.assertTrue(recovered["evidence_valid"])
        self.assertEqual("vision_active", recovered["reason_token"])
        self.assertNotEqual(released["cycle_sequence"], recovered["cycle_sequence"])

    def test_a_recovery_that_never_completed_a_stop_performed_no_disarm(self):
        result = self.reconstruct("vision_loss_recovery")
        self.assertEqual([], result.stop["disarm_ready_edges"])
        self.assertFalse(result.disarm["executed_ever"])
        self.assertFalse(result.disarm["requested_by_rollout"])
        self.assertEqual("in_flight", result.disarm["final"]["state_token"])

    # --- a stale speed sample --------------------------------------------------------------------

    def test_a_stale_speed_sample_alarmed_and_never_approved_the_stop(self):
        result = self.reconstruct("stale_speed")
        self.assertEqual([], result.stop["disarm_ready_edges"])
        self.assertEqual(1, len(result.stop["stop_evidence_alarm_edges"]))
        # The alarm is about the speed and not about the plan: the geometry this case flies is the
        # same accepted one the nominal case flies. An operator who sees an alarm and a refused
        # geometry would read two faults where there is one.
        self.assertTrue(result.geometry["revisions"][0]["valid"])
        self.assertLess(result.stop["dwell_elapsed_max_us"], result.stop["dwell_bound_us"],
                        "the dwell reached its bound on a sample that was not a measurement of now")

    def test_the_estimator_stopping_does_not_retract_the_speed_it_reported(self):
        """`speed_valid` is the estimator's own claim and a stopped publisher does not withdraw it.

        The topic is latest-value, so the reader keeps seeing a valid speed; what stops advancing is
        the sample's own stamp. The age is therefore the only field that says the estimator is gone,
        which is why the reconstruction reports it rather than re-deriving validity.
        """
        final = self.reconstruct("stale_speed").stop["final"]
        self.assertTrue(final["speed_valid"])
        self.assertGreater(final["speed_age_us"], 0)
        self.assertEqual(0.0, final["ground_speed_m_s"])

    def test_the_never_approved_stop_never_became_a_disarm(self):
        result = self.reconstruct("stale_speed")
        self.assertFalse(result.disarm["executed_ever"])
        self.assertFalse(result.disarm["requested_by_rollout"])
        self.assertTrue(result.disarm["final"]["alarm"],
                        "Commander did not raise the alarm the rollout published")

    # --- the mission ending in flight ------------------------------------------------------------

    def test_the_ending_clears_the_session_and_names_why(self):
        result = self.reconstruct("mission_completion")
        self.assertEqual("cleared", result.disarm["final"]["state_token"])
        self.assertEqual("left_phase5", result.disarm["final"]["clear_reason_token"])
        self.assertTrue(any(entry["field"] == "authoritative" and entry["before"] is True
                            and entry["after"] is False for entry in result.ownership),
                        "the rollout never stopped holding the wheel for the ending session")
        self.assertFalse(result.stop["final"]["defer_disarm"],
                         "the hold outlived the session it belonged to")

    def test_the_disarm_after_the_ending_is_not_attributed_to_phase5(self):
        result = self.reconstruct("mission_completion")
        self.assertTrue(result.disarm["executed_ever"])
        self.assertFalse(result.disarm["requested_by_rollout"])
        performed = result.disarm["executed"][0]
        self.assertFalse(performed["is_phase5_stop"],
                         "the native disarm after the hold was released was recorded as a Phase 5 "
                         "stop, which is the one confusion `disarm_transition` exists to prevent")
        self.assertEqual("landing", performed["reason_token"])


class NegativeControlTest(unittest.TestCase):
    """Each refusal, driven by telemetry production actually produced.

    The control is the half that carries the weight: the same rows, unmutated, must reconstruct. A
    refusal on its own proves only that the tool can be made to refuse something, and a tool that
    refuses everything satisfies that.
    """

    # Named rather than imported: the tool's refusal codes are its public contract, and a rename is
    # meant to be visible here.
    def control(self, scenario):
        result = reconstruct_scenario(scenario)
        self.assertEqual([], refusal_codes(result),
                         "the unmutated telemetry does not reconstruct, so the mutation below is "
                         "not what the refusal is about")
        return result

    def mutated(self, scenario, topic, change):
        """The scenario's rows with `change(row, index)` applied to one topic."""
        rows = driver_run().scenarios[scenario]
        return {name: ([change(dict(row), index) for index, row in enumerate(records)]
                       if name == topic else [dict(row) for row in records])
                for name, records in rows.items()}

    def test_an_armed_session_that_changes_under_the_rollout_is_a_refusal(self):
        self.control("nominal")
        topic = "phase5_rollout_status"
        rows = driver_run().scenarios["nominal"][topic]
        last = len(rows) - 1
        datasets = self.mutated("nominal", topic,
                                lambda row, index: dict(row, armed_session_id=99)
                                if index == last else row)
        result = reconstruct(datasets)
        self.assertIn(REFUSAL_SESSION_CHANGE, refusal_codes(result))
        self.assertFalse(result.reconstructed)

    def test_a_phase5_stop_disarm_nothing_authorized_is_a_refusal(self):
        control = self.control("nominal")
        self.assertTrue(control.disarm["authorized_edges"])
        self.assertTrue(control.disarm["executed"][0]["is_phase5_stop"])

        datasets = self.mutated("nominal", "phase5_disarm_decision",
                                lambda row, index: dict(row, disarm_authorized=False))
        result = reconstruct(datasets)
        self.assertIn(REFUSAL_DISARM_UNACCOUNTED, refusal_codes(result))

    def test_a_cycle_sequence_that_repeats_is_a_refusal(self):
        self.control("nominal")
        topic = "phase5_rollout_status"
        rows = driver_run().scenarios["nominal"][topic]
        last = len(rows) - 1
        previous_sequence = rows[last - 1]["cycle_sequence"]
        datasets = self.mutated("nominal", topic,
                                lambda row, index: dict(row, cycle_sequence=previous_sequence)
                                if index == last else row)
        result = reconstruct(datasets)
        self.assertIn(REFUSAL_SEQUENCE_REGRESSION, refusal_codes(result))

    def operator_capture(self, scenario, changes=None):
        row = driver_run().scenarios[scenario]["phase5_rollout_status"][-1]
        capture = {field: row.get(field) for field in (
            "owner", "reason", "authoritative", "landed", "speed_valid", "disarm_ready",
            "defer_disarm", "reset_pending", "neutral_reset_issued")}
        capture.update(changes or {})
        return {"PHASE5_OPERATOR_ROLLOUT": capture}

    def test_an_operator_capture_that_agrees_with_the_log_is_accepted(self):
        result = reconstruct_scenario("nominal", operator=self.operator_capture("nominal"))
        self.assertEqual([], refusal_codes(result))
        self.assertTrue(result.reconstructed)

    def test_an_operator_capture_that_disagrees_with_the_log_is_a_refusal(self):
        row = driver_run().scenarios["nominal"]["phase5_rollout_status"][-1]
        capture = self.operator_capture("nominal", {"owner": 1 - int(row["owner"])})
        result = reconstruct_scenario("nominal", operator=capture)
        self.assertIn(REFUSAL_OPERATOR_DISAGREEMENT, refusal_codes(result))
        self.assertFalse(result.reconstructed)


if __name__ == "__main__":
    unittest.main()
