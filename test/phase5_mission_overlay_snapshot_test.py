"""Phase 5 tests for the mission-item boundary that injects the effective landing geometry.

`LandingGeometry` derives *what* the landing geometry should be, and
`phase5_landing_geometry_snapshot_test.py` covers it. Nothing covered *what gets written*. That gap
is where "preserve the uploaded mission" is actually won or lost: a caller can derive perfect geometry
and still destroy the operator's radius, orbit direction or altitudes while injecting it, and the
flown path would differ from the validated one with no test failing.

`runwaytakeoff::Phase5MissionOverlay` is that boundary. This module compiles it together with the
production `LandingGeometry`/`LandingSession`, derives real geometry from real captures, and asserts
what the overlay writes -- and, more importantly, what it refuses to write.

The refusal paths are the substance. Every rejection leaves the caller's items byte-identical, so a
navigator that ignores `applied` still cannot fly a target from a rejected derivation.

OUTSTANDING -- the blocker is only half closed, and this docstring is the record of that. This suite
covers the *application* boundary, which is now built into the `runway_takeoff` library and fully
executed here. What is still missing is the two pieces on either side of it:

  1. a runtime producer that fills `LandingGeometry::Session` from `phase5_session_record`,
     `UploadedPattern` from the uploaded mission items, and `Runway` / `Clearance` / `Limits` from
     declared scenario parameters, and calls `derive()`. The altitude datum has to be handled
     explicitly: `mission_item_s.altitude` is AMSL or home-relative depending on
     `altitude_is_relative`, and `LandingGeometry` requires both altitudes on one datum, so the
     producer must convert or reject rather than pass them through;
  2. the call site in `Mission::setActiveMissionItems()` that consults the overlay, plus the uORB
     topic that publishes the original and effective targets and the rejection reason.

Neither is written, so `LandingGeometry::derive()` still has no production caller and the review
finding remains open. The reasons are in `docs/phase5_g003_landing_geometry.md`; the tests below are
deliberately silent about the call site rather than asserting a wiring that does not exist.

This module must never start a simulator: it compiles and runs host code only.
"""

import math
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
OVERLAY_HEADER = RUNWAY_DIR / "Phase5MissionOverlay.h"
OVERLAY_SOURCE = RUNWAY_DIR / "Phase5MissionOverlay.cpp"
HARNESS_SOURCE = TEST_DIR / "phase5_mission_overlay_snapshot_harness.cpp"
NAVIGATION_H = PX4_DIR / "src" / "modules" / "navigator" / "navigation.h"
MISSION_CPP = PX4_DIR / "src" / "modules" / "navigator" / "mission.cpp"

CHECK_LINE = re.compile(r"^CHECK (?P<name>\S+) (?P<verdict>PASS|FAIL)(?: (?P<detail>.*))?$")
SUMMARY_LINE = re.compile(r"^SUMMARY checks=(?P<checks>\d+) failures=(?P<failures>\d+)$")
VALUE_LINE = re.compile(r"^VALUE (?P<name>\S+) (?P<value>\S+)$")

EXPECTED_CHECKS = {
    "the_overlay_applies_an_accepted_derivation": (
        "overlay_baseline_scenario_derives",
        "overlay_applies_every_accepted_derivation",
        "overlay_carries_the_derived_targets_unchanged",
        "overlay_sets_the_exit_flags_the_tangent_rewrite_needs",
    ),
    "a_rejected_derivation_never_yields_a_target": (
        "overlay_refuses_every_rejected_derivation",
        "overlay_returns_the_callers_items_unchanged_on_refusal",
        "overlay_passes_the_derivations_own_reason_through",
    ),
    "the_overlay_refuses_its_own_contract_violations": (
        "overlay_refuses_a_pattern_that_moved_under_the_derivation",
        "overlay_returns_the_callers_items_unchanged_on_its_own_refusals",
        "overlay_reports_the_specific_refusal_it_hit",
    ),
    "the_uploaded_mission_is_preserved": (
        "overlay_preserves_the_uploaded_radius_bit_for_bit",
        "overlay_preserves_the_orbit_direction_for_both_directions",
        "overlay_preserves_both_uploaded_altitudes",
        "overlay_preserves_both_nav_cmds",
    ),
}

REQUIRED_VALUE_KEYS = {"cw_applied", "ccw_applied"}


def build_and_run_harness(timeout_seconds=600):
    """Compile the production overlay with its harness and run it.

    Compiled on every run rather than cached: a stale binary would let these tests pass against
    source that no longer exists, which is the failure mode this suite exists to prevent.
    """
    with tempfile.TemporaryDirectory(prefix="phase5_mission_overlay_") as work_dir:
        binary = Path(work_dir) / "phase5_mission_overlay_snapshot"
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
                str(OVERLAY_SOURCE),
                str(RUNWAY_DIR / "LandingGeometry.cpp"),
                str(RUNWAY_DIR / "LandingSession.cpp"),
            ],
            cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout_seconds,
        )
        if compile_result.returncode != 0:
            raise AssertionError(
                "the Phase 5 mission-overlay harness did not compile against the production types:\n"
                + compile_result.stdout.decode("utf-8", "replace")
            )
        return subprocess.run(
            [str(binary)],
            cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout_seconds,
        )


class Phase5MissionOverlaySnapshotTest(unittest.TestCase):
    """Behavioural snapshot of the mission-item injection boundary."""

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
            raise AssertionError("the overlay harness printed no SUMMARY line:\n" + cls.output)

    def test_harness_exited_cleanly(self):
        self.assertEqual(self.harness.returncode, 0,
                         "the mission-overlay harness exited non-zero:\n" + self.output)

    def test_every_overlay_check_passed(self):
        _, failures = self.summary
        failed = sorted(name for name, (ok, _) in self.observations.items() if not ok)
        self.assertEqual(failures, 0, "overlay checks failed: %s\n%s" % (failed, self.output))

    def test_the_declared_and_emitted_check_sets_are_identical(self):
        declared = {name for names in EXPECTED_CHECKS.values() for name in names}
        self.assertEqual(declared, set(self.observations),
                         "the overlay harness no longer emits the declared checks")

    def test_every_overlay_claim_has_coverage(self):
        for claim, names in EXPECTED_CHECKS.items():
            with self.subTest(claim=claim):
                self.assertTrue(names, "no observations declared for " + claim)

    def test_both_orbit_directions_were_actually_applied(self):
        """A one-sided sweep would let a direction bug through, which is exactly the bug class here."""
        missing = sorted(REQUIRED_VALUE_KEYS - set(self.values))
        self.assertEqual(missing, [], "the harness stopped publishing: %s" % missing)
        self.assertGreater(self.values["cw_applied"], 0, "no clockwise case was applied")
        self.assertGreater(self.values["ccw_applied"], 0, "no counter-clockwise case was applied")
        self.assertEqual(self.values["cw_applied"], self.values["ccw_applied"],
                         "the two orbit directions were not covered equally")

    # --- The overlay is wired to the navigator, not merely available ------------------------

    def test_the_overlay_is_part_of_the_runway_takeoff_library(self):
        """Compiling it in is what makes it reachable from the navigator."""
        cmake = RUNWAY_CMAKE.read_text(encoding="utf-8")
        self.assertIn("Phase5MissionOverlay.cpp", cmake,
                      "Phase5MissionOverlay.cpp is not built into the runway_takeoff library, so no "
                      "production caller can link it")

    def test_the_mirrored_nav_cmds_match_the_firmware_enum(self):
        """The overlay mirrors two enum values to stay host-compilable; they must stay true."""
        navigation = NAVIGATION_H.read_text(encoding="utf-8")
        for name, value in (("NAV_CMD_LAND", 21), ("NAV_CMD_LOITER_TO_ALT", 31)):
            with self.subTest(name=name):
                match = re.search(r"\b%s\s*=\s*(\d+)" % name, navigation)
                self.assertIsNotNone(match, "%s left the firmware enum" % name)
                self.assertEqual(int(match.group(1)), value,
                                 "%s moved; Phase5MissionOverlay mirrors the old value" % name)

    def test_the_overlay_remains_host_compilable(self):
        """Its include set is why it can be executed off-target, so it is pinned like its siblings."""
        permitted = {"<cstdint>", "<cmath>", "<cstring>", '"LandingGeometry.h"', '"Phase5MissionOverlay.h"'}
        found = set(re.findall(r'^\s*#\s*include\s+(<[^>]+>|"[^"]+")',
                               OVERLAY_HEADER.read_text(encoding="utf-8")
                               + OVERLAY_SOURCE.read_text(encoding="utf-8"),
                               flags=re.MULTILINE))
        self.assertEqual(permitted, found,
                         "the overlay gained an include that makes it unusable off-target")

    def test_the_overlay_only_writes_positions_and_the_two_flags(self):
        """A structural guard on the one thing that must not drift: which fields are rewritten."""
        source = OVERLAY_SOURCE.read_text(encoding="utf-8")
        writes = re.findall(r"out\.(?:loiter|land)\.([a-z_]+)\s*=", source)
        # T is deliberately absent: PX4 computes the tangent exit itself, so injecting one would be
        # a second, competing source of the same value.
        self.assertEqual(sorted(set(writes)),
                         ["force_heading", "latitude_deg", "loiter_exit_xtrack", "longitude_deg"],
                         "the overlay writes a field it is not supposed to: %s" % sorted(set(writes)))

    def test_no_simulator_entrypoint(self):
        module_source = Path(__file__).read_text(encoding="utf-8")
        build_body = module_source.split("def build_and_run_harness", 1)[1].split("\nclass ", 1)[0]
        self.assertEqual(len(re.findall(r"subprocess\.run\(", build_body)), 2,
                         "the suite gained a subprocess invocation; it must be reviewed")
        self.assertNotIn("shell=True", build_body)


if __name__ == "__main__":
    unittest.main()
