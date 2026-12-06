"""Phase 5 native-conformance tests for the effective landing-geometry derivation.

The snapshot suite next to this module proves the *derivation* is internally coherent: it rebuilds
`t`, `F`, `T` and `C` from the emitted inputs in Python and compares them against the emitted
outputs. Valuable, but it shares one weakness with the production code: both were written from the
same reading of PX4. A misreading that is self-consistent stays invisible.

This module removes that weakness by executing PX4's *own* expressions. It compiles the real
`lib/geo/geo.cpp` from the firmware tree together with
`phase5_landing_geometry_native_conformance_harness.cpp`, which reimplements, verbatim, the four
firmware expressions the derived geometry has to agree with:

  * the tangent rewrite in `MissionBlock::is_mission_item_reached_or_completed()`
    (`navigator/mission_block.cpp`), including the `counter_clockwise ? += : -=` branch and the
    `min(|R| / range, 1)` clamp;
  * the exit-course reachability gate, `dist_current_next > 1.05f * loiter_radius`;
  * the glide-slope cap in `FixedWingModeManager::initializeAutoLanding()`,
    `max_glide_slope = tanf(radians(FW_LND_ANG))`, and the silent approach rescale it performs when
    the flown slope exceeds that cap;
  * `get_distance_to_next_waypoint` / `get_bearing_to_next_waypoint` /
    `waypoint_from_heading_and_distance`, which are *called*, not mirrored, from `lib/geo/geo.cpp`.

The claim under test is therefore not "the derivation agrees with itself" but "the derivation
agrees with the firmware". The harness also converts the derived WGS84 targets back through the
firmware's own geodesy, so a frame or sign error in the local construction surfaces as metres of
miss rather than cancelling out.

This module must never start a simulator: it compiles and runs host code only.
"""

import math
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"
TEST_DIR = Path(__file__).resolve().parent

RUNWAY_DIR = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "runway_takeoff"
GEO_SOURCE = PX4_DIR / "src" / "lib" / "geo" / "geo.cpp"
HARNESS_SOURCE = TEST_DIR / "phase5_landing_geometry_native_conformance_harness.cpp"
MISSION_BLOCK = PX4_DIR / "src" / "modules" / "navigator" / "mission_block.cpp"
FW_MODE_MANAGER = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.cpp"

CHECK_LINE = re.compile(r"^CHECK (?P<name>\S+) (?P<verdict>PASS|FAIL)(?: (?P<detail>.*))?$")
SUMMARY_LINE = re.compile(r"^SUMMARY checks=(?P<checks>\d+) failures=(?P<failures>\d+)$")
VALUE_LINE = re.compile(r"^VALUE (?P<name>\S+) (?P<value>\S+)$")
CONFORMANCE_LINE = re.compile(r"^CONFORMANCE (?P<body>.*)$")

# `geo.h` transitively includes `px4_platform_common/defines.h`, which includes the *generated*
# `px4_boardconfig.h`. That file only exists after a firmware build, and the whole point of this
# module is to run without one, so the single macro `defines.h` actually needs is supplied by a stub
# written into the temporary build directory. Nothing else about the build is synthetic: the
# production `geo.cpp` is compiled unmodified.
BOARDCONFIG_STUB = "#define CONFIG_PLATFORM_POSIX 1\n"

# Observations the harness must make, grouped by the claim each one settles. The union is asserted
# against what the harness actually emitted, so deleting or renaming a check fails here rather than
# silently shrinking coverage.
EXPECTED_CHECKS = {
    "native_geometry_agrees_with_the_firmware_tangent_rewrite": (
        "native_exit_course_gate_is_reachable_for_both_directions",
        "native_tangent_rewrite_reproduces_derived_tangent_clockwise",
        "native_tangent_rewrite_reproduces_derived_tangent_counter_clockwise",
        "native_tangent_rewrite_direction_branch_is_load_bearing",
    ),
    "native_land_activation_carries_the_derived_tangent_and_target": (
        "native_land_activation_previous_is_tangent_and_current_is_land",
        "native_exit_course_equals_the_derived_approach_bearing",
    ),
    "native_landing_guidance_accepts_the_derived_glide_slope_without_rescaling": (
        "native_glide_slope_cap_does_not_trigger_the_approach_rescale",
        "derived_glide_slope_stays_below_the_native_cap_by_the_documented_margin",
    ),
    "native_contract_rejections_refuse_rather_than_repair": (
        "native_contract_rejections_refuse_rather_than_rescale",
    ),
}

REQUIRED_VALUE_KEYS = {
    "worst_typical_cw_m",
    "worst_far_cw_m",
    "worst_typical_ccw_m",
    "worst_far_ccw_m",
    "exit_course_residual_rad",
    "gate_margin_m",
    "direction_separation_m",
    "slope_over_cap",
    "planned_margin_deg",
    "worst_previous_vs_tangent_m",
    "worst_current_vs_land_m",
    "far_approach_length_m",
}

# The heading and altitude sweep the harness runs, restated so the test can assert the sweep was
# actually executed rather than one lucky configuration.
EXPECTED_HEADING_COUNT = 9
EXPECTED_ALTITUDE_COUNT = 2


def _build_dir():
    return tempfile.TemporaryDirectory(prefix="phase5_landing_geometry_native_")


def build_and_run_harness(timeout_seconds=900):
    """Compile the production geodesy with the native-conformance harness and run it.

    Compiled on every run rather than cached: a stale binary would let these tests pass against
    firmware source that no longer exists, which is the failure mode the suite exists to prevent.
    """
    work_dir = _build_dir()
    include_dir = Path(work_dir.name) / "stub"
    include_dir.mkdir()
    (include_dir / "px4_boardconfig.h").write_text(BOARDCONFIG_STUB, encoding="utf-8")

    binary = Path(work_dir.name) / "phase5_landing_geometry_native_conformance"
    compile_result = subprocess.run(
        [
            "g++",
            "-std=gnu++17",
            "-O1",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-I", str(PX4_DIR / "src"),
            "-I", str(PX4_DIR / "src" / "lib"),
            "-I", str(PX4_DIR / "src" / "lib" / "matrix"),
            "-I", str(PX4_DIR / "src" / "lib" / "geo"),
            "-I", str(PX4_DIR / "platforms" / "common" / "include"),
            "-I", str(include_dir),
            "-I", str(RUNWAY_DIR),
            "-o", str(binary),
            str(HARNESS_SOURCE),
            str(GEO_SOURCE),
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
            "the Phase 5 native-conformance harness did not compile against the firmware geodesy:\n"
            + compile_result.stdout.decode("utf-8", "replace")
        )

    run_result = subprocess.run(
        [str(binary)],
        cwd=str(REPO_ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=timeout_seconds,
    )
    run_result.work_dir = work_dir  # keep the temporary directory alive with the result
    return run_result


class Phase5LandingGeometryNativeConformanceTest(unittest.TestCase):
    """Executes the firmware's own expressions against the derived geometry."""

    @classmethod
    def setUpClass(cls):
        cls.harness = build_and_run_harness()
        cls.output = cls.harness.stdout.decode("utf-8", "replace")
        cls.observations = {}
        cls.values = {}
        cls.summary = None
        cls.conformance = {}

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
            match = CONFORMANCE_LINE.match(stripped)
            if match:
                for pair in match.group("body").split():
                    if "=" in pair:
                        key, _, value = pair.partition("=")
                        cls.conformance[key] = value
                continue
            match = SUMMARY_LINE.match(stripped)
            if match:
                cls.summary = (int(match.group("checks")), int(match.group("failures")))

        if cls.summary is None:
            raise AssertionError("the conformance harness printed no SUMMARY line:\n" + cls.output)

    def test_harness_exited_cleanly(self):
        self.assertEqual(self.harness.returncode, 0,
                         "the native-conformance harness exited non-zero:\n" + self.output)

    def test_every_native_check_passed(self):
        checks, failures = self.summary
        failed = sorted(name for name, (ok, _) in self.observations.items() if not ok)
        self.assertEqual(failures, 0, "native-conformance checks failed: %s\n%s" % (failed, self.output))
        self.assertEqual(checks, len(self.observations),
                         "SUMMARY counted a different number of checks than were reported")

    def test_the_declared_and_emitted_check_sets_are_identical(self):
        declared = {name for names in EXPECTED_CHECKS.values() for name in names}
        self.assertEqual(declared, set(self.observations),
                         "the native-conformance harness no longer emits the declared checks")

    def test_every_native_claim_has_coverage(self):
        for claim, names in EXPECTED_CHECKS.items():
            with self.subTest(claim=claim):
                self.assertTrue(names, "no observations declared for " + claim)

    def test_the_sweep_covered_all_headings_and_altitudes(self):
        self.assertEqual(int(self.conformance.get("headings", -1)), EXPECTED_HEADING_COUNT,
                         "the tangent-reproduction sweep did not cover every declared heading")
        self.assertEqual(int(self.conformance.get("altitudes", -1)), EXPECTED_ALTITUDE_COUNT,
                         "the tangent-reproduction sweep did not cover every declared altitude")

    def test_the_harness_published_every_value_the_assertions_need(self):
        missing = sorted(REQUIRED_VALUE_KEYS - set(self.values))
        self.assertEqual(missing, [], "the harness stopped publishing values: %s" % missing)

    # --- The derivation agrees with the firmware, measured --------------------------------

    def test_derived_tangent_is_reproduced_by_the_native_rewrite_within_the_declared_tolerance(self):
        """The firmest claim in the suite: PX4's own tangent formula lands on the derived T.

        Tolerance is read from the harness, not restated here, so the number in the evidence line is
        the number this assertion used.
        """
        tolerance = float(self.conformance["tolerance_m"])
        self.assertGreater(tolerance, 0.0, "the harness declared no tolerance")
        for key, label in (
            ("worst_typical_cw_m", "clockwise, typical approach length"),
            ("worst_far_cw_m", "clockwise, maximum approach length"),
            ("worst_typical_ccw_m", "counter-clockwise, typical approach length"),
            ("worst_far_ccw_m", "counter-clockwise, maximum approach length"),
        ):
            with self.subTest(case=label):
                self.assertLessEqual(
                    self.values[key], tolerance,
                    "the native tangent rewrite missed the derived T by %.9f m (%s), tolerance %.9f m"
                    % (self.values[key], label, tolerance),
                )

    def test_native_land_activation_places_previous_at_the_derived_tangent(self):
        tolerance = float(self.conformance["tolerance_m"])
        self.assertLessEqual(
            self.values["worst_previous_vs_tangent_m"], tolerance,
            "on LAND activation the native `previous` setpoint is not the derived tangent point",
        )

    def test_native_land_activation_places_current_at_the_derived_land_target(self):
        tolerance = float(self.conformance["tolerance_m"])
        self.assertLessEqual(
            self.values["worst_current_vs_land_m"], tolerance,
            "on LAND activation the native `current` setpoint is not the derived LAND target",
        )

    def test_native_exit_course_equals_the_derived_approach_course(self):
        """Guards the frame, not the precision: the firmware bearing must match psi to float noise.

        The firmware returns a true great-circle bearing while the derivation works in an azimuthal
        equidistant grid, so meridian convergence is removed before comparing. The residual is
        asserted against the derivation's own documented course tolerance.
        """
        residual = self.values["exit_course_residual_rad"]
        self.assertLess(residual, 1.0e-5,
                        "the native exit course disagrees with the derived approach course by %.3e rad"
                        % residual)

    def test_native_exit_course_gate_passes_with_room_to_spare(self):
        self.assertGreater(self.values["gate_margin_m"], 0.0,
                           "the derived geometry sits at or below the native exit-course gate")

    def test_the_two_loiter_directions_produce_different_native_tangents(self):
        """A branch that never separates is a branch that is not being exercised."""
        self.assertGreater(self.values["direction_separation_m"], 1.0,
                           "the native direction branch did not move the tangent point")

    def test_native_landing_guidance_never_rescales_the_derived_approach(self):
        """`initializeAutoLanding()` silently shortens an over-steep approach; it must not fire."""
        self.assertLess(self.values["slope_over_cap"], 1.0,
                        "the derived glide slope meets or exceeds the native cap, so PX4 would "
                        "silently rescale the approach away from the derived tangent point")

    def test_the_derived_slope_sits_below_the_native_cap_by_the_documented_margin(self):
        self.assertAlmostEqual(
            self.values["planned_margin_deg"], 0.5, places=6,
            msg="the glide-slope margin the header documents is not the margin that was applied",
        )

    # --- The harness is anchored to the firmware it claims to mirror -----------------------

    def test_the_harness_mirrors_the_constants_the_firmware_actually_uses(self):
        mission_block = MISSION_BLOCK.read_text(encoding="utf-8")
        self.assertIn("1.05f", mission_block,
                      "the firmware no longer gates the exit course at 1.05 x the loiter radius")
        # `kCosineExitCourseThreshold` lives in mission_block.h as a literal with the angle in a
        # comment; the harness mirror is only valid while that literal still means cos(5 deg).
        mission_block_h = (PX4_DIR / "src" / "modules" / "navigator" / "mission_block.h").read_text(
            encoding="utf-8")
        self.assertIn("kCosineExitCourseThreshold = 0.99619f", mission_block_h.replace("  ", " "),
                      "the firmware exit-course cosine threshold moved; the harness mirror is stale")
        self.assertIn("cos(5", mission_block_h,
                      "the exit-course threshold no longer documents itself as cos(5 deg)")

    def test_the_firmware_still_rewrites_the_tangent_the_way_the_harness_assumes(self):
        """Pins the four firmware lines the harness reimplements, so a refactor cannot pass silently."""
        mission_block = MISSION_BLOCK.read_text(encoding="utf-8")
        for fragment, why in (
            ("bearing += inner_angle", "the counter-clockwise tangent branch"),
            ("bearing -= inner_angle", "the clockwise tangent branch"),
            ("math::min(fabsf(curr_sp.loiter_radius / range), 1.0f)",
             "the tangent ratio clamp"),
            ("waypoint_from_heading_and_distance(curr_sp.lat, curr_sp.lon",
             "the tangent point construction"),
            ("curr_sp.loiter_direction_counter_clockwise", "the orbit direction source"),
            ("_mission_item.loiter_exit_xtrack", "the branch guard around the whole rewrite"),
        ):
            with self.subTest(fragment=fragment):
                self.assertIn(fragment, mission_block,
                              "mission_block.cpp no longer contains %s; the native-conformance "
                              "harness is mirroring a firmware that moved" % why)

    def test_the_firmware_still_rescales_the_approach_the_way_the_harness_assumes(self):
        manager = FW_MODE_MANAGER.read_text(encoding="utf-8")
        self.assertIn("max_glide_slope = tanf(math::radians(_param_fw_lnd_ang.get()))", manager,
                      "the native glide-slope cap moved; the harness mirror is stale")

    def test_the_harness_calls_the_production_geodesy_rather_than_mirroring_it(self):
        """The strongest structural claim here: `geo.cpp` is compiled in, not reimplemented."""
        harness = HARNESS_SOURCE.read_text(encoding="utf-8")
        for symbol in ("get_distance_to_next_waypoint", "get_bearing_to_next_waypoint",
                       "waypoint_from_heading_and_distance"):
            with self.subTest(symbol=symbol):
                self.assertIn(symbol, harness,
                              "the harness stopped exercising the production geodesy")
        self.assertGreater(GEO_SOURCE.stat().st_size, 0, "the firmware geodesy source is missing")

    def test_the_only_synthetic_part_of_the_build_is_the_boardconfig_stub(self):
        """The stub is why this suite runs without a firmware build, so it is pinned and bounded.

        `geo.h` reaches `px4_boardconfig.h` through `px4_platform_common/defines.h`; that header is
        *generated* by a firmware build. The stub stands in for it. If `defines.h` ever needs more
        than the platform macro, the compile fails loudly in `setUpClass` rather than silently
        testing a different platform, so the stub is asserted to stay minimal and to be the only
        file this module writes into the build directory.
        """
        self.assertEqual(BOARDCONFIG_STUB, "#define CONFIG_PLATFORM_POSIX 1\n",
                         "the stub grew beyond the single macro it exists to supply")
        module_source = Path(__file__).read_text(encoding="utf-8")
        build_body = module_source.split("def build_and_run_harness", 1)[1].split("\nclass ", 1)[0]
        # Stated positively so it cannot be satisfied by an absence: the build writes exactly one
        # file, and that file is the stub, inside the temporary directory.
        write_calls = [line.strip() for line in build_body.splitlines() if ".write_text(" in line]
        self.assertEqual(len(write_calls), 1,
                         "the build writes more than one file: %s" % write_calls)
        self.assertIn('include_dir / "px4_boardconfig.h"', write_calls[0],
                      "the build wrote something other than the boardconfig stub: %s" % write_calls[0])
        self.assertIn("tempfile.TemporaryDirectory", module_source,
                      "the stub is no longer written into a throwaway directory")
        self.assertIn("include_dir = Path(work_dir.name)", build_body,
                      "the stub moved out of the throwaway directory and into the tree")
        self.assertTrue((PX4_DIR / "src" / "lib" / "geo").is_dir(),
                        "the firmware geodesy directory moved")
        self.assertTrue((PX4_DIR / "src" / "lib" / "geo" / "geo.h").exists(),
                        "the firmware geodesy header is missing")
        for path in (HARNESS_SOURCE, GEO_SOURCE):
            with self.subTest(path=path.name):
                self.assertTrue(path.exists(), "%s is missing" % path)
        # `defines.h` is the include that pulls the generated header in; pinning it keeps the
        # explanation above honest rather than folkloric.
        defines = PX4_DIR / "platforms" / "common" / "include" / "px4_platform_common" / "defines.h"
        self.assertIn("px4_boardconfig.h", defines.read_text(encoding="utf-8"),
                      "the stub is no longer needed, or is needed somewhere else")

    def test_this_suite_only_compiles_and_runs_host_code(self):
        """The build recipe is the whole entry surface, so it is what gets pinned.

        A source-text scan for simulator words would be vacuous here -- this module's own docstring
        and this list would match themselves. `scripts/verify_phase5.py` already enforces the
        no-SITL boundary across every registered entrypoint, so the check that belongs *here* is
        that the one command this suite runs is a host compiler and a host binary.
        """
        module_source = Path(__file__).read_text(encoding="utf-8")
        run_body = module_source.split("def build_and_run_harness", 1)[1].split("\nclass ", 1)[0]
        invocations = re.findall(r'"g\+\+"|\bsubprocess\.run\b|\[str\(binary\)\]', run_body)
        self.assertIn('"g++"', run_body, "the suite no longer compiles with a host compiler")
        self.assertEqual(len(re.findall(r"subprocess\.run\(", run_body)), 2,
                         "the suite gained a third subprocess invocation; it must be reviewed")
        self.assertEqual(invocations.count("[str(binary)]"), 1,
                         "the suite no longer runs exactly one host binary")
        self.assertNotIn("shell=True", run_body, "a shell would widen what this suite can launch")


if __name__ == "__main__":
    unittest.main()
