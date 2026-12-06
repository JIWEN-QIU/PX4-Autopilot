"""Phase 5 snapshot tests for the effective landing-geometry derivation.

`LandingGeometry` answers one question for the rest of Phase 5: *given where the vehicle actually was
before Arm (A), where and pointing which way it was at the accepted Phase 3 handoff (P, psi), and
the landing pattern the operator uploaded, what effective native PX4 loiter / tangent-exit /
approach / LAND sequence reproduces the handoff runway heading?* Everything downstream consumes the
derived `C`, `T` and `F`, so a sign error here is a sign error in the flown path.

Coverage is behavioural. `phase5_landing_geometry_snapshot_harness.cpp` is compiled by this module
together with the production `runway_takeoff/LandingGeometry.cpp` and `LandingSession.cpp`, and the
resulting binary exercises the real projection, glide-slope, tangent, runway, clearance and pattern
policy on the host. The type is deliberately free of PX4 headers so it can be executed this way
rather than only grepped. Textual assertions are used for the wiring and for the constants the type
mirrors out of PX4, which cannot be executed without a full build — this module must never start a
simulator.

Two checks here are structurally independent of the harness rather than restatements of it:

* `test_projection_chain_is_reproduced_from_A_P_and_yaw_in_a_second_implementation` rebuilds
  `t = (P-A).d`, `F = P - t.d`, `T = F - L.d` and `C = T + s.R.n` from the *inputs* the harness
  emitted, in Python, and compares against the *outputs* it emitted. Scenarios placed on the runway
  validate the production code against expectations that were constructed independently of its
  formulas; this catches the remaining failure mode, a transcription error that is self-consistent
  inside one language.
* `test_approach_course_is_independently_recomputed_from_the_emitted_endpoints` runs the great-circle
  initial-bearing formula from `lib/geo/geo.cpp` against the emitted tangent and land WGS84 pairs,
  which is a different formulation of the approach course than the local dot-product construction,
  and checks the residual against the tolerance the header documents.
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
GEOMETRY_SOURCE = RUNWAY_DIR / "LandingGeometry.cpp"
GEOMETRY_HEADER = RUNWAY_DIR / "LandingGeometry.h"
SESSION_SOURCE = RUNWAY_DIR / "LandingSession.cpp"
RUNWAY_CMAKE = RUNWAY_DIR / "CMakeLists.txt"
HARNESS_SOURCE = TEST_DIR / "phase5_landing_geometry_snapshot_harness.cpp"

GEO_HEADER = PX4_DIR / "src" / "lib" / "geo" / "geo.h"
MISSION_BLOCK = PX4_DIR / "src" / "modules" / "navigator" / "mission_block.cpp"
FEASIBILITY_CHECKER = PX4_DIR / "src" / "modules" / "navigator" / "MissionFeasibility" / "FeasibilityChecker.cpp"
FW_MODE_MANAGER_PARAMS = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "fw_mode_manager_params.c"

# Observations the harness must make, grouped by the acceptance criterion each one answers. The
# union is asserted to equal what the harness actually emitted, so deleting or renaming a check
# fails here rather than silently shrinking the coverage.
EXPECTED_CHECKS = {
    "criterion_1_A_P_and_yaw_produce_t_and_F_in_one_north_east_frame": (
        "baseline_scenario_derives_valid",
        "criterion1_along_track_is_projection",
        "criterion1_land_target_is_perpendicular_projection",
        "criterion1_land_target_is_behind_handoff",
        "criterion1_perpendicular_offset_is_zero",
        "criterion1_course_matches_handoff_yaw",
        "criterion1_convergence_is_reported_and_explains_raw_course",
    ),
    "criterion_2_headings_wrap_directions_radius_altitudes_and_native_tangent": (
        "criterion2_cardinal_headings",
        "criterion2_oblique_headings",
        "criterion2_measured_course_residual_within_documented_bound",
        "criterion2_yaw_wrap_above_two_pi",
        "criterion2_yaw_wrap_below_minus_two_pi",
        "criterion2_both_loiter_directions_valid",
        "criterion2_loiter_direction_sign_mirrors_center",
        "criterion2_tangent_at_radius_from_center",
        "criterion2_exit_course_is_tangent_to_orbit",
        "criterion2_native_tangent_sign_matches_direction",
        "criterion2_wrong_direction_native_tangent_differs",
        "criterion2_preserved_radius_altitudes_and_indices",
        "criterion2_approach_length_satisfies_glide_slope",
        "criterion2_loiter_range_identity",
        "criterion2_native_exit_course_reachable",
        "glide_slope_bound_matches_native_semantics",
        "rollout_available_matches_rectangle_geometry",
    ),
    "criterion_3_infeasible_or_invalid_inputs_are_rejected": (
        "criterion3_reject_projection_not_backward",
        "criterion3_reject_projection_too_short",
        "criterion3_accept_projection_at_minimum_separation",
        "criterion3_reject_session_invalid",
        "criterion3_reject_session_without_boot_identity",
        "criterion3_reject_missing_pre_arm_capture",
        "criterion3_reject_missing_handoff_capture",
        "criterion3_reject_stale_handoff",
        "criterion3_reject_future_stamped_handoff",
        "criterion3_reject_mismatched_origins",
        "criterion3_reject_capture_from_another_frame",
        "criterion3_reject_infeasible_tangent",
        "criterion3_reject_glide_slope_bound_below_range",
        "criterion3_reject_glide_slope_bound_above_range",
        "criterion3_reject_glide_slope_bound_absent",
        "criterion3_reject_negative_glide_slope_margin",
        "criterion3_reject_glide_slope_margin_swallowing_bound",
        "criterion3_reject_insufficient_approach_distance",
        "criterion3_reject_insufficient_rollout",
        "criterion3_reject_non_finite_capture",
        "criterion3_reject_non_finite_heading",
    ),
    "criterion_4_runway_pattern_and_clearance_inputs_are_checked_not_assumed": (
        "criterion4_reject_runway_absent",
        "criterion4_reject_runway_zero_length",
        "criterion4_reject_runway_negative_width",
        "criterion4_reject_runway_absent_anchor",
        "criterion4_reject_runway_impossible_latitude",
        "criterion4_reject_negative_runway_margin",
        "criterion4_reject_margin_swallowing_runway",
        "criterion4_reject_rollout_requirement_absent",
        "criterion4_reject_pre_arm_outside_runway",
        "criterion4_reject_handoff_outside_runway",
        "criterion4_reject_land_target_outside_runway",
        "criterion4_reject_capture_inside_safety_margin",
        "criterion4_reject_heading_not_parallel_to_runway",
        "criterion4_accept_reciprocal_approach_direction",
        "criterion4_reject_clearance_absent",
        "criterion4_reject_clearance_elevation_absent",
        "criterion4_reject_negative_required_clearance",
        "criterion4_reject_touchdown_zone_covering_approach",
        "criterion4_reject_clearance_violated",
        "criterion4_accept_clearance_at_margin",
        "criterion4_reject_pattern_absent",
        "criterion4_reject_mission_index_gap",
        "criterion4_reject_predecessor_unsupported",
        "criterion4_reject_loiter_exit_xtrack_disabled",
        "criterion4_reject_force_heading_disabled",
        "criterion4_reject_zero_loiter_radius",
        "criterion4_reject_absent_loiter_radius",
        "criterion4_reject_level_altitudes",
        "criterion4_reject_inverted_altitudes",
    ),
    "rejection_surface_is_operator_visible_and_publishes_no_target": (
        "reasons_have_operator_visible_tokens_and_text",
        "reason_tokens_and_text_are_distinct",
        "unknown_reason_has_fallback",
        "rejections_publish_no_target",
    ),
}

CHECK_LINE = re.compile(r"^CHECK (?P<name>\S+) (?P<verdict>PASS|FAIL)(?: (?P<detail>.*))?$")
SUMMARY_LINE = re.compile(r"^SUMMARY checks=(?P<checks>\d+) failures=(?P<failures>\d+)$")
VALUE_LINE = re.compile(r"^VALUE (?P<name>\S+) (?P<value>\S+)$")

# The one legal include set for the derivable type. This is not style: the header being free of PX4
# headers is what makes the harness above executable at all, and it is what keeps the derivation
# reviewable outside a firmware build. Adding `geo.h` or a uORB header here silently converts every
# behavioural test in this module into a test that can no longer run.
PERMITTED_HEADER_INCLUDES = {"<cmath>", "<cstdint>", '"LandingSession.h"'}
# `<cstring>` is there for `std::memcpy`, and only for it: `originEquals()` compares the bit patterns
# of two stored doubles rather than the doubles, because the firmware builds with `-Wfloat-equal` and
# rejects the direct form. `<cstring>` is a freestanding-enough header for the host harnesses this
# module runs, so it does not widen the set of things the derivation depends on.
PERMITTED_SOURCE_INCLUDES = {"<cmath>", "<cstring>", '"LandingGeometry.h"'}

# Tokens that would mean the geometry type had grown a way to act on the vehicle rather than
# describe it. The approved scope for this child task is geometry only: no second landing
# controller, no centerline tracking, no airborne decrab, no rollout/disarm/throttle behaviour.
FORBIDDEN_CODE_TOKENS = (
    "uORB",
    "orb_",
    "publish",
    "hrt_",
    "px4_task_spawn",
    "matrix::",
    "actuator_controls",
    "manual_control",
    "vehicle_command",
    "vehicle_status",
    "throttle",
    "rudder",
    "centerline",
    "decrab",
    "LANDING_GEAR",
)

# Tolerances for the Python-side recomputation. The chain is pure double arithmetic over the exact
# inputs the harness emitted, so a correct transcription agrees to a few ulp; 1e-9 m is a metre-scale
# bound that still cannot absorb a real formula error, whose smallest plausible size here is one
# float32 capture quantum (~1e-5 m).
RECOMPUTED_CHAIN_TOLERANCE_M = 1.0e-9
RECOMPUTED_RANGE_TOLERANCE_M = 1.0e-9
# The approach course is recomputed through the WGS84 great-circle bearing while the production
# derivation builds it in the local plane; the difference between the two is the azimuthal
# equidistant projection's chord-versus-great-circle residual, which the header documents as
# `course_tolerance_rad` (1e-5 rad) and the harness separately measures under 1e-7 rad.
RECOMPUTED_COURSE_TOLERANCE_RAD = 1.0e-9

# Input keys the Python recomputation consumes. Asserted present so a harness that stopped emitting
# one fails loudly instead of skipping the derivation.
REQUIRED_VALUE_KEYS = (
    "heading_rad",
    "pre_arm_north_m",
    "pre_arm_east_m",
    "handoff_north_m",
    "handoff_east_m",
    "loiter_radius_m",
    "loiter_counter_clockwise",
    "loiter_altitude_m",
    "land_altitude_m",
    "fw_lnd_ang_deg",
    "glide_slope_margin_deg",
    "along_track_m",
    "approach_length_m",
    "land_north_m",
    "land_east_m",
    "tangent_north_m",
    "tangent_east_m",
    "center_north_m",
    "center_east_m",
    "loiter_range_m",
    "approach_bearing_rad",
    "course_error_rad",
    "meridian_convergence_rad",
    "origin_latitude_deg",
    "origin_longitude_deg",
    "land_latitude_deg",
    "land_longitude_deg",
    "tangent_latitude_deg",
    "tangent_longitude_deg",
    "ccw_center_north_m",
    "ccw_center_east_m",
    "ccw_tangent_north_m",
    "ccw_tangent_east_m",
)


def _strip_comments(text):
    """Remove C and C++ comments so a token scan sees code rather than prose about code."""
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.DOTALL)
    return re.sub(r"//[^\n]*", " ", text)


def _includes(text):
    """Every `#include` argument in a translation unit, in source order."""
    return re.findall(r'^\s*#\s*include\s+(?P<target><[^>]+>|"[^"]+")', text, flags=re.MULTILINE)


def _limit_default(name):
    """The declared default of one `Limits` field, as a float."""
    match = re.search(r"double\s+" + re.escape(name) + r"\s*\{(?P<value>[^}]+)\}",
                      GEOMETRY_HEADER.read_text(encoding="utf-8"))
    if match is None:
        raise AssertionError("LandingGeometry::Limits declares no default for " + name)
    return float(match.group("value"))


def _px4_constant(path, name):
    """The numeric value of one `static constexpr double` in a PX4 header."""
    match = re.search(re.escape(name) + r"\s*=\s*(?P<value>[0-9.eE+-]+)",
                      path.read_text(encoding="utf-8"))
    if match is None:
        raise AssertionError("no constant named " + name + " in " + str(path))
    return float(match.group("value"))


def _wrap_pi(angle):
    """Match `std::remainder` in the C++ and PX4's `wrap_pi`."""
    return math.remainder(angle, 2.0 * math.pi)


def _radians(degrees):
    return degrees * (math.pi / 180.0)


def _great_circle_bearing_rad(from_latitude_deg, from_longitude_deg, to_latitude_deg, to_longitude_deg):
    """The initial bearing from one WGS84 pair to another, as `lib/geo/geo.cpp` computes it."""
    from_lat_rad = _radians(from_latitude_deg)
    to_lat_rad = _radians(to_latitude_deg)
    cos_to_lat = math.cos(to_lat_rad)
    d_lon = _radians(to_longitude_deg - from_longitude_deg)

    y = math.sin(d_lon) * cos_to_lat
    x = math.cos(from_lat_rad) * math.sin(to_lat_rad) - math.sin(from_lat_rad) * cos_to_lat * math.cos(d_lon)
    return math.atan2(y, x)


def _recompute_chain(values):
    """Rebuild the whole derived chain from A, P, the yaw and the uploaded pattern, in Python.

    Deliberately written from the plan's definitions rather than ported from the C++: unit approach
    direction, along-track projection, perpendicular foot, glide-slope-length approach entrance and
    the orbit centre that puts the approach entrance on the circle.
    """
    for key in REQUIRED_VALUE_KEYS:
        if key not in values:
            raise AssertionError("the harness emitted no value for " + key)

    heading = values["heading_rad"]
    direction_north = math.cos(heading)
    direction_east = math.sin(heading)

    pre_arm_north, pre_arm_east = values["pre_arm_north_m"], values["pre_arm_east_m"]
    handoff_north, handoff_east = values["handoff_north_m"], values["handoff_east_m"]

    along_track = ((handoff_north - pre_arm_north) * direction_north
                   + (handoff_east - pre_arm_east) * direction_east)
    land_north = handoff_north - along_track * direction_north
    land_east = handoff_east - along_track * direction_east

    radius = values["loiter_radius_m"]
    counter_clockwise = values["loiter_counter_clockwise"] != 0.0
    height = values["loiter_altitude_m"] - values["land_altitude_m"]
    slope_bound_deg = values["fw_lnd_ang_deg"] - values["glide_slope_margin_deg"]
    approach_length = height / math.tan(_radians(slope_bound_deg))

    tangent_north = land_north - approach_length * direction_north
    tangent_east = land_east - approach_length * direction_east

    # `n` is the approach direction rotated +90 degrees in bearing: right of the approach.
    right_north, right_east = -direction_east, direction_north
    side = -1.0 if counter_clockwise else 1.0
    center_north = tangent_north + side * radius * right_north
    center_east = tangent_east + side * radius * right_east

    return {
        "along_track_m": along_track,
        "land_north_m": land_north,
        "land_east_m": land_east,
        "approach_length_m": approach_length,
        "tangent_north_m": tangent_north,
        "tangent_east_m": tangent_east,
        "center_north_m": center_north,
        "center_east_m": center_east,
        "loiter_range_m": math.hypot(land_north - center_north, land_east - center_east),
    }


def build_and_run_harness(timeout_seconds=600):
    """Compile the production geometry with the snapshot harness and return the raw result.

    Compiled on every run rather than cached: a stale binary would make the snapshot tests pass
    against source that no longer exists, which is the failure mode this suite exists to prevent.
    """
    with tempfile.TemporaryDirectory(prefix="phase5_landing_geometry_") as work_dir:
        binary = Path(work_dir) / "phase5_landing_geometry_snapshot"
        compile_result = subprocess.run(
            [
                "g++",
                "-std=gnu++17",
                "-O1",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-I",
                str(RUNWAY_DIR),
                "-o",
                str(binary),
                str(HARNESS_SOURCE),
                str(GEOMETRY_SOURCE),
                str(SESSION_SOURCE),
            ],
            cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout_seconds,
        )
        if compile_result.returncode != 0:
            raise AssertionError(
                "the Phase 5 landing-geometry harness did not compile against the production type:\n"
                + compile_result.stdout.decode("utf-8", "replace")
            )
        return subprocess.run(
            [str(binary)],
            cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout_seconds,
        )


class Phase5LandingGeometrySnapshotTest(unittest.TestCase):
    """Behavioural snapshot of the effective landing-geometry derivation."""

    @classmethod
    def setUpClass(cls):
        cls.harness = build_and_run_harness()
        cls.output = cls.harness.stdout.decode("utf-8", "replace")
        cls.observations = {}
        cls.summary = None
        cls.values = {}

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

    # -- the harness itself ------------------------------------------------------------------

    def test_snapshot_harness_ran_and_every_observation_passed(self):
        self.assertEqual(0, self.harness.returncode, "the snapshot harness reported a failure:\n" + self.output)
        self.assertIsNotNone(self.summary, "the snapshot harness printed no summary line:\n" + self.output)
        self.assertEqual(0, self.summary[1], "the snapshot harness recorded failures:\n" + self.output)

        failed = sorted(name for name, (passed, _) in self.observations.items() if not passed)
        self.assertEqual([], failed, "failed observations:\n" + self.output)

    def test_the_harness_observations_are_exactly_the_declared_phase5_coverage(self):
        expected = set()
        for names in EXPECTED_CHECKS.values():
            expected.update(names)

        self.assertEqual(len(expected), sum(len(names) for names in EXPECTED_CHECKS.values()),
                         "a check name is declared under more than one criterion")
        self.assertEqual(expected, set(self.observations),
                         "the harness observations and the declared Phase 5 coverage disagree")
        self.assertEqual(len(expected), self.summary[0],
                         "the harness ran a different number of observations than were declared")

    def test_every_criterion_has_snapshot_coverage(self):
        for criterion, names in EXPECTED_CHECKS.items():
            with self.subTest(criterion=criterion):
                self.assertTrue(names, "no observations declared for " + criterion)

    def test_the_harness_published_the_values_the_independent_recomputation_needs(self):
        """The value block is load-bearing for the two tests below, so its absence fails here."""
        self.assertIn("VALUES begin", self.output, "the harness published no value block")
        self.assertIn("VALUES end", self.output, "the harness published a truncated value block")
        missing = sorted(key for key in REQUIRED_VALUE_KEYS if key not in self.values)
        self.assertEqual([], missing, "the harness published no value for: " + ", ".join(missing))

    # -- acceptance criterion 1: one projection in one valid North-East frame -----------------
    #
    # The harness validates the production formulas against scenarios placed on the runway by
    # construction. These two tests ask the other question: does the same chain come out when it is
    # rebuilt from the inputs in a different implementation, in a different language.

    def test_projection_chain_is_reproduced_from_A_P_and_yaw_in_a_second_implementation(self):
        values = self.values
        recomputed = _recompute_chain(values)

        for key in ("along_track_m", "land_north_m", "land_east_m", "tangent_north_m", "tangent_east_m",
                    "center_north_m", "center_east_m", "approach_length_m"):
            with self.subTest(key=key):
                self.assertAlmostEqual(
                    values[key], recomputed[key], delta=RECOMPUTED_CHAIN_TOLERANCE_M,
                    msg="the derivation of " + key + " disagrees with an independent recomputation",
                )

        # The exit-course reachability identity is a consequence of the chain above, not a restated
        # formula: |T - F| is the approach length by construction, and |C - T| is the orbit radius
        # exactly when the approach entrance sits on the circle.
        self.assertAlmostEqual(recomputed["loiter_range_m"], values["loiter_range_m"],
                               delta=RECOMPUTED_RANGE_TOLERANCE_M,
                               msg="the loiter centre does not sit where the tangent geometry requires")
        self.assertAlmostEqual(
            math.hypot(values["tangent_north_m"] - values["center_north_m"],
                       values["tangent_east_m"] - values["center_east_m"]),
            values["loiter_radius_m"], delta=RECOMPUTED_RANGE_TOLERANCE_M,
            msg="the approach entrance is not on the uploaded orbit",
        )
        self.assertGreater(values["loiter_range_m"], 1.05 * values["loiter_radius_m"],
                           "the native exit course is not reachable at the uploaded radius")

        # The approach course is the handoff yaw, not a course re-derived from anything else: the
        # whole point of the construction is that the approach reproduces the Phase 3 handoff heading.
        self.assertEqual(values["heading_rad"], values["approach_bearing_rad"],
                         "the derived approach course is not the handoff yaw")

    def test_loiter_direction_selects_which_side_of_the_approach_the_orbit_sits_on(self):
        """Clockwise and counter-clockwise are reflections of one another through the tangent point."""
        values = self.values
        self.assertAlmostEqual(values["ccw_tangent_north_m"], values["tangent_north_m"], delta=1.0e-12,
                               msg="the orbit direction must not move the approach entrance")
        self.assertAlmostEqual(values["ccw_tangent_east_m"], values["tangent_east_m"], delta=1.0e-12,
                               msg="the orbit direction must not move the approach entrance")

        for axis, clockwise in (("north_m", "center_north_m"), ("east_m", "center_east_m")):
            with self.subTest(axis=axis):
                mirrored = 2.0 * values["tangent_" + axis] - values[clockwise]
                self.assertAlmostEqual(values["ccw_" + clockwise], mirrored, delta=RECOMPUTED_CHAIN_TOLERANCE_M,
                                       msg="the counter-clockwise orbit is not the mirror of the clockwise one")

    def test_approach_course_is_independently_recomputed_from_the_emitted_endpoints(self):
        """The approach course is checked through WGS84 geodesy, not through the local frame again.

        The production derivation builds the approach in the local North-East plane and compares its
        azimuth there; the harness's course observations therefore cannot catch a projection error
        that is consistent with that plane. This computes the initial bearing from the emitted
        tangent and land coordinates with the great-circle formula `lib/geo/geo.cpp` uses, subtracts
        the handoff yaw and the meridian convergence the derivation reported, and compares the
        result to what the derivation claimed.
        """
        values = self.values

        bearing = _great_circle_bearing_rad(values["tangent_latitude_deg"], values["tangent_longitude_deg"],
                                            values["land_latitude_deg"], values["land_longitude_deg"])
        convergence = (_wrap_pi(_radians(values["tangent_longitude_deg"] - values["origin_longitude_deg"]))
                       * math.sin(_radians(values["tangent_latitude_deg"])))
        recomputed_course_error = _wrap_pi(bearing - (values["heading_rad"] + convergence))

        self.assertAlmostEqual(
            values["meridian_convergence_rad"], convergence, delta=1.0e-12,
            msg="the reported convergence is not the tangent point's, which is where this bearing is measured",
        )
        self.assertAlmostEqual(
            values["course_error_rad"], recomputed_course_error,
            delta=RECOMPUTED_COURSE_TOLERANCE_RAD,
            msg="the reported course error does not match an independent great-circle recomputation",
        )

        # ...and the residual is inside the tolerance the header documents, which is the claim the
        # acceptance criterion rests on. Checked against the declared field rather than a literal so
        # the documented number and the tested number cannot drift apart.
        documented_tolerance = _limit_default("course_tolerance_rad")
        self.assertLessEqual(abs(recomputed_course_error), documented_tolerance,
                             "the approach course does not match the handoff yaw within the documented tolerance")

    # -- the derivable type must stay executable and must not grow a control path -------------

    def test_geometry_header_is_executable_on_the_host_without_px4(self):
        """The header's include set is the reason this suite can run at all, so it is pinned."""
        self.assertEqual(PERMITTED_HEADER_INCLUDES, set(_includes(GEOMETRY_HEADER.read_text(encoding="utf-8"))),
                         "LandingGeometry.h gained an include that makes it unusable off-target")
        self.assertEqual(PERMITTED_SOURCE_INCLUDES, set(_includes(GEOMETRY_SOURCE.read_text(encoding="utf-8"))),
                         "LandingGeometry.cpp gained an include that makes it unusable off-target")

    def test_geometry_declares_no_way_to_act_on_the_vehicle(self):
        """Scope guard: this type derives geometry. It must not be able to command anything.

        Comments are stripped first: the header discusses uORB, throttle and centerline at length to
        explain what it deliberately does *not* do, and a scan that could not tell those sentences
        from code would force the documentation to be deleted to keep the test green.
        """
        for path in (GEOMETRY_HEADER, GEOMETRY_SOURCE):
            code = _strip_comments(path.read_text(encoding="utf-8"))
            for token in FORBIDDEN_CODE_TOKENS:
                with self.subTest(path=path.name, token=token):
                    self.assertNotIn(token, code, "the landing geometry gained a control-path dependency")

    def test_geometry_library_is_registered_for_the_firmware_build(self):
        """A helper the firmware never compiles is a helper the firmware never uses."""
        cmake = RUNWAY_CMAKE.read_text(encoding="utf-8")
        self.assertIn("px4_add_library(runway_takeoff", cmake)
        self.assertIn("LandingGeometry.cpp", cmake)

    def test_uploaded_pattern_and_captures_are_read_but_never_rewritten(self):
        """The approved scope forbids silently altering the upload to force a solution.

        The derivation must take the uploaded radius, direction, altitudes and mission indices as
        given and reject when they are incompatible. Every one of those inputs is passed by const
        reference, so any assignment through one of them is a rewrite; there is no legal one.
        """
        code = _strip_comments(GEOMETRY_SOURCE.read_text(encoding="utf-8"))
        for name in ("session", "pattern", "runway", "clearance", "limits"):
            with self.subTest(input=name):
                self.assertEqual(
                    [], re.findall(r"\b" + name + r"\s*\.\s*[A-Za-z_]+\s*=[^=]", code),
                    "the derivation rewrites its " + name + " input instead of rejecting an incompatible one",
                )

    def test_shared_native_constants_still_match_the_px4_sources_they_mirror(self):
        """The geometry mirrors four PX4 values. Each is pinned to the source it must agree with.

        A drift in any of these is invisible to the harness — which uses the same mirrored constant
        on both sides — but changes the flown path relative to what PX4 actually does.
        """
        self.assertEqual(_px4_constant(GEO_HEADER, "CONSTANTS_RADIUS_OF_EARTH"),
                         _px4_constant(GEOMETRY_HEADER, "kRadiusOfEarth"),
                         "the local projection uses a different Earth radius than lib/geo")

        mission_block = MISSION_BLOCK.read_text(encoding="utf-8")
        exit_factor = _limit_default("exit_course_radius_factor")
        self.assertIn("{:g}f".format(exit_factor), mission_block,
                      "the exit-course reachability factor no longer matches the navigator's own guard")

        # The glide-slope margin must be at least as strict as the navigator's upload-time tolerance,
        # so a derivation this type accepts is never one the upload gate would have shortened.
        navigator_margin_deg = re.search(r"_param_fw_lnd_ang\s*\+\s*(?P<value>[0-9.]+)f",
                                        FEASIBILITY_CHECKER.read_text(encoding="utf-8"))
        self.assertIsNotNone(navigator_margin_deg, "the navigator glide-slope tolerance moved or was removed")
        self.assertGreaterEqual(_limit_default("glide_slope_margin_deg"), float(navigator_margin_deg.group("value")),
                                "the derivation's glide-slope margin is looser than the navigator's upload gate")

        # ...and the range the derivation validates the live parameter against is the parameter's own.
        params = FW_MODE_MANAGER_PARAMS.read_text(encoding="utf-8")
        self.assertIn("PARAM_DEFINE_FLOAT(FW_LND_ANG", params)
        self.assertIn("@min 1.0", params)
        self.assertIn("@max 45.0", params)


if __name__ == "__main__":
    unittest.main(verbosity=1)
