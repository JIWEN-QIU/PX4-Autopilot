"""Phase 5 tests for the policy that answers a landing geometry lost *after* release.

`LandingGeometry` derives the effective landing geometry, `Phase5MissionOverlay` injects it into the
working copies of the uploaded LOITER_TO_ALT/LAND pair, and `phase5_landing_geometry_snapshot_test.py`
and `phase5_mission_overlay_snapshot_test.py` cover both. All of that is *before* the release: every
one of those paths reads a verdict and refuses to act on a bad one.

None of them answers the vehicle that is already flying. The release gate holds the roll on an
unusable geometry, and the mission-item boundary holds and ends the mission on a refused derivation --
but a genuinely airborne aircraft whose accepted geometry stops being attested falls through both, and
"nothing happens" is not a safe answer at that point. It has to be told what to do, the command it is
given has to be *verified* rather than assumed, and the case where it cannot be verified has to be
reported rather than smoothed over.

`runwaytakeoff::Phase5LandingFault` is that policy. This module compiles it with its harness and runs
it on the host: no simulator, no uORB, no target.

What this suite is careful about:

  * **A command is not an outcome.** The bound on the wait is `P5G_ABRT_WDOG`, and no developmental
    SITL run has measured PX4's landing-abort transition latency on this airframe. Its shipped value is
    therefore 0, meaning *unresolved*, and this suite pins that value and the documentation that
    explains it. An invented bound would be a number that certifies aborts it never observed, which is
    the same claim as "autonomous descent prevention" for a mode PX4 may have refused.

  * **The refusal path and the fault path may not fight.** They are disjoint by construction
    (`docs/phase5_g004_landing_faults.md` records the argument), and the tests below assert the
    observable consequence: a flight that never had an accepted geometry is never commanded at all,
    so the navigator's own hold-and-end path keeps sole ownership of that case.

  * **The flare is a real boundary.** Past it PX4's landing controller accepts no automatic abort
    criterion, so the policy keeps the native landing, raises a critical alarm and records the point of
    no return. It must not issue a go-around it cannot deliver.

This module must never start a simulator: it compiles and runs host code only.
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
RUNWAY_CMAKE = RUNWAY_DIR / "CMakeLists.txt"
FAULT_HEADER = RUNWAY_DIR / "Phase5LandingFault.h"
FAULT_SOURCE = RUNWAY_DIR / "Phase5LandingFault.cpp"
HARNESS_SOURCE = TEST_DIR / "phase5_landing_fault_snapshot_harness.cpp"
PARAMS_C = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "fw_mode_manager_params.c"
FAULT_MSG = PX4_DIR / "msg" / "Phase5LandingFault.msg"
MSG_CMAKE = PX4_DIR / "msg" / "CMakeLists.txt"
MISSION_CPP = PX4_DIR / "src" / "modules" / "navigator" / "mission.cpp"
MODE_MANAGER_CPP = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.cpp"
LANDING_ABORT_HEADER = RUNWAY_DIR / "LandingAbort.h"
LANDING_STATUS_MSG = PX4_DIR / "msg" / "PositionControllerLandingStatus.msg"
POSITION_SETPOINT_MSG = PX4_DIR / "msg" / "PositionSetpoint.msg"

# The constants `LandingAbort` mirrors, paired with the firmware name each one stands for. The unit is
# free of uORB headers by design, so these are copies and have to be kept honest against the sources.
ABORT_MIRRORS = (
    ("kNotAborted", "NOT_ABORTED"),
    ("kAbortedByOperator", "ABORTED_BY_OPERATOR"),
    ("kUnknownAbortCriterion", "UNKNOWN_ABORT_CRITERION"),
)
SETPOINT_MIRRORS = (("kSetpointTypeLand", "SETPOINT_TYPE_LAND"),)

CHECK_LINE = re.compile(r"^CHECK (?P<name>\S+) (?P<verdict>PASS|FAIL)(?: (?P<detail>.*))?$")
SUMMARY_LINE = re.compile(r"^SUMMARY checks=(?P<checks>\d+) failures=(?P<failures>\d+)$")
VALUE_LINE = re.compile(r"^VALUE (?P<name>\S+) (?P<value>\S+)$")

EXPECTED_CHECKS = {
    "an_unusable_geometry_on_the_ground_inhibits_the_release": (
        "fault_ground_release_is_inhibited_without_an_accepted_geometry",
        "fault_ground_inhibit_is_dropped_when_the_geometry_holds",
        "fault_ground_latches_a_lost_geometry_as_a_fault",
        "fault_ground_never_commands_an_airborne_intervention",
        "fault_ground_stays_a_warning_and_never_requires_the_operator",
    ),
    "an_airborne_fault_before_LAND_requests_a_hold_and_verifies_it": (
        "fault_airborne_commands_a_native_reposition_hold",
        "fault_hold_is_confirmed_only_when_the_transition_is_observed",
        "fault_hold_is_reported_unconfirmed_while_the_watchdog_is_unresolved",
    ),
    "a_fault_on_the_LAND_leg_requests_a_native_go_around_and_verifies_it": (
        "fault_land_active_commands_a_native_go_around",
        "fault_go_around_confirms_on_landing_abort_status",
    ),
    "a_fault_after_the_flare_keeps_the_native_landing_and_records_the_limit": (
        "fault_flare_keeps_the_native_landing_and_raises_a_critical_alarm",
        "fault_flare_records_the_point_of_no_return_limitation",
        "fault_flare_never_issues_a_command",
        "fault_preflare_requests_never_retry_after_flare_commitment",
        "fault_flare_stays_critical_whatever_the_transition_says",
    ),
    "the_transition_watchdog_is_bounded_and_its_outcomes_are_distinguished": (
        "fault_watchdog_expires_after_the_bounded_wait",
        "fault_watchdog_retries_once_and_then_stops",
        "fault_watchdog_rejection_is_carried_as_rejected",
        "fault_watchdog_absent_transition_is_never_reported_as_success",
        "fault_watchdog_does_not_retry_past_the_bounded_attempts",
        "fault_unresolved_bound_still_issues_exactly_one_command",
    ),
    "the_decision_is_latched_and_scoped_to_the_flight_it_belongs_to": (
        "fault_action_is_latched_until_flare_commitment",
        "fault_latch_survives_the_touchdown_of_the_flight_it_belongs_to",
        "fault_touchdown_ends_the_response_without_refilling_the_attempt_budget",
        "fault_never_fires_without_an_accepted_geometry",
        "fault_never_commands_without_an_accepted_geometry",
        "fault_clears_when_the_feature_is_off",
        "fault_clears_when_there_is_no_landing_pattern",
        "fault_clears_when_nothing_is_pending",
    ),
    "a_local_origin_refresh_is_a_reprojection_and_not_a_loss": (
        "fault_a_harmless_origin_refresh_leaves_the_flight_alone",
        "fault_fires_on_the_loss_and_only_on_the_loss",
        "fault_reports_a_session_mismatch_apart_from_an_invalid_session",
    ),
    "severity_drives_whether_the_operator_is_required": (
        "fault_critical_severity_always_requires_the_operator",
        "fault_sweep_reached_both_severities",
    ),
    "the_operator_facing_surface_is_actionable_and_does_not_overclaim": (
        "fault_every_reason_has_a_distinct_token_and_sentence",
        "fault_unconfirmed_reasons_do_not_claim_the_descent_was_prevented",
        "fault_every_status_enumeration_has_a_token",
    ),
}

REQUIRED_VALUE_KEYS = {
    "hold_commands_when_observed",
    "hold_commands_when_silent",
    "first_retry_cycle",
    "expected_retry_cycle",
    "absent_transition_commands",
    "critical_verdicts",
    "warning_verdicts",
}


def _strip_comments(source):
    """Remove C++ comments so structural guards can scan code rather than prose."""
    source = re.sub(r"/\*.*?\*/", "", source, flags=re.DOTALL)
    return re.sub(r"//[^\n]*", "", source)


def build_and_run_harness(timeout_seconds=600):
    """Compile the production policy with its harness and run it.

    Compiled on every run rather than cached: a stale binary would let these tests pass against
    source that no longer exists, which is the failure mode this suite exists to prevent.
    """
    with tempfile.TemporaryDirectory(prefix="phase5_landing_fault_") as work_dir:
        binary = Path(work_dir) / "phase5_landing_fault_snapshot"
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
                str(FAULT_SOURCE),
            ],
            cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout_seconds,
        )
        if compile_result.returncode != 0:
            raise AssertionError(
                "the Phase 5 landing-fault harness did not compile against the production unit:\n"
                + compile_result.stdout.decode("utf-8", "replace")
            )
        return subprocess.run(
            [str(binary)],
            cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout_seconds,
        )


class Phase5LandingFaultSnapshotTest(unittest.TestCase):
    """Behavioural snapshot of the post-release landing-fault policy."""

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
            raise AssertionError("the landing-fault harness printed no SUMMARY line:\n" + cls.output)

    def test_harness_exited_cleanly(self):
        self.assertEqual(self.harness.returncode, 0,
                         "the landing-fault harness exited non-zero:\n" + self.output)

    def test_every_fault_check_passed(self):
        _, failures = self.summary
        failed = sorted(name for name, (ok, _) in self.observations.items() if not ok)
        self.assertEqual(failures, 0, "landing-fault checks failed: %s\n%s" % (failed, self.output))

    def test_the_declared_and_emitted_check_sets_are_identical(self):
        declared = {name for names in EXPECTED_CHECKS.values() for name in names}
        self.assertEqual(declared, set(self.observations),
                         "the landing-fault harness no longer emits the declared checks")

    def test_every_fault_claim_has_coverage(self):
        for claim, names in EXPECTED_CHECKS.items():
            with self.subTest(claim=claim):
                self.assertTrue(names, "no observations declared for " + claim)

    # --- The bound is measured or it is reported, never invented -----------------------------

    def test_the_watchdog_parameter_ships_unresolved(self):
        """The binding constraint, as an assertion.

        No developmental SITL run has measured PX4's landing-abort transition latency on this
        airframe, so the honest shipped value is 0 -- "unresolved" -- and the policy reports an
        unobserved transition rather than certifying it. If a number ever appears here it must have
        come from a recorded measurement, and this test failing is the prompt to say where it came
        from.
        """
        params = PARAMS_C.read_text(encoding="utf-8")
        match = re.search(r"PARAM_DEFINE_FLOAT\(\s*P5G_ABRT_WDOG\s*,\s*([0-9.]+)f?\s*\)", params)
        self.assertIsNotNone(match, "P5G_ABRT_WDOG is no longer defined")
        self.assertEqual(float(match.group(1)), 0.0,
                         "P5G_ABRT_WDOG was given a value; it may only be set from a measured PX4 "
                         "landing-abort transition latency, and the measurement has to be cited")

    def test_the_parameter_documents_that_zero_means_unresolved(self):
        """A bare 0 would read as "disabled"; the heading above it is what makes it "unmeasured"."""
        params = PARAMS_C.read_text(encoding="utf-8")
        block = params.split("PARAM_DEFINE_FLOAT(P5G_ABRT_WDOG", 1)[0]
        doc = block.rsplit("/**", 1)[-1]
        self.assertIn("@unit s", doc, "P5G_ABRT_WDOG lost its unit")
        self.assertIn("@min 0.0", doc, "P5G_ABRT_WDOG lost its minimum")
        self.assertRegex(doc.lower(), r"no measured|not been measured|unresolved",
                         "P5G_ABRT_WDOG no longer says that 0 means unmeasured")
        self.assertIn("SITL", doc,
                      "P5G_ABRT_WDOG no longer says where a real value has to come from")

    def test_an_unresolved_bound_is_exercised_and_is_not_a_silent_pass(self):
        """The unresolved path is reachable and observable, not merely defaulted."""
        self.assertEqual(self.values.get("first_retry_cycle"), self.values.get("expected_retry_cycle"),
                         "the watchdog did not retry on the cycle its bound implies")

    def test_the_touchdown_does_not_end_a_decision_taken_in_the_air(self):
        """The latch is the flight's; the ground branch is not allowed to unlatch it.

        The failure this pins is a quiet one. The ground branch clears the state so that a normal
        pre-handoff roll never looks like a failure -- correct for a flight that has not faulted, and
        wrong for one that has: with the reset unconditional, the wheels touching down while a
        `Flaring` fault was latched returned the ground warning instead, dropping `severity` from
        critical to warning and taking `point_of_no_return` with it, so the operator's alarm was
        downgraded at the instant of touchdown and nothing on the topic said the geometry was lost.
        It also refilled `kMaxAttempts`, making the attempt bound per-touchdown rather than per-flight.

        The response half is asserted with it, because the fix is not "keep answering": a reposition
        or a go-around commanded at an aircraft on its wheels is a new flight instruction, not a
        mitigation, so both issuance points are gated on the phase. Pinning that here is what keeps a
        later "the latch survives, so keep the response running too" change from passing review.
        """
        for name in ("fault_latch_survives_the_touchdown_of_the_flight_it_belongs_to",
                     "fault_touchdown_ends_the_response_without_refilling_the_attempt_budget"):
            with self.subTest(check=name):
                self.assertIn(name, self.observations, "the harness no longer emits " + name)
                self.assertTrue(self.observations[name][0],
                                "%s failed: %s" % (name, self.observations[name][1]))

        source = FAULT_SOURCE.read_text(encoding="utf-8")
        self.assertRegex(source,
                         r"if\s*\(\(inputs\.phase\s*==\s*Phase::OnGround\)\s*&&\s*!state\.latched\)",
                         "the ground branch resets the state unconditionally again, so a latch taken "
                         "in the air is cleared by the touchdown it must outlive")
        # Both issuance points, each gated in the form it is written in: the first attempt assigns the
        # phase test directly, and the retry carries it in its own condition -- which is also where the
        # attempt counter is incremented, so the guard has to enclose the whole retry and not just the
        # command. Asserting the two shapes rather than one repeated line is what makes this catch a
        # later change that gates the command but still spends the second attempt from the ground.
        self.assertEqual(len(re.findall(r"verdict\.issue_command\s*=\s*airborne;", source)), 1,
                         "the first attempt is no longer withheld from the ground")
        self.assertRegex(source, r"if\s*\(airborne\s*&&\s*\(state\.attempts\s*<\s*kMaxAttempts\)\)",
                         "the retry is no longer withheld from the ground, or it still spends the "
                         "second attempt on a command it does not send")

    def test_the_unconfirmed_case_does_not_claim_the_descent_was_prevented(self):
        """Guards the boundary over the whole unit, not just the sentences the harness samples."""
        source = FAULT_SOURCE.read_text(encoding="utf-8")
        for phrase in ("descent was prevented", "prevented the descent", "landing was prevented"):
            with self.subTest(phrase=phrase):
                self.assertNotIn(phrase.lower(), source.lower(),
                                 "the policy claims a prevention it cannot verify")

    # --- The policy is wired to the navigator, not merely available -------------------------

    def test_the_policy_is_part_of_the_runway_takeoff_library(self):
        """Compiling it in is what makes it reachable from the navigator."""
        cmake = RUNWAY_CMAKE.read_text(encoding="utf-8")
        self.assertIn("Phase5LandingFault.cpp", cmake,
                      "Phase5LandingFault.cpp is not built into the runway_takeoff library, so no "
                      "production caller can link it")

    def test_the_go_around_decisions_are_the_modules_own_and_their_mirrors_are_pinned(self):
        """The handler's decisions are executed off-target, which is two claims and not one.

        `runwaytakeoff::LandingAbort` exists so that a host test can execute the decisions
        `FixedWingModeManager` makes about a go-around, instead of restating them -- a restatement is
        a second implementation that agrees with the first until one of them changes, and the
        go-around test would then pass on code that is not in flight. That holds only while the
        module actually calls it, so the call sites are checked here.

        The second claim is the mirrors. The unit is deliberately free of uORB headers, which means
        `kAbortedByOperator` and `kSetpointTypeLand` are copies of values the firmware owns. A
        renumbered constant in either `.msg` would silently change what "aborted" and "landing"
        mean, so the copies are compared against the firmware's own files rather than against a
        comment.
        """
        module = MODE_MANAGER_CPP.read_text(encoding="utf-8")
        for function, where in (("LandingAbort::goAroundAbortsLanding", "vehicle_command_poll"),
                                ("LandingAbort::accepted", "updateLandingAbortStatus"),
                                ("LandingAbort::announced", "updateLandingAbortStatus"),
                                ("LandingAbort::carried", "updateLandingAbortStatus")):
            with self.subTest(function=function):
                self.assertIn(function, module,
                              "%s is not called by the mode manager any more, so a host test that "
                              "calls it is testing code that is not in flight" % function)
                self.assertIn(where, module)

        cmake = RUNWAY_CMAKE.read_text(encoding="utf-8")
        self.assertIn("LandingAbort.cpp", cmake,
                      "LandingAbort.cpp is not built into the runway_takeoff library, so the mode "
                      "manager cannot link the decisions it is supposed to call")

        header = LANDING_ABORT_HEADER.read_text(encoding="utf-8")
        for mirrors, path in ((ABORT_MIRRORS, LANDING_STATUS_MSG),
                              (SETPOINT_MIRRORS, POSITION_SETPOINT_MSG)):
            source = path.read_text(encoding="utf-8")
            for mirror, name in mirrors:
                with self.subTest(mirror=mirror, source=path.name):
                    declared = re.search(r"\b%s\s*=\s*(\d+)" % re.escape(mirror), header)
                    self.assertIsNotNone(declared, "%s is no longer a constant in LandingAbort.h" % mirror)
                    firmware = re.search(r"^\s*uint8\s+%s\s*=\s*(\d+)" % re.escape(name), source,
                                         flags=re.MULTILINE)
                    self.assertIsNotNone(firmware, "%s was not found in %s" % (name, path.name))
                    self.assertEqual(declared.group(1), firmware.group(1),
                                     "LandingAbort.h mirrors %s as %s but %s defines it as %s"
                                     % (name, declared.group(1), path.name, firmware.group(1)))

    def test_the_navigator_evaluates_the_policy_on_every_active_cycle(self):
        """A policy nobody calls is a document, not a behaviour."""
        mission = MISSION_CPP.read_text(encoding="utf-8")
        self.assertIn("updatePhase5LandingFault", mission,
                      "the navigator no longer evaluates the landing-fault policy")
        active = re.search(r"void\s+Mission::on_active\(\)\s*\{(?P<body>.*?)\n\}", mission,
                           flags=re.DOTALL)
        self.assertIsNotNone(active, "Mission::on_active() was not found")
        self.assertIn("updatePhase5LandingFault", active.group("body"),
                      "Mission::on_active() no longer evaluates the policy, so a fault raised while "
                      "the mission is running would never be answered")

    def test_the_fault_status_topic_is_published_and_declared(self):
        """The operator only sees this if it reaches a uORB topic in the firmware's message list."""
        self.assertIn("Phase5LandingFault.msg", MSG_CMAKE.read_text(encoding="utf-8"),
                      "Phase5LandingFault.msg is not in the firmware message list")
        message = FAULT_MSG.read_text(encoding="utf-8")
        for field in ("operator_required", "point_of_no_return", "watchdog_unresolved"):
            with self.subTest(field=field):
                self.assertRegex(message, re.compile(r"^\s*bool\s+%s\b" % field, re.MULTILINE),
                                 "the status topic lost the field %s" % field)

    def test_the_policy_does_not_touch_the_stored_mission_or_the_flight_mode_directly(self):
        """Structural guard on the blast radius.

        The policy decides; the navigator asks PX4. Nothing in this unit may reach into the stored
        mission, the dataman store, or the mode manager -- that is how "do not rewrite or reupload the
        QGC Mission in flight" is kept true by construction rather than by review.
        """
        combined = (FAULT_HEADER.read_text(encoding="utf-8")
                    + FAULT_SOURCE.read_text(encoding="utf-8"))
        # Comments are stripped first, and deliberately so: the header is *supposed* to explain that
        # the navigator adapts uORB topics to `Inputs`. Forbidding the word would forbid documenting
        # the boundary, which is the opposite of the intent. What is forbidden is reaching into one.
        code = _strip_comments(combined)
        for forbidden in ("dataman", "mission_item", "nav_cmd", "orb_", "uORB", "param_"):
            with self.subTest(forbidden=forbidden):
                self.assertTrue(forbidden not in code,
                                "the fault policy reaches into %s; it must decide only" % forbidden)

    def test_the_policy_remains_host_compilable(self):
        """Its include set is why it can be executed off-target, so it is pinned like its siblings."""
        permitted = {"<cmath>", "<cstdint>", '"Phase5LandingFault.h"'}
        found = set(re.findall(r'^\s*#\s*include\s+(<[^>]+>|"[^"]+")',
                               FAULT_HEADER.read_text(encoding="utf-8")
                               + FAULT_SOURCE.read_text(encoding="utf-8"),
                               flags=re.MULTILINE))
        self.assertEqual(permitted, found,
                         "the fault policy gained an include that makes it unusable off-target")

    def test_no_simulator_entrypoint(self):
        module_source = Path(__file__).read_text(encoding="utf-8")
        build_body = module_source.split("def build_and_run_harness", 1)[1].split("\nclass ", 1)[0]
        self.assertEqual(len(re.findall(r"subprocess\.run\(", build_body)), 2,
                         "the suite gained a subprocess invocation; it must be reviewed")
        self.assertNotIn("shell=True", build_body)


if __name__ == "__main__":
    unittest.main()
