"""Phase 5 snapshot tests for the PX4-owned landing-session record.

The record answers one question for every later Phase 5 consumer: *where was the vehicle, as
actually estimated by PX4, when this armed session started, and where and pointing which way was
it at the accepted Phase 3 handoff?* Those two captures must never be PX4 Home, the QGC planned
home, or a position sampled after Arm, and they must stay valid through takeoff and the landing
mission while being invalidated by rearm, reboot, manual abort, disarm and any exit from the
approved Phase 3-to-mission chain.

Coverage is behavioural, not textual. `phase5_session_record_snapshot_harness.cpp` is compiled by
this module together with the production `runway_takeoff/LandingSession.cpp`, and the resulting
binary exercises the real capture, rejection, invalidation and reprojection policy on the host.
The record type is deliberately free of PX4 headers so it can be executed this way rather than
only grepped. Textual assertions are used only for the wiring between the record and PX4, which
cannot be executed without a full SITL run: this module must never start a simulator.

The reprojection is checked against an independently written great-circle distance and initial
bearing, not against a copy of the projection, so a sign error or a wrong radius in
`projectToLocal` cannot pass by agreeing with itself.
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
RECORD_SOURCE = RUNWAY_DIR / "LandingSession.cpp"
RECORD_HEADER = RUNWAY_DIR / "LandingSession.h"
HARNESS_SOURCE = TEST_DIR / "phase5_session_record_snapshot_harness.cpp"

MANAGER_CPP = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.cpp"
MANAGER_HPP = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.hpp"
GROUND_ALIGNMENT_CPP = RUNWAY_DIR / "GroundAlignment.cpp"
GROUND_ALIGNMENT_H = RUNWAY_DIR / "GroundAlignment.h"
RECORD_MSG = PX4_DIR / "msg" / "Phase5SessionRecord.msg"
MSG_CMAKE = PX4_DIR / "msg" / "CMakeLists.txt"
LOGGED_TOPICS = PX4_DIR / "src" / "modules" / "logger" / "logged_topics.cpp"

# The consumers G003 added. Before G003 the record was publisher-only and this suite asserted that
# nothing in the PX4 tree read it. G003's blocker was exactly that a validated geometry with no
# production caller changes nothing, so `Mission::updatePhase5LandingPlan()` now reads the record
# through the runtime input adapter. That is the *only* new consumer, and it is a derivation input:
# the record's captures become `Phase5LandingPlan::Inputs::record`, never a setpoint directly.
PLAN_HEADER = RUNWAY_DIR / "Phase5LandingPlan.h"
PLAN_SOURCE = RUNWAY_DIR / "Phase5LandingPlan.cpp"
MISSION_CPP = PX4_DIR / "src" / "modules" / "navigator" / "mission.cpp"
MISSION_H = PX4_DIR / "src" / "modules" / "navigator" / "mission.h"
BINDING_HARNESS = TEST_DIR / "phase5_navigator_landing_binding_harness.cpp"

G003_RECORD_CONSUMERS = {
    PLAN_HEADER,
    MISSION_CPP,
    MISSION_H,
    BINDING_HARNESS,
}

# The consumer G005 added, and the only reason this list is not still closed. Before G005 nothing
# else in the tree read the record. G005's production differential driver links the production
# translation units and compares the real control path against the Phase3 reference; to make each
# comparison a statement about *this* flight it reads the manager's own published session identity
# -- `armed_session_id` and `px4_boot_nonce` -- rather than a value the driver chose itself. That
# read is test attribution: it names the session a verdict belongs to. The driver is a test-only
# translation unit, it is admitted here by exact path rather than by directory, prefix or
# extension, and any other new reader still fails this test.
PRODUCTION_DRIVER = TEST_DIR / "phase5_g005_production_driver.cpp"

G005_RECORD_CONSUMERS = {
    PRODUCTION_DRIVER,
}

# The consumer the rework round added, and the reason this list is not still closed. The release
# ordering fixture brings up the real Commander and the real mode manager together and has to know
# *which flight* the mode manager is in before it can change one -- the boot nonce and the armed
# session id are the record's own names for that, and reading them is the same kind of test
# attribution G005's driver does: the fixture learns the session a boundary cycle belongs to rather
# than choosing one. It reads those two fields and nothing else (see `readFlight`), it is a test-only
# translation unit admitted here by exact path, and any other new reader still fails this test.
RELEASE_ORDERING_FIXTURE = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "Phase5ReleaseOrderingTest.cpp"

REWORK_RECORD_CONSUMERS = {
    RELEASE_ORDERING_FIXTURE,
}

# The consumers the eighth round added, and the reason this list is not still closed. The eighth
# review's R2 is that an accepted session awaiting takeoff had no ending: the rollout status's silence
# is the ordinary unlatched window before takeoff, so the exit has to be read from the landing
# session's own record -- which makes Commander the record's second *production* consumer, and the
# first one that is not a derivation input at all. It is admitted here for the same reason as the two
# above and with the same bound: it reads the lifecycle under this flight's own identity to decide
# whether a session has ended, derives no geometry and writes no setpoint. The assertions below hold
# that read to exactly the five fields the ending is decided from, and to a local view type -- the
# policy that decides on them still does not know the message type exists. Any other new reader still
# fails this test.
COMMANDER_CPP = PX4_DIR / "src" / "modules" / "commander" / "Commander.cpp"
COMMANDER_HPP = PX4_DIR / "src" / "modules" / "commander" / "Commander.hpp"
ACCEPTANCE_HEADER = PX4_DIR / "src" / "modules" / "commander" / "Phase5DisarmAcceptance.h"
COMMANDER_HARNESS = TEST_DIR / "phase5_commander_disarm_harness.cpp"

ROUND8_RECORD_CONSUMERS = {
    COMMANDER_CPP,
    COMMANDER_HPP,
    ACCEPTANCE_HEADER,
    COMMANDER_HARNESS,
}

# Observations the harness must make, grouped by the acceptance criterion each one answers. The
# union is asserted to equal what the harness actually emitted, so deleting or renaming a check
# fails here rather than silently shrinking the coverage.
EXPECTED_CHECKS = {
    "criterion_1_one_session_records_the_pre_arm_and_handoff_captures": (
        "pre_arm_capture_is_the_latest_estimate_observed_while_disarmed",
        "pre_arm_capture_ignores_the_estimate_presented_on_the_arm_cycle",
        "pre_arm_capture_is_never_an_estimate_observed_while_armed",
        "a_disarmed_observation_still_captures_after_that_refusal",
        "pre_arm_capture_is_not_the_first_disarmed_estimate",
        "pre_arm_capture_is_not_home_or_the_planned_home",
        "pre_arm_capture_is_distinct_from_the_recorded_origin",
        "pre_arm_capture_timestamp_is_the_disarmed_estimator_sample_time",
        "first_armed_session_has_session_id_one",
        "first_armed_session_reports_no_rearm",
        "armed_session_is_open_but_not_yet_valid",
        "armed_session_with_a_disarmed_capture_is_open_but_not_yet_valid",
        "handoff_records_the_accepted_position_and_yaw",
        "handoff_records_the_position_of_the_acceptance_cycle_not_the_observing_cycle",
        "handoff_records_the_accepted_sender_session",
        "handoff_records_the_accepted_sequence",
        "handoff_records_the_arm_boot_nonce",
        "handoff_extends_the_same_session_that_holds_the_pre_arm_capture",
        "handoff_capture_is_write_once",
        "record_survives_handoff_takeoff_and_the_landing_mission",
        "in_chain_motion_does_not_count_as_an_origin_refresh",
    ),
    "criterion_2_bad_inputs_are_rejected_before_a_valid_record_is_published": (
        "stale_disarmed_estimate_is_refused_at_the_arm_transition",
        "a_non_finite_disarmed_estimate_is_refused_at_the_arm_transition",
        "a_non_finite_local_disarmed_estimate_is_refused_at_the_arm_transition",
        "a_future_dated_disarmed_estimate_is_refused_at_the_arm_transition",
        "a_explicitly_invalid_disarmed_estimate_is_refused_at_the_arm_transition",
        "a_stale_disarmed_estimate_is_not_a_capture_candidate",
        "a_non_finite_disarmed_estimate_is_not_a_capture_candidate",
        "a_non_finite_local_disarmed_estimate_is_not_a_capture_candidate",
        "a_future_dated_disarmed_estimate_is_not_a_capture_candidate",
        "a_explicitly_invalid_disarmed_estimate_is_not_a_capture_candidate",
        "pre_arm_capture_without_a_disarmed_estimate_is_refused",
        "pre_arm_capture_without_an_estimator_origin_is_rejected",
        "handoff_without_an_armed_session_is_rejected_as_a_session_mismatch",
        "handoff_that_predates_the_arm_transition_is_rejected_as_a_session_mismatch",
        "handoff_from_a_cycle_the_record_did_not_observe_is_rejected",
        "handoff_with_a_mismatched_boot_nonce_is_rejected",
        "handoff_without_a_px4_boot_identity_is_rejected",
        "handoff_in_an_incompatible_estimator_origin_is_rejected",
        "handoff_with_a_non_finite_heading_is_rejected",
        "handoff_with_a_stale_acceptance_cycle_estimate_is_rejected",
        "handoff_accepted_without_a_valid_position_is_rejected",
        "invalid_handoff_claim_is_ignored_rather_than_recorded",
    ),
    "criterion_3_every_invalidation_path_and_the_origin_refresh": (
        "disarm_closes_the_session_and_clears_both_captures",
        "rearm_starts_a_new_session_and_discards_the_previous_captures",
        "reboot_invalidates_the_record",
        "reboot_while_disarmed_is_not_relabelled_as_a_disarm",
        "manual_abort_invalidates_the_record",
        "leaving_the_approved_chain_invalidates_the_record",
        "chain_exit_before_the_handoff_ends_the_armed_session",
        "invalidated_record_is_terminal_for_its_armed_session",
        "rearm_clears_an_invalidated_record",
        "invalidated_record_never_claims_a_usable_capture_after_manual_abort",
        "invalidated_record_never_claims_a_usable_capture_after_chain_exit",
        "invalidated_record_never_claims_a_usable_capture_after_reboot",
        "local_origin_refresh_is_reported_once",
        "local_origin_refresh_never_replaces_a_captured_point",
        "refreshed_pre_arm_point_preserves_its_distance_from_the_new_origin",
        "refreshed_handoff_point_preserves_its_distance_from_the_new_origin",
        "refreshed_point_preserves_its_azimuth_from_the_new_origin",
        "refreshed_coordinates_are_reprojected_not_copied",
        "local_origin_refresh_counts_only_real_origin_changes",
        "a_repeated_refresh_does_not_move_a_captured_point",
        "local_origin_refresh_requires_a_fresh_usable_sample",
        "a_local_origin_refresh_cannot_make_the_record_more_valid_than_it_was",
    ),
}

CHECK_LINE = re.compile(r"^CHECK (?P<name>\S+) (?P<verdict>PASS|FAIL)(?: (?P<detail>.*))?$")
SUMMARY_LINE = re.compile(r"^SUMMARY checks=(?P<checks>\d+) failures=(?P<failures>\d+)$")

# The one legal source for every field the record captures. The capture is the fused estimate:
# `vehicle_global_position` supplies the WGS84 pair and `vehicle_local_position` the local pair and
# the estimator frame. `_local_pos.ref_lat`/`ref_lon` are the *origin*, not a position — in SITL
# they are where PX4 Home sits, which is exactly what acceptance criterion 1 forbids as a capture.
CAPTURE_SOURCES = {
    "sample.latitude_deg": "_current_latitude",
    "sample.longitude_deg": "_current_longitude",
    "sample.local_x_m": "_local_pos.x",
    "sample.local_y_m": "_local_pos.y",
    "sample.origin.latitude_deg": "_local_pos.ref_lat",
    "sample.origin.longitude_deg": "_local_pos.ref_lon",
}


def _collapse_whitespace(text):
    """Normalise a source slice so an assertion can pin it without matching its indentation."""
    return re.sub(r"\s+", " ", text).strip()


def _definition(signature):
    """Return the body of a manager function, from its signature to the next top-level `\\nvoid\\n`."""
    body = MANAGER_CPP.read_text(encoding="utf-8")
    start = body.index(signature)
    end = body.find("\nvoid\n", start)
    return body[start:] if end == -1 else body[start:end]


def _assigned_values(normalized, field):
    """Every right-hand side assigned to `field` in a normalised function body."""
    pattern = re.compile(r"(?<![\w.])" + re.escape(field) + r"\s*=\s*(?P<value>[^;]+);")
    return {_collapse_whitespace(match.group("value")) for match in pattern.finditer(normalized)}


def build_and_run_harness(timeout_seconds=600):
    """Compile the production record with the snapshot harness and return the raw result.

    Compiled on every run rather than cached: a stale binary would make the snapshot tests pass
    against source that no longer exists, which is the failure mode this suite exists to prevent.
    """
    with tempfile.TemporaryDirectory(prefix="phase5_session_record_") as work_dir:
        binary = Path(work_dir) / "phase5_session_record_snapshot"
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
                str(RECORD_SOURCE),
            ],
            cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout_seconds,
        )
        if compile_result.returncode != 0:
            raise AssertionError(
                "the Phase 5 snapshot harness did not compile against the production record:\n"
                + compile_result.stdout.decode("utf-8", "replace")
            )
        return subprocess.run(
            [str(binary)],
            cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout_seconds,
        )


class Phase5SessionRecordSnapshotTest(unittest.TestCase):
    """Behavioural snapshot of the landing-session record and its PX4 wiring."""

    @classmethod
    def setUpClass(cls):
        cls.harness = build_and_run_harness()
        cls.output = cls.harness.stdout.decode("utf-8", "replace")
        cls.observations = {}
        cls.summary = None

        for line in cls.output.splitlines():
            match = CHECK_LINE.match(line.strip())
            if match:
                cls.observations[match.group("name")] = (
                    match.group("verdict") == "PASS",
                    match.group("detail") or "",
                )
                continue
            match = SUMMARY_LINE.match(line.strip())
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

    # -- acceptance criterion 4: the record must be readable by later PX4 consumers -----------

    def test_record_message_is_registered_for_uorb_generation(self):
        self.assertIn("Phase5SessionRecord.msg", MSG_CMAKE.read_text(encoding="utf-8"))

    def test_record_is_logged_at_the_reviewed_interval(self):
        self.assertIn('add_topic("phase5_session_record", 20);', LOGGED_TOPICS.read_text(encoding="utf-8"))

    def test_record_message_constants_match_the_record_enums(self):
        """The published numbers are the wire contract; the `.msg` must agree with the C++ enums.

        The message hand-duplicates `LandingSession::State` and `LandingSession::Reason`, and the
        publisher copies the enums into it verbatim. Nothing else — not the message parser above,
        not the host harness, which includes only the PX4-header-free header — compares the two
        lists, so a renumbering of either side would silently relabel every published record.
        """
        msg_constants = {}
        for raw_line in RECORD_MSG.read_text(encoding="utf-8").splitlines():
            match = re.match(r"^uint8\s+(?P<name>STATE_[A-Z_]+|REASON_[A-Z_]+)\s*=\s*(?P<value>\d+)\s*$",
                             raw_line.split("#", 1)[0].strip())
            if match:
                msg_constants[match.group("name")] = int(match.group("value"))

        header = RECORD_HEADER.read_text(encoding="utf-8")
        state_block = header[header.index("enum class State"):header.index("enum Reason")]
        cpp_states = {}
        for name, value in re.findall(r"(\w+)\s*=\s*(\d+)\s*,", state_block):
            cpp_states["STATE_" + re.sub(r"(?<!^)(?=[A-Z])", "_", name).upper()] = int(value)

        reason_block = header[header.index("enum Reason"):header.index("static constexpr")]
        cpp_reasons = {name: int(value)
                       for name, value in re.findall(r"(REASON_[A-Z_]+)\s*=\s*(\d+)\s*,", reason_block)}

        self.assertTrue(cpp_states and cpp_reasons, "no enumerators found in the record header")
        self.assertEqual(cpp_states, {k: v for k, v in msg_constants.items() if k.startswith("STATE_")},
                         "the message state constants disagree with LandingSession::State")
        self.assertEqual(cpp_reasons, {k: v for k, v in msg_constants.items() if k.startswith("REASON_")},
                         "the message reason constants disagree with LandingSession::Reason")

    def test_manager_publishes_the_record_from_internal_and_external_mode_paths(self):
        """Both entry points must evaluate the record, and the main one must share the cycle stamp.

        The main path must pass `now` — the same clock value this cycle hands to `_ground_alignment`
        and therefore the same one it writes into an accepted handoff. Passing a separately sampled
        clock instead would leave the record unable to resolve an acceptance back to the estimate it
        observed on that cycle.
        """
        manager = MANAGER_CPP.read_text(encoding="utf-8")
        self.assertIn("_phase5_session_record_pub.publish(record_msg);", manager)
        self.assertEqual(
            ["update_landing_session(hrt_absolute_time());", "update_landing_session(now);"],
            [call for call in re.findall(r"update_landing_session\([^;]*\);", manager)],
            "the record must be evaluated both on the normal path and on the external nav-state path",
        )
        self.assertIn("uORB::Publication<phase5_session_record_s> _phase5_session_record_pub",
                      MANAGER_HPP.read_text(encoding="utf-8"))

    def test_approved_chain_is_the_takeoff_and_mission_navigation_states(self):
        manager = MANAGER_CPP.read_text(encoding="utf-8")
        self.assertIn("NAVIGATION_STATE_AUTO_TAKEOFF", manager)
        self.assertIn("NAVIGATION_STATE_AUTO_MISSION", manager)
        self.assertIn("const bool chain_ok =", manager)

    def test_capture_sources_are_the_estimate_not_home_or_the_planned_home(self):
        """The capture must be built from the fused estimate, field by field.

        Asserting that the right identifiers merely *occur* in the function is not enough: swapping
        the WGS84 pair for the estimator origin (`_local_pos.ref_lat`/`ref_lon`, which is where PX4
        Home sits in SITL) would leave the whole suite green, because both identifiers appear in
        the function for other reasons. Each capture field is therefore pinned to its exact source,
        and every assignment to a capture field is required to be one of the permitted ones.
        """
        normalized = _collapse_whitespace(_definition("FixedWingModeManager::update_landing_session("))

        # Each captured field has exactly one legal right-hand side.
        for field, permitted in CAPTURE_SOURCES.items():
            with self.subTest(field=field):
                self.assertEqual({permitted}, _assigned_values(normalized, field),
                                 "a capture field is assigned from an unexpected source")

        # ... and never from a home position of any kind.
        for forbidden in ("_home_position_sub", "home_position", "HOME_POSITION", "_planned_home",
                          "planned_home", "vehicle_command_s::VEHICLE_CMD_DO_SET_HOME", "set_home"):
            with self.subTest(forbidden=forbidden):
                self.assertNotIn(forbidden, normalized,
                                 "the session record must not read a home or planned-home source")

    def test_record_inputs_are_wired_from_the_arming_navigation_and_handoff_state(self):
        """The inputs the record is driven from are pinned, not merely present.

        Presence-only assertions survive deleting the arming input, inverting the chain set, or
        gating the handoff off entirely, so each of these is asserted in its exact form.

        The chain gained a third clause in the rework round, and it is pinned here rather than left
        to the weaker assertions above. A mission that completes normally does not stay in
        `AUTO_MISSION`: Commander commands `AUTO_LOITER` on the mission's own ending, so a chain that
        stopped at the takeoff and mission states would invalidate the session at the end of every
        nominal flight -- immediately before the landing rollout the chain exists to supervise. The
        clause is therefore conditional on a latch that only this flight's own mission completion
        sets, and the latch's conditions are pinned too: without them "in loiter" would be enough to
        hold a session open for an operator who simply left the mission.
        """
        normalized = _collapse_whitespace(_definition("FixedWingModeManager::update_landing_session("))

        self.assertIn(
            "_landing_session.update(now, _control_mode.flag_armed, chain_ok, manual_abort, "
            "_px4_boot_nonce, sample);",
            normalized,
            "the record must be driven by the current arming state",
        )
        self.assertIn(
            "const bool chain_ok = (_vehicle_status.nav_state == "
            "vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF) || (_vehicle_status.nav_state == "
            "vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION) || mission_finished_into_loiter;",
            normalized,
            "the approved chain is the union of the takeoff and mission navigation states, plus the "
            "loiter a completed mission is flown into",
        )
        self.assertIn(
            "const bool mission_finished_into_loiter = _phase5_mission_finished_us != 0 && "
            "_phase5_loiter_since_us != 0 && _phase5_mission_finished_us < _phase5_loiter_since_us;",
            normalized,
            "loiter is part of the chain only when this flight's mission finished into it, and the "
            "question is asked of the two stamps rather than of the state: `finished` and the "
            "transition into loiter are two independent publications, so any test of *when the "
            "reader saw each one* would be a test of the reader",
        )
        self.assertIn(
            "if (_control_mode.flag_armed && mission_result.finished && !mission_result.failure) { "
            "_phase5_mission_finished_us = mission_result.timestamp; }",
            normalized,
            "the latch is set by a completion this armed flight flew, not by a result another flight "
            "left on the topic, and not by a failed mission; the report's own stamp is stored rather "
            "than a flag, because a flag carries no order against the loiter transition",
        )
        self.assertIn(
            "if (!_control_mode.flag_armed) { _phase5_mission_finished_us = 0; "
            "_phase5_loiter_since_us = 0; _phase5_previous_nav_state = "
            "vehicle_status_s::NAVIGATION_STATE_MAX; }",
            normalized,
            "the latch belongs to one armed flight, so disarm is where it ends -- and the loiter "
            "stamp goes with it, or an entry into loiter that outlived its flight would order itself "
            "against the next flight's completion",
        )
        # The loiter side of the comparison is stamped at the edge into the state, not read as a
        # state, and the previous state is what makes the edge an edge: "am I in loiter" is a fact
        # about this cycle, while "when did I enter it" is the fact the comparison needs -- and two
        # loiters separated by another mode are two different answers to it.
        #
        # The rework round that moved the completion onto a stamp added the second clearing here: a
        # completion kept across the gap is ordered against the *next* entry, which is stamped later
        # still, so the second loiter would be read as the mission's own and the session would stop
        # closing for the rest of the armed flight -- the same association wrong in the direction
        # that never lets go. Leaving loiter therefore ends the episode for both stamps, which is
        # what "episode-scoped" in the disarm assertion above means, and both halves are pinned here
        # rather than the clearing being left observable only as a consequence.
        self.assertIn(
            "if (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER) { "
            "if (_phase5_previous_nav_state != vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER) { "
            "_phase5_loiter_since_us = _vehicle_status.timestamp; } } else { "
            "if (_phase5_previous_nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER) { "
            "_phase5_mission_finished_us = 0; } _phase5_loiter_since_us = 0; } "
            "_phase5_previous_nav_state = _vehicle_status.nav_state;",
            normalized,
            "the loiter stamp is an edge, stamped on the transition into the state and cleared on "
            "leaving it, so a loiter that outlived the flight it was stamped in cannot answer for "
            "the next one -- and the completion it answers is cleared with it, so a second entry "
            "into loiter in the same flight cannot be answered by the first entry's completion",
        )
        # And the stamp is the transition's own, not the cycle's. The source and not merely the
        # comparison, because the comparison was already right: on the internal path `now` is the
        # estimator's sample, which is published *before* the navigator's completion inside one
        # iteration, so a stamp taken from it orders every completion after the entry it caused and
        # closes the session at the end of every nominal mission. The `vehicle_status` this branch is
        # reading is Commander's own message for that transition, published after it acted on the
        # result -- the same kind of fact as the completion stamp, which is what makes the pair
        # answerable at all. Nothing else in the function assigns either stamp.
        self.assertNotIn("_phase5_loiter_since_us = now;", normalized,
                         "the loiter stamp must be the transition's publication, not the cycle's "
                         "position sample")
        self.assertEqual(
            {"_vehicle_status.timestamp"},
            _assigned_values(normalized, "_phase5_loiter_since_us") - {"0"},
            "the loiter stamp has exactly one legal right-hand side: the stamp on the message whose "
            "navigation state the edge is read from",
        )
        self.assertIn(
            "const bool origin_usable = _local_pos.xy_global && _current_global_position_timestamp "
            "!= 0 && PX4_ISFINITE(_local_pos.ref_lat) && PX4_ISFINITE(_local_pos.ref_lon);",
            normalized,
            "an unusable estimator origin must not be treated as usable",
        )
        self.assertIn("if (completed_handoff.valid) {", normalized,
                      "the handoff must be latched from a valid completed handoff")
        self.assertIn("handoff.accepted_cycle = completed_handoff.timestamp;", normalized,
                      "the claim must carry the cycle GroundAlignment accepted the handoff on, "
                      "not the cycle that happens to observe it")
        self.assertIn("_landing_session.latchHandoff(handoff, now);", normalized,
                      "the accepted handoff must be offered to the record")

        # The claim is only resolvable because both consumers are driven by one clock value: the
        # record must be stamped with the same `now` the takeoff controllers hand to
        # GroundAlignment, which is the value it writes into an accepted handoff.
        manager = MANAGER_CPP.read_text(encoding="utf-8")
        self.assertNotIn("_ground_alignment.update(hrt_absolute_time()", manager,
                         "GroundAlignment must be advanced on the cycle stamp the record is given")
        self.assertEqual(
            2, manager.count("_ground_alignment.update(now,"),
            "every GroundAlignment advance must use the same cycle stamp the record is given",
        )

        # ...and the dispatch has to hand it that value. The two assertions above pin the *name*
        # inside `control_auto_takeoff`; if the caller reads a fresh clock instead, every
        # `_ground_alignment.update(now,` still uses `now` while `now` itself is a different time
        # from the record's cycle stamp. The accepted handoff would then name a cycle the record
        # never observed and every handoff would be refused as a session mismatch.
        dispatch_arguments = [argument.strip()
                              for argument in re.findall(r"[^:\w]control_auto_takeoff\(([^,)]*)", manager)]
        self.assertEqual(
            ["now"], dispatch_arguments,
            "the takeoff dispatch must be handed the same cycle stamp as the record",
        )

        # `control_auto_takeoff_no_nav` advances GroundAlignment too, on its own first argument, and
        # that argument is not the record's `now` — it is the estimator sample time the record's
        # `now` is derived from. Asserting both halves pins the identity end to end.
        self.assertIn(
            "const hrt_abstime now = _local_pos.timestamp;", manager,
            "the cycle stamp must be the estimator sample time the captures are dated by",
        )
        no_nav_arguments = [argument.strip() for argument in
                            re.findall(r"[^:\w]control_auto_takeoff_no_nav\(([^,)]*)", manager)]
        self.assertEqual(
            ["_local_pos.timestamp"], no_nav_arguments,
            "the no-nav takeoff dispatch must be handed the same cycle stamp as the record",
        )

    def test_boot_identity_comes_from_the_existing_phase3_publisher(self):
        manager = MANAGER_CPP.read_text(encoding="utf-8")
        self.assertIn("_ground_alignment_status_sub.update(&alignment_status)", manager)
        self.assertIn("alignment_status.px4_boot_nonce", manager)
        self.assertIn("ground_alignment_status_s alignment_status{};", manager)

    def test_record_carries_no_target_setpoint_or_command_field(self):
        """A local-origin refresh must not be able to become new geometry.

        The record is a description of where the vehicle was, and it is checked here to have no
        field a control path could use as a command. This is what makes "a later origin refresh
        cannot become a new geometry command" a property of the message rather than a promise.
        """
        forbidden_tokens = (
            "target", "setpoint", "sp_", "command", "cmd", "guidance", "rollout",
            "throttle", "rudder", "wheel", "actuator", "steer", "desired", "demand",
        )
        fields = []
        for raw_line in RECORD_MSG.read_text(encoding="utf-8").splitlines():
            line = raw_line.split("#", 1)[0].split("=", 1)[0].strip()
            if not line:
                continue
            fields.append(line.split()[-1])

        self.assertTrue(fields, "the record message declares no fields")
        for field in fields:
            for token in forbidden_tokens:
                with self.subTest(field=field, token=token):
                    self.assertNotIn(token, field.lower(),
                                     "the session record declares a command-shaped field")

    def test_the_record_has_exactly_one_kind_of_px4_consumer_and_it_only_derives_geometry(self):
        """The record is still an observation, and every reader of it is named here and held narrow.

        G003 moved this boundary deliberately. The review's blocker was that `LandingGeometry::derive()`
        had no production caller, so the navigator's runtime input adapter is now a legitimate
        consumer and its files are listed above. G005 added one more, the production differential
        driver, listed above with its reason. What still has to hold -- and is what this test now
        checks -- is that the consumer set is *closed*: a new file that starts reading the record
        fails here, and the one production file that derives geometry from it must route every field
        into the plan's inputs rather than into a setpoint.

        The eighth round added a consumer of a different kind, and the two halves of the old claim
        split with it. `Commander` now reads the record to decide whether an accepted session has
        ended (finding R2), which is not a derivation at all -- so "the only thing that reads it
        derives geometry" is no longer true and is not asserted. What replaces it is stated per
        reader: the derivation input routes into the plan's mirror, and the exit decision copies
        exactly the five lifecycle fields into a view the policy defines itself. Both are named, both
        are exact, and a third kind of reader still fails here.
        """
        allowed = {
            PX4_DIR / "msg" / "Phase5SessionRecord.msg",
            PX4_DIR / "msg" / "CMakeLists.txt",
            LOGGED_TOPICS,
            MANAGER_CPP,
            MANAGER_HPP,
            RECORD_HEADER,
            RECORD_SOURCE,
        } | G003_RECORD_CONSUMERS | G005_RECORD_CONSUMERS | REWORK_RECORD_CONSUMERS \
            | ROUND8_RECORD_CONSUMERS | {PX4_DIR / "src/modules/mavlink/streams/PHASE5_OPERATOR_ORIGIN.hpp"}
        search_roots = [PX4_DIR / "src", PX4_DIR / "msg", PX4_DIR / "ROMFS", PX4_DIR / "boards", PX4_DIR / "test"]
        offenders = []
        for root in search_roots:
            for path in sorted(root.rglob("*")):
                if not path.is_file() or path.suffix not in {".c", ".cpp", ".h", ".hpp", ".msg", ".txt", ".cmake"}:
                    continue
                if path in allowed or "phase5_session_record_snapshot" in path.name:
                    continue
                try:
                    text = path.read_text(encoding="utf-8", errors="ignore")
                except OSError:
                    continue
                if "phase5_session_record" in text:
                    offenders.append(str(path.relative_to(REPO_ROOT)))

        self.assertEqual([], offenders,
                         "the session record is referenced outside its publisher, message, logger, "
                         "the navigator's geometry adapter, the G005 production differential driver, "
                         "the release ordering fixture, Commander's pre-takeoff exit decision and the "
                         "tests for them")

        # The new production consumer, held to its own bound. Exactly the five lifecycle fields reach
        # the view -- the state, the protocol version, the topic stamp, and the two names that say
        # which flight the state is about -- and nothing else: no capture, no geometry, no position.
        commander = COMMANDER_CPP.read_text(encoding="utf-8")
        read = commander.index("phase5_session_record_s session_message{};")
        view = commander[read:commander.index("Acceptance::evaluate(", read)]
        copied = re.findall(r"session\.(\w+)\s*=", view)
        copied += ["identity." + name for name in re.findall(r"session\.identity\.(\w+)\s*=", view)]
        self.assertEqual(
            sorted(copied),
            ["identity.armed_session_id", "identity.px4_boot_nonce", "protocol_version", "received",
             "state", "timestamp"],
            "Commander's read of the session record is not the lifecycle and nothing else",
        )
        # And the decision still consumes a view the policy defines for itself rather than the
        # message: the policy may name the topic in prose, and must not include its type. This is
        # what keeps the exit decision testable on the host against a staged record rather than only
        # against a publisher, and it is the same boundary the derivation input keeps.
        self.assertNotIn(
            "#include <uORB/topics/phase5_session_record.h>",
            ACCEPTANCE_HEADER.read_text(encoding="utf-8"),
            "the acceptance policy now depends on the record message; the exit decision must consume "
            "a local view, as the derivation input consumes the plan's mirror",
        )

        # The adapter is a translation layer, not a shortcut into the flight path. Every field it
        # reads from the message is assigned to the plan's record mirror; it names neither a setpoint
        # nor a mission item, and the mirror it fills is the plan's own type -- which does not know
        # the message exists.
        mission = MISSION_CPP.read_text(encoding="utf-8")
        adapter = mission.split("void readPhase5SessionRecord(", 1)[1].split("\n}\n", 1)[0]
        body = adapter.split(")\n{", 1)[1]
        for forbidden, why in (
            ("position_setpoint", "writes a setpoint directly"),
            ("mission_item", "writes a mission item directly"),
            ("_mission", "reaches into the navigator's mission state"),
            ("lat =", "assigns a position outside the plan's record mirror"),
            ("lon =", "assigns a position outside the plan's record mirror"),
        ):
            with self.subTest(forbidden=forbidden):
                self.assertNotIn(forbidden, body,
                                 "the session-record adapter %s instead of feeding the plan" % why)
        # Everything it does write goes through the mirror's fields.
        assignments = [line.strip() for line in body.splitlines() if "=" in line]
        self.assertTrue(assignments, "the adapter assigns nothing")
        for line in assignments:
            with self.subTest(assignment=line):
                self.assertTrue(line.startswith("out."),
                                "the adapter writes something other than the plan's record mirror")
        # And the mirror is what the navigator hands the derivation.
        self.assertIn("readPhase5SessionRecord(record, inputs.record);", mission,
                      "the session-record adapter no longer feeds the plan's record mirror")
        self.assertNotIn("phase5_session_record", PLAN_SOURCE.read_text(encoding="utf-8"),
                         "the plan now depends on the message type; the deliberate mirror was broken")

    # -- the lifetime requirement ------------------------------------------------------------

    def test_record_lifetime_is_independent_of_the_takeoff_only_alignment_reset(self):
        """GroundAlignment's reset must not be able to clear the record.

        The record is a sibling of GroundAlignment rather than part of it, and no Phase 3 source
        refers to it, so `_ground_alignment.reset()` cannot reach the captures.
        """
        for path in (GROUND_ALIGNMENT_H, GROUND_ALIGNMENT_CPP):
            with self.subTest(path=path.name):
                text = path.read_text(encoding="utf-8")
                self.assertNotIn("LandingSession", text)
                self.assertNotIn("phase5_session_record", text)

        # ... and the reset path the manager uses must not touch the record either.
        manager = MANAGER_CPP.read_text(encoding="utf-8")
        start = manager.index("FixedWingModeManager::reset_takeoff_state()")
        reset_body = manager[start:manager.index("\nvoid\n", start)]
        self.assertIn("_ground_alignment.reset();", reset_body)
        self.assertNotIn("_landing_session", reset_body)

    def test_record_is_evaluated_after_the_arming_and_navigation_state_are_current(self):
        """The main-path evaluation must see this cycle's arming, navigation and position state.

        The main call site is the last one: the external nav-state path is evaluated earlier in the
        cycle, before the estimator sample it deliberately does not use has been updated.
        """
        manager = MANAGER_CPP.read_text(encoding="utf-8")
        call_site = manager.rindex("update_landing_session(now);")
        self.assertLess(manager.index("_vehicle_status_sub.update(&_vehicle_status);"), call_site,
                        "the record must see the current navigation state")
        self.assertLess(manager.index("vehicle_control_mode_poll();"), call_site,
                        "the record must see the current arming state")
        self.assertLess(manager.index("_current_global_position_timestamp = gpos.timestamp;"), call_site,
                        "the record must see a position sample from this cycle")

    def test_record_does_not_edit_existing_phase3_alignment_sources(self):
        """Phase 3 alignment algorithms are out of scope and must not have been modified.

        `PX4-Autopilot` is a gitlink in the superproject, so a superproject `git diff` with a path
        inside it matches nothing and always reports a clean tree whatever the submodule contains.
        The question is therefore asked of the submodule itself, and the pathspec is first shown to
        be addressable — otherwise an empty result would be indistinguishable from a blind check.
        """
        paths = [
            "src/modules/fw_mode_manager/runway_takeoff/GroundAlignment.cpp",
            "src/modules/fw_mode_manager/runway_takeoff/GroundAlignment.h",
        ]

        def git(*args):
            result = subprocess.run(
                ["git", "-C", str(PX4_DIR)] + list(args),
                cwd=str(REPO_ROOT), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60,
            )
            self.assertEqual(0, result.returncode, result.stdout.decode("utf-8", "replace"))
            return result.stdout.decode("utf-8", "replace").strip()

        self.assertEqual(str(PX4_DIR), git("rev-parse", "--show-toplevel"),
                         "the guard must address the submodule's own repository")

        # Addressability control: each guarded path must be tracked in *this* repository, so an
        # empty result below means "unchanged" rather than "never looked at".
        for path in paths:
            with self.subTest(path=path):
                self.assertEqual(path, git("ls-files", "--error-unmatch", path))

        # `status --porcelain` covers unstaged, staged and untracked changes alike.
        self.assertEqual("", git("status", "--porcelain", "--", *paths),
                         "existing Phase 3 alignment sources were modified")


if __name__ == "__main__":
    unittest.main(verbosity=1)
