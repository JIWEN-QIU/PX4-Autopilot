#!/usr/bin/env python3
"""Mutation probe for the Phase 5 landing-session record suite.

`phase5_session_record_snapshot_test.py` is the acceptance evidence for the session record, so the
suite itself has to be shown to have teeth: a test that cannot fail for the behaviour it names
looks exactly like a test that passes.

This probe builds a repo-shaped scratch tree, applies one mutation at a time, and requires the
snapshot suite to fail for each. A mutation that survives is a hole in the tests, not a bug in the
record. The real repository is never written to — every mutation lands in the scratch copy.

Run from the repository root:

    python3 PX4-Autopilot/test/phase5_session_record_mutation_probe.py

Not named `test_*.py` / `*_test.py` on purpose: it is a tool run deliberately against a mutated
tree, and must never be collected as part of the suite it audits.
"""

import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"

PYTHON = "/usr/bin/python3"
# The snapshot suite imports nothing outside the standard library, but the gate runs it with the
# ROS python path present; the probe matches that so it reproduces the gate's environment.
DEFAULT_ROS_PYTHONPATH = "/opt/ros/noetic/lib/python3/dist-packages"

# Everything the snapshot suite reads, at the same relative paths it computes from its own
# location, so the scratch tree is shaped like the repository the suite expects.
COPIED_PATHS = [
    "PX4-Autopilot/test/phase5_session_record_snapshot_test.py",
    "PX4-Autopilot/test/phase5_session_record_snapshot_harness.cpp",
    "PX4-Autopilot/msg/Phase5SessionRecord.msg",
    "PX4-Autopilot/msg/CMakeLists.txt",
    "PX4-Autopilot/src/modules/logger/logged_topics.cpp",
    "PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.cpp",
    "PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.hpp",
    "PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/CMakeLists.txt",
    "PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/LandingSession.cpp",
    "PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/LandingSession.h",
    "PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/GroundAlignment.cpp",
    "PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/GroundAlignment.h",
    # G003 gave the record a production consumer, and the suite's "exactly one kind of consumer, and
    # it only derives geometry" test reads that consumer -- the plan header and source, the navigator
    # that calls into it, and the harness that drives it. They are copied because the scratch tree has
    # to be shaped like the repository the suite expects; a missing one is a `FileNotFoundError` in
    # the baseline run, which the probe reports as "the suite failed before any mutation" and which
    # is indistinguishable from a suite that has lost its teeth.
    "PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5LandingPlan.h",
    "PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5LandingPlan.cpp",
    "PX4-Autopilot/src/modules/navigator/mission.cpp",
    "PX4-Autopilot/src/modules/navigator/mission.h",
    "PX4-Autopilot/test/phase5_navigator_landing_binding_harness.cpp",
]

MANAGER = "PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.cpp"
SESSION = "PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/LandingSession.cpp"
ALIGNMENT = "PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/GroundAlignment.cpp"

# (name, file, exact text to replace, replacement). Each mutation is one the suite must catch;
# several of them survived an earlier version of the suite.
#
# The `capture_timing_*` and `handoff_timing_*` groups are the two rejected capture-timing rules:
# the pre-Arm capture may only come from an estimate the record observed while disarmed, and the
# handoff position may only come from the estimate of the cycle that accepted it. Each is mutated
# back to the pre-rework behaviour it replaced, so the suite is shown to fail for the timing rather
# than merely for the presence of a field.
MUTATIONS = [
    ("home_as_the_pre_arm_latitude", MANAGER,
     "sample.latitude_deg = _current_latitude;",
     "sample.latitude_deg = _local_pos.ref_lat;"),
    ("home_as_the_pre_arm_longitude", MANAGER,
     "sample.longitude_deg = _current_longitude;",
     "sample.longitude_deg = _local_pos.ref_lon;"),
    ("arming_input_removed", MANAGER,
     "_landing_session.update(now, _control_mode.flag_armed,",
     "_landing_session.update(now, false,"),
    ("chain_set_inverted", MANAGER,
     "vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF)\n\t\t\t      || (_vehicle_status.nav_state ==",
     "vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF)\n\t\t\t      && (_vehicle_status.nav_state =="),
    ("handoff_gate_disabled", MANAGER,
     "if (completed_handoff.valid) {",
     "if (false && completed_handoff.valid) {"),
    ("origin_usability_forced", MANAGER,
     "const bool origin_usable = _local_pos.xy_global &&",
     "const bool origin_usable = true || _local_pos.xy_global &&"),
    ("phase3_alignment_source_edited", ALIGNMENT, "\n", "\n// probe\n"),
    ("write_once_guard_deleted", SESSION,
     "if (_record.handoff_valid) {\n"
     "\t\t// Write-once, and checked before the cycle binding below: an accepted handoff stays present\n"
     "\t\t// on `ground_alignment_status` and is re-presented on every later cycle, none of which is\n"
     "\t\t// the acceptance cycle. Letting those repeats reach the binding check would invalidate the\n"
     "\t\t// record it just accepted.\n"
     "\t\treturn;\n"
     "\t}",
     "if (_record.handoff_valid) {\n\t\t// probe: write-once guard disabled\n\t}"),
    # -- capture timing: the pre-Arm capture is an estimate observed while disarmed --------------
    ("capture_timing_arm_cycle_sample_becomes_the_capture", SESSION,
     "\t\tReason reason_candidate = REASON_NONE;\n"
     "\t\tconst bool candidate_ok = _has_latest && sampleUsable(now, _latest, reason_candidate);\n"
     "\t\tconst bool had_candidate = _has_latest;\n"
     "\t\tconst Sample candidate = _latest;",
     "\t\tReason reason_candidate = REASON_NONE;\n"
     "\t\tconst bool candidate_ok = sampleUsable(now, sample, reason_candidate);\n"
     "\t\tconst bool had_candidate = true;\n"
     "\t\tconst Sample candidate = sample;"),
    ("capture_timing_arm_cycle_sample_fills_a_missing_capture", SESSION,
     "\t\t\tinvalidate(REASON_PRE_ARM_CAPTURE_MISSING);",
     "\t\t\tfreezePreArm(sample);"),
    ("capture_timing_disarmed_candidate_freshness_ignored", SESSION,
     "const bool candidate_ok = _has_latest && sampleUsable(now, _latest, reason_candidate);",
     "const bool candidate_ok = _has_latest || sampleUsable(now, _latest, reason_candidate);"),
    # The capture's *source* is the candidate store's write site, which the fixtures that read the
    # capture cannot constrain on their own: in each of them a disarmed observation is available and
    # wins. This mutation widens the store to armed cycles, so an estimate the estimator produced
    # after Arm can be frozen as the next session's pre-Arm capture.
    ("capture_timing_armed_observations_enter_the_candidate_store", SESSION,
     "\tif (_state == State::HandoffLatched) {\n"
     "\t\tupdateOriginRefresh(sample, now);\n"
     "\t}",
     "\tReason reason_probe = REASON_NONE;\n\n"
     "\tif (sampleUsable(now, sample, reason_probe)) {\n"
     "\t\t_latest = sample;\n"
     "\t\t_has_latest = true;\n"
     "\t}\n\n"
     "\tif (_state == State::HandoffLatched) {\n"
     "\t\tupdateOriginRefresh(sample, now);\n"
     "\t}"),
    # -- handoff timing: the position belongs to the cycle that accepted the handoff -------------
    ("handoff_timing_position_from_the_observing_cycle", SESSION,
     "\tconst Sample &sample = _previous_cycle_sample;",
     "\tconst Sample &sample = _cycle_sample;"),
    ("handoff_timing_cycle_binding_removed", SESSION,
     "\tif (handoff.accepted_cycle != _previous_cycle_timestamp) {",
     "\tif (false) {"),
    ("handoff_timing_manager_stamps_the_claim_with_the_observing_cycle", MANAGER,
     "handoff.accepted_cycle = completed_handoff.timestamp;",
     "handoff.accepted_cycle = now;"),
    ("handoff_timing_manager_evaluates_the_record_on_a_separate_clock", MANAGER,
     "\t\tupdate_landing_session(now);",
     "\t\tupdate_landing_session(hrt_absolute_time());"),
    # The converse: the record keeps the cycle stamp, but the dispatch is handed a fresh read, so
    # GroundAlignment latches the accepted handoff on a time the record never observed and every
    # handoff is refused as a session mismatch.
    ("handoff_timing_takeoff_dispatch_gets_a_separate_clock", MANAGER,
     "control_auto_takeoff(now, control_interval, curr_pos, ground_speed, _pos_sp_triplet.current);",
     "control_auto_takeoff(hrt_absolute_time(), control_interval, curr_pos, ground_speed, "
     "_pos_sp_triplet.current);"),
    # ...and its `_no_nav` twin, which advances GroundAlignment from its own first argument. That
    # branch is taken when the estimator has no valid local x/y during NAV_TAKEOFF, so the same
    # Phase 3 block runs and an acceptance is possible there.
    ("handoff_timing_no_nav_dispatch_gets_a_separate_clock", MANAGER,
     "control_auto_takeoff_no_nav(_local_pos.timestamp, control_interval, "
     "_pos_sp_triplet.current.alt);",
     "control_auto_takeoff_no_nav(hrt_absolute_time(), control_interval, "
     "_pos_sp_triplet.current.alt);"),
    ("disarmed_tracking_first_wins", SESSION,
     "if (sampleUsable(now, sample, reason)) {\n\t\t\t_latest = sample;",
     "if (sampleUsable(now, sample, reason) && !_has_latest) {\n\t\t\t_latest = sample;"),
    ("disarmed_tracking_deleted", SESSION,
     "if (sampleUsable(now, sample, reason)) {\n\t\t\t_latest = sample;\n\t\t\t_has_latest = true;\n\t\t}",
     "if (false) {\n\t\t\t_latest = sample;\n\t\t\t_has_latest = true;\n\t\t}"),
    ("refresh_invalidates_the_record", SESSION,
     "_record.origin_refresh_count++;",
     "_record.origin_refresh_count++; _record.valid = false;\n\t_record.state = static_cast<uint8_t>(State::Idle);"),
    ("refresh_clears_the_captures", SESSION,
     "_record.origin_refresh_count++;",
     "_record.origin_refresh_count++; _record.handoff_valid = false; _record.pre_arm_valid = false;"),
    # -- the mission-completion association: the clock the loiter entry is stamped from ------------
    # The completion and the transition are ordered by their own stamps; the loiter entry used to be
    # stamped from the cycle's `now`, which on the internal path is the estimator's *sample* -- published
    # before the navigator's completion inside one iteration, so every nominal ending ordered as if it
    # had arrived after the transition it commanded and the session was closed. The behavioural case
    # lives in the binding harness (`..._older_than_the_cycle_sample_is_still_this_missions`); this is
    # the same correction audited at the record suite's own level, which pins the assignment's source.
    ("loiter_stamp_taken_from_the_cycle_sample", MANAGER,
     "\t\t\t_phase5_loiter_since_us = _vehicle_status.timestamp;",
     "\t\t\t_phase5_loiter_since_us = now;"),
]


def build_scratch(root):
    """Copy the suite's inputs into `root` and make it a committed scratch repository."""
    for relative in COPIED_PATHS:
        destination = root / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(REPO_ROOT / relative, destination)

    # The "Phase 3 sources untouched" guard asks the submodule's own repository, so the scratch
    # tree needs one. GroundAlignment.cpp is modified after the commit, not before it.
    subprocess.run(["git", "init", "-q"], cwd=root / "PX4-Autopilot", check=True)
    subprocess.run(["git", "add", "-f", "."], cwd=root / "PX4-Autopilot", check=True)
    subprocess.run(
        ["git", "-c", "user.email=probe@example.com", "-c", "user.name=probe", "commit", "-qm", "scratch"],
        cwd=root / "PX4-Autopilot", check=True,
    )


def suite_catches(root, timeout_seconds=900):
    """Run the snapshot suite in the scratch tree; True if it failed, i.e. it caught the mutation."""
    result = subprocess.run(
        [PYTHON, "PX4-Autopilot/test/phase5_session_record_snapshot_test.py"],
        cwd=str(root),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        env={"PATH": "/usr/bin:/bin", "PYTHONPATH": DEFAULT_ROS_PYTHONPATH, "HOME": str(Path.home())},
        timeout=timeout_seconds,
    )
    return result.returncode != 0, result.stdout.decode("utf-8", "replace")


def main():
    with tempfile.TemporaryDirectory(prefix="phase5_mutation_probe_") as work_dir:
        root = Path(work_dir) / "repo"
        root.mkdir()
        build_scratch(root)

        caught, output = suite_catches(root)
        if caught:
            print("baseline suite FAILED before any mutation; the probe cannot conclude anything")
            print(output[-4000:])
            return 1

        print(f"baseline: clean, {len(MUTATIONS)} mutations to apply")

        survivals = []
        for name, relative, needle, replacement in MUTATIONS:
            target = root / relative
            original = target.read_text(encoding="utf-8")

            if needle not in original:
                print(f"  {name:34s} ANCHOR-MISSING (probe must be updated, not the suite)")
                survivals.append(name + " (anchor)")
                continue

            target.write_text(original.replace(needle, replacement, 1), encoding="utf-8")

            try:
                caught, output = suite_catches(root)
            finally:
                target.write_text(original, encoding="utf-8")

            print(f"  {name:34s} {'caught' if caught else 'SURVIVED'}")
            if not caught:
                survivals.append(name)

        print()
        if survivals:
            print(f"FAIL: {len(survivals)} mutation(s) survived the suite: {survivals}")
            return 1

        print(f"OK: all {len(MUTATIONS)} mutations were caught by the snapshot suite")
        return 0


if __name__ == "__main__":
    sys.exit(main())
