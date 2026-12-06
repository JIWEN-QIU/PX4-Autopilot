"""Phase 5 tests for the Commander session handshake and the landing disarm it unlocks.

The post-landing rollout already publishes whether it thinks the aircraft has stopped. What it cannot
do is *decide*: it is a publisher, it can stop, and a topic whose last word is `disarm_ready = true`
says nothing at all once the publisher behind it is gone. Two things were therefore missing, and each
is a separate failure:

  * Nothing tied the release to a session Commander could supervise. The mode manager would run its
    takeoff roll, and the landing auto-disarm that follows a Phase 5 flight would be governed by
    nothing but `COM_DISARM_LAND` -- a timer that measures how long the landing estimate has said
    `landed`, which is not the same question as whether the aircraft stopped.
  * Nothing tied the *disarm* to evidence that was still valid when the decision was made. Reading
    the topic is not the same as being able to account for it.

`runwaytakeoff::Phase5DisarmHandshake` is the boundary's half: one versioned request, one same-
transaction answer, both bound to the PX4 boot, the armed session and the landing geometry the
release rests on. `px4::Phase5DisarmAcceptance` is Commander's half: a session that exists only
because Commander admitted it, held off Commander's own lifecycle facts, and a disarm authorization
that only a fresh, in-protocol, identity-matched approval can produce.

Both are free of PX4 headers so they can be executed on the host, and both are executed here -- not
read. `test/phase5_commander_disarm_harness.cpp` drives them, `phase3_ground_alignment_state_test.py`
remains the reference for the Phase 3 behaviour underneath, and the production `systemlib::Hysteresis`
is compiled from source rather than modelled, because the preflight window is the one place where a
stock behaviour and a legitimate alignment genuinely disagree and a model of it would be a model of
the answer.

Three properties are worth naming, because each is one a plausible simplification gets wrong:

  * **The release is a property of the call graph, not of scheduling.** There are two position-control
    modes that reach the takeoff roll -- the navigated one and the no-navigator one selected when
    `_local_pos.xy_valid` is false. Each has its own guard here, and `checkBoundaryOrdering` fails if
    any `_runway_takeoff.init()` in the file is not preceded by its own release check, so "native
    takeoff cannot precede the installation" cannot be true of one door and false of the other.
  * **The hold has no way to end on its own.** A missing, stale or foreign status keeps the landing
    disarm held *and* raises Commander's own alarm; the harness runs a thousand seconds of silence
    through it and fails if any cycle authorizes or releases. A hold that could be waited out would be
    the timer it replaced.
  * **Only a definite message ends a session.** A disarm, a rearm and a reboot are local facts and
    always clear; a status that is current, in protocol and names another flight is definite and
    clears; anything else -- silence, staleness, an unknown protocol -- holds and alarms instead,
    because "nothing was said" and "this is not your flight" are different statements.

This suite must never start a simulator, and the guards at the end pin the seams this change touches
rather than re-testing the Phase 3 baseline it sits on.
"""

import importlib.util
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"
TEST_DIR = Path(__file__).resolve().parent

RUNWAY_DIR = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "runway_takeoff"
COMMANDER_DIR = PX4_DIR / "src" / "modules" / "commander"
HYSTERESIS_DIR = PX4_DIR / "src" / "lib"

HANDSHAKE_HEADER = RUNWAY_DIR / "Phase5DisarmHandshake.h"
ACCEPTANCE_HEADER = COMMANDER_DIR / "Phase5DisarmAcceptance.h"
ROLLOUT_HEADER = RUNWAY_DIR / "Phase5Rollout.h"
ROLLOUT_SOURCE = RUNWAY_DIR / "Phase5Rollout.cpp"
HYSTERESIS_SOURCE = HYSTERESIS_DIR / "hysteresis" / "hysteresis.cpp"

MODE_MANAGER_SOURCE = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.cpp"
COMMANDER_SOURCE = COMMANDER_DIR / "Commander.cpp"
COMMANDER_HEADER = COMMANDER_DIR / "Commander.hpp"
MSG_CMAKE = PX4_DIR / "msg" / "CMakeLists.txt"
REQUEST_MSG = PX4_DIR / "msg" / "Phase5DisarmHandshakeRequest.msg"
ACK_MSG = PX4_DIR / "msg" / "Phase5DisarmHandshakeAck.msg"
RECORD_MSG = PX4_DIR / "msg" / "Phase5SessionRecord.msg"

HARNESS_SOURCE = TEST_DIR / "phase5_commander_disarm_harness.cpp"

CHECK_LINE = re.compile(r"^CHECK (?P<name>\S+) (?P<verdict>PASS|FAIL)(?: (?P<detail>.*))?$")
SUMMARY_LINE = re.compile(r"^SUMMARY checks=(?P<checks>\d+) failures=(?P<failures>\d+)$")
VALUE_LINE = re.compile(r"^VALUE (?P<name>\S+) (?P<value>\S+)$")
INCLUDE_LINE = re.compile(r'^\s*#\s*include\s+(<[^>]+>|"[^"]+")', re.MULTILINE)

# Each key is a claim this goal makes; the values are the harness observations that would fail if the
# claim stopped being true. A check that exists but is not listed here is a check nobody declared, and
# `test_the_declared_and_emitted_check_sets_are_identical` fails on it -- so a check cannot be quietly
# dropped, and a claim cannot be quietly left uncovered.
EXPECTED_CHECKS = {
    # Acceptance: successful geometry validation installs the handshake at the release, and a
    # rejected release leaves the ordinary path intact. Both halves, on both sides of the contract.
    "a_release_is_admitted_only_for_the_armed_flight_on_current_verified_geometry": (
        "a_valid_current_request_from_the_armed_flight_is_admitted",
        "a_request_is_refused_when_commander_is_not_armed",
        "a_request_naming_another_boot_is_refused",
        "a_request_without_landing_geometry_is_refused",
        "a_request_resting_on_another_flights_geometry_is_refused",
        "a_request_resting_on_stale_geometry_is_refused",
        "a_request_resting_on_refused_geometry_is_refused",
        "a_request_resting_on_geometry_the_publisher_did_not_stamp_is_refused",
        "a_request_written_before_the_arm_cycle_is_refused",
    ),
    # The acceptance is not a flag, it is a binding: one transaction, one flight, one arm cycle. A
    # latest-value topic hands back the previous attempt's answer, and every one of these is a way
    # that answer could be mistaken for this one's.
    #
    # The last two are the arm cycle as distinct from the *count* of arm cycles. The count is
    # Commander's own and a requester has no source for it but the answer being validated, so a
    # requester holding an installation against it is comparing the answer with itself; the cycle is
    # stamped on `vehicle_status` as well, so both sides can read the same value from a source
    # neither one's message writes. A disarm inside one armed life moves it and moves nothing else.
    "an_acceptance_is_bound_to_one_transaction_one_flight_and_one_arm_cycle": (
        "an_acceptance_for_another_transaction_does_not_release",
        "an_acceptance_from_another_flight_does_not_release",
        "an_acceptance_that_is_stale_future_or_unstamped_does_not_release",
        "a_refusal_never_reads_as_a_release",
        "an_acceptance_without_an_armed_generation_does_not_release",
        "an_acceptance_from_an_earlier_arm_cycle_does_not_release",
        "an_acceptance_without_an_arm_cycle_does_not_release",
    ),
    # The boundary re-reads the installation every cycle it holds, because the answer was read once
    # and the flight moves: an arm cycle cannot be undone by anything the answer says.
    "the_release_protocol_rejects_anything_it_cannot_account_for": (
        "the_transaction_is_stable_for_one_flight_and_attempt",
        "a_new_attempt_or_a_new_flight_is_a_new_transaction",
        "an_unknown_protocol_version_is_refused",
        "a_request_without_a_transaction_or_an_identity_is_refused",
        "an_unset_future_or_expired_request_is_refused",
        "a_held_installation_lapses_with_the_flight_it_was_granted_for",
        "a_held_installation_lapses_when_the_arm_cycle_is_not_stated",
    ),
    # The transaction id is a one-way function of the flight and the attempt, so it has no order of
    # its own: a receiver already holding an installation cannot tell an earlier attempt from a later
    # one by looking at the id, and the topic the request arrives on is latest-value, so an earlier
    # attempt can arrive after a later one. The requester's own attempt counter is what supplies the
    # order, and the pair has to agree -- otherwise the binding moves whichever way the delivery went.
    "an_installed_release_moves_forward_on_the_requesters_attempt_order_and_not_on_arrival": (
        "an_earlier_attempt_never_replaces_the_installed_release",
        "a_later_attempt_is_adopted",
        "a_transaction_that_does_not_derive_from_its_attempt_is_refused",
        "a_re_ask_on_the_installed_transaction_is_neither_an_adoption_nor_a_refusal",
    ),
    # Acceptance: suppression rests on Commander's own accepted session and on nothing else. The
    # first check is the one that keeps the parameter's meaning for every flight that never asks.
    "an_accepted_session_is_what_holds_the_landing_disarm": (
        "an_unaccepted_flight_takes_the_stock_path",
        "a_session_awaiting_takeoff_does_not_touch_the_landing_dwell",
        "an_in_flight_session_authorizes_nothing_and_alarms_on_nothing",
        "an_accepted_session_holds_the_landing_disarm_while_the_rollout_asks",
        "a_status_that_withdraws_the_deferral_without_a_stop_is_held_and_alarmed",
        "a_withdrawn_deferral_on_an_unmeasurable_stop_is_held_and_alarmed",
        "mission_completion_does_not_end_a_live_rollout",
        "a_repeat_request_does_not_restart_the_session",
        "a_status_claiming_a_session_does_not_establish_one",
    ),
    # Acceptance: invalid stop evidence raises an operator alarm and cannot cause a timer-only
    # disarm. The last one is the load-bearing check of the whole goal.
    "a_rollout_that_cannot_be_accounted_for_holds_the_disarm_and_alarms": (
        "a_missing_status_holds_the_disarm_and_alarms",
        "a_stale_status_holds_the_disarm_and_alarms",
        "a_foreign_protocol_status_is_not_accountable",
        "an_unaccountable_status_naming_another_flight_holds_without_clearing",
        "an_unmeasurable_stop_holds_the_disarm",
        "the_alarm_clears_when_the_status_returns",
        "a_lost_status_never_becomes_a_timer_disarm",
    ),
    # The same acceptance criterion, on the one status shape that reached this side looking entirely
    # accounted for: current, in protocol, about this flight, deferring, claiming nothing -- and resting
    # on a speed sample Commander cannot read. In every check above the status itself was unaccountable,
    # so this side was told by the message; here the message is silent about the stop and the *sample* is
    # silent too, and the deferral is a block with no way to end. The measurement is re-read here rather
    # than taken from the publisher's own alarm, for the same reason the stop under an approval is. The
    # two checks in the middle are the other side of the line -- a stop that is being measured and simply
    # has not settled -- because an alarm that fires on the ordinary rollout means nothing.
    "a_stop_this_side_cannot_read_holds_the_disarm_and_alarms": (
        "a_deferral_over_an_expired_sample_holds_the_disarm_and_alarms",
        "every_way_a_stop_sample_can_be_unreadable_is_held_and_alarmed",
        "a_speed_still_above_the_bound_is_a_hold_and_not_a_fault",
        "a_settled_sample_short_of_the_dwell_is_a_hold_and_not_a_fault",
        "a_current_sample_lifts_the_fault_without_approving_anything",
    ),
    # Acceptance: only valid speed below the bound, continuously, permits the disarm -- and the
    # authorization is re-made every cycle rather than latched when it was first seen.
    "only_a_matched_approval_reaches_the_landing_disarm": (
        "a_matched_approval_is_the_only_authorization",
        "an_approval_from_another_flight_does_not_authorize",
        "an_approval_alongside_the_stop_evidence_alarm_does_not_authorize",
        "an_approval_for_another_release_or_arm_cycle_does_not_authorize",
        "an_approval_that_names_the_installed_release_is_still_read_after_a_refusal",
        "the_stop_is_revalidated_from_the_sample_the_approval_rests_on",
        "a_readiness_the_evidence_does_not_cover_never_reaches_the_disarm",
        "a_readiness_a_regressed_sample_cannot_carry_never_reaches_the_disarm",
        "the_same_approval_is_read_once_the_sample_is_current",
        "the_approval_is_withdrawn_when_the_status_lapses",
        "an_approval_before_takeoff_neither_authorizes_nor_holds",
    ),
    # Acceptance: suppression clears on disarm, abort, rearm and exit from Phase 5, while manual, kill
    # and emergency disarm remain available -- and on nothing else. Every negative here is what makes
    # the clears safe: a message this side cannot account for ends nothing, however long it stands, and
    # the message that may end a session is the one that names this flight and reports that its own
    # session is over.
    #
    # The reboot clear is deliberately *not* claimed here. A reboot ends the session by ending the
    # process that holds the record, which is a fact of memory rather than of any message, so there is
    # no branch to drive and no check that could be honest about one; what the checks below do cover is
    # the topic-named boot that used to stand in for it, and that one must never end a session.
    "the_session_clears_on_local_lifecycle_and_on_a_verified_exit_only": (
        "a_disarm_clears_the_session",
        "a_rearm_clears_the_session",
        "a_rearm_while_the_boundary_asks_still_reports_the_clear",
        "the_session_the_rearm_opened_is_admitted_on_the_next_cycle",
        "a_foreign_boot_never_ends_a_live_session",
        "an_invalid_geometry_verdict_never_ends_a_live_session",
        "a_stale_geometry_verdict_never_ends_a_live_session",
        "a_persistent_mismatch_holds_and_alarms_without_ending_the_session",
        "a_zero_identity_status_never_ends_a_live_session",
        "leaving_phase5_clears_the_session",
        # The pre-takeoff exit, and the three things that must not be mistaken for it. The two
        # channels are not interchangeable: after takeoff the rollout status can say the session
        # ended, but before takeoff `session_active` is false for a session that has merely not
        # latched yet, so an ending there has to be stated by the session's own record. The negative
        # checks are the four seconds of a silent status that the bound on `session_active` was there
        # for, the same silence with the record still `Armed` -- the state the release is installed in,
        # where `valid` is false -- and a record naming another flight.
        "a_session_that_ends_before_takeoff_is_not_still_accepted",
        "a_silent_status_alone_does_not_end_a_session_before_takeoff",
        "a_session_waiting_for_its_handoff_is_not_ended_by_a_silent_status",
        "a_record_from_another_flight_does_not_end_a_session",
        "a_takeoff_after_an_exit_before_takeoff_is_the_stock_path",
        "a_single_mismatched_message_does_not_end_the_session",
        "an_unaccountable_status_never_clears_the_session",
        "a_cleared_session_returns_the_stock_path",
        "no_state_reaches_the_disarm_without_a_matched_approval",
    ),
    # Step 9, measured rather than argued, against the production Hysteresis: the stock window is
    # shorter than a legitimate alignment, and a provably active one restarts it -- restart, not
    # suppress, and not a global disable.
    "a_provably_active_alignment_restarts_the_preflight_window_without_disabling_it": (
        "the_stock_preflight_window_preempts_a_long_alignment",
        "a_provably_active_alignment_holds_the_window_open",
        "the_window_runs_down_once_the_alignment_stops",
        "a_stalled_alignment_restores_the_ordinary_window",
    ),
    # Step 5's ordering property, as a property of the call graph rather than of a schedule, plus the
    # other direction: no path reaches an automatic landing disarm except through this policy.
    "no_takeoff_path_reaches_the_roll_without_the_release_and_no_other_path_reaches_the_disarm": (
        "the_boundary_sources_are_readable",
        "the_release_handshake_sits_between_the_geometry_gate_and_the_takeoff_roll",
        "every_takeoff_initialisation_is_guarded_by_its_own_release_check",
        "every_release_hold_commands_no_motion",
        "commander_answers_every_request_it_reads",
        "commander_commits_the_session_before_it_answers_the_request",
        "the_release_is_answered_independently_of_the_auto_disarm_parameters",
        "the_approval_is_consumed_through_the_ordinary_disarm_entry_point",
        "the_kill_switch_disarm_does_not_pass_through_the_phase5_approval",
        "there_is_one_automatic_landing_disarm",
    ),
    # The session outlives the asking. The boundary requests once per cycle only while it waits for the
    # release, so every cycle that matters -- the rollout, and the landing that ends it -- runs with no
    # request on the topic at all. These are the checks that fail if a silent cycle is read as a
    # changed flight, which is a state the whole feature is inert in: cleared on the first silent
    # cycle, unaccountable and alarming thereafter, with the disarm it exists to permit unreachable.
    "the_session_survives_the_boundary_stopping_its_requests": (
        "a_healthy_rollout_stays_accountable_after_the_boundary_stops_asking",
        "the_boundary_going_quiet_is_not_read_as_a_reboot",
        "a_stop_that_becomes_ready_after_the_boundary_stopped_asking_still_authorizes",
    ),
}

# The measured quantities, with the value each is asserted to have. Kept separate from the claims so
# a number can be argued about on its own.
EXPECTED_VALUES = {
    # `Phase5DisarmAcceptance::STATE_AWAITING_TAKEOFF`.
    "awaiting_takeoff_state": 1.0,
    # A thousand cycles of one second, all of them held.
    "seconds_held_without_a_status": 1000.0,
    # `COM_SPOOLUP_TIME` 1 s + `COM_DISARM_PRFLT` 10 s, as the production Hysteresis measures it.
    "preflight_window_us": 11_000_000.0,
    # Two position-control modes reach `_runway_takeoff.init()`, so there are two doors and two
    # guards and two holds.
    "takeoff_doors": 2.0,
    "release_hold_blocks": 2.0,
    # The Phase 5 approval, and the stock landed dwell. A third would be an unsupervised route.
    "landing_disarm_calls": 2.0,
    # The quiet run the session has to survive: 200 cycles with the boundary silent, which is more
    # than the whole of a rollout at the 20 ms the harness advances each cycle.
    "quiet_cycles": 200.0,
}

# What the two policies and their harness are allowed to include. Both types are executed on the host,
# so an include that only resolves inside the firmware would take them out of test reach entirely --
# and silently, since the firmware build would still succeed.
PERMITTED_INCLUDES = {
    HANDSHAKE_HEADER: {"<cstdint>"},
    ACCEPTANCE_HEADER: {
        "<cstdint>",
        # The landing session's own state numbering, which the pre-takeoff end condition is decided
        # against. Read from the type the mode manager publishes the record *from* rather than
        # restated, so a state added to the session cannot quietly become one this side reads as
        # "no session is open".
        '"../fw_mode_manager/runway_takeoff/LandingSession.h"',
        '"../fw_mode_manager/runway_takeoff/Phase5DisarmHandshake.h"',
        '"../fw_mode_manager/runway_takeoff/Phase5Rollout.h"',
    },
}

HARNESS_PERMITTED_INCLUDES = {
    '"Phase5DisarmAcceptance.h"',
    '"Phase5DisarmHandshake.h"',
    '"Phase5Rollout.h"',
    "<hysteresis/hysteresis.h>",
    "<cmath>",
    "<cstdint>",
    "<cstdio>",
    "<cstring>",
    "<string>",
    "<vector>",
}

# The one type `systemlib::Hysteresis` needs from the PX4 tree. It is supplied as a host header so the
# class itself can be compiled from source unmodified -- the point of the preflight checks is that
# they measure the timer the firmware runs, and a re-implementation of it would measure nothing.
HRT_SHIM = """#pragma once
// Host shim for the clock type `systemlib::Hysteresis` uses. Compiled from `src/lib/hysteresis`
// unmodified; only the type is supplied here.
#include <cstdint>
typedef uint64_t hrt_abstime;
"""


def msg_fields(path):
    """The field names a `.msg` declares, ignoring comments and constants.

    Parsed rather than substring-matched because the question these tests ask is what a topic
    *carries*: the request's own comment says the word "geometry", and a substring search would
    either fail on the prose or, worse, be satisfied by it.
    """
    fields = set()

    for line in path.read_text(encoding="utf-8").splitlines():
        code = line.split("#", 1)[0].strip()
        if not code or "=" in code:
            continue
        parts = code.split()
        if len(parts) >= 2:
            fields.add(parts[-1])

    return fields


def build_and_run_harness(timeout_seconds=600):
    """Compile both production policies with the harness and run it.

    Built on every run rather than cached: a stale binary would let these tests pass against source
    that no longer exists, which is the failure mode the suite exists to prevent.
    """
    with tempfile.TemporaryDirectory(prefix="phase5_commander_") as work_dir:
        work = Path(work_dir)
        binary = work / "phase5_commander_disarm"

        shim_dir = work / "shim" / "drivers"
        shim_dir.mkdir(parents=True)
        (shim_dir / "drv_hrt.h").write_text(HRT_SHIM, encoding="utf-8")

        compile_result = subprocess.run(
            [
                "g++",
                "-std=gnu++17",
                "-O1",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-I", str(work / "shim"),
                "-I", str(HYSTERESIS_DIR),
                "-I", str(RUNWAY_DIR),
                "-I", str(COMMANDER_DIR),
                "-o", str(binary),
                str(HARNESS_SOURCE),
                str(HYSTERESIS_SOURCE),
                str(ROLLOUT_SOURCE),
            ],
            cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout_seconds,
        )
        if compile_result.returncode != 0:
            raise AssertionError(
                "the Phase 5 Commander disarm harness did not compile against the production "
                "policies and the production Hysteresis:\n"
                + compile_result.stdout.decode("utf-8", "replace")
            )

        return subprocess.run(
            [str(binary), str(MODE_MANAGER_SOURCE), str(COMMANDER_SOURCE)],
            cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout_seconds,
        )


class Phase5CommanderDisarmTest(unittest.TestCase):
    """Behavioural snapshot of the Commander handshake and the landing disarm it unlocks."""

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

    def observed(self, name):
        self.assertIn(name, self.observations, "the harness did not emit a check named %r" % name)
        return self.observations[name][0]

    def detail(self, name):
        return self.observations[name][1]

    # ------------------------------------------------------------------ the harness itself

    def test_the_harness_ran_and_reported_a_summary(self):
        self.assertIsNotNone(self.summary, "the harness produced no SUMMARY line:\n" + self.output)

    def test_the_harness_compiled_and_ran_clean(self):
        self.assertIsNotNone(self.summary)
        checks, failures = self.summary
        self.assertEqual(failures, 0, "the harness reported failures:\n" + self.output)
        self.assertGreater(checks, 0)

    def test_the_declared_and_emitted_check_sets_are_identical(self):
        declared = {name for names in EXPECTED_CHECKS.values() for name in names}
        emitted = set(self.observations)

        self.assertEqual(
            sorted(emitted - declared),
            [],
            "the harness emits checks no claim declares, so nothing would fail if they stopped "
            "being true",
        )
        self.assertEqual(
            sorted(declared - emitted),
            [],
            "a declared claim has no check behind it, so the claim is not being tested",
        )

    def test_the_harness_and_its_subjects_only_include_host_headers(self):
        """The include set is why the policies can be executed off-target, so it is pinned."""
        for path, permitted in PERMITTED_INCLUDES.items():
            found = set(INCLUDE_LINE.findall(path.read_text(encoding="utf-8")))
            self.assertEqual(
                found,
                permitted,
                "%s gained an include that makes it unusable off-target" % path.name,
            )

        harness_includes = set(INCLUDE_LINE.findall(HARNESS_SOURCE.read_text(encoding="utf-8")))
        self.assertEqual(
            harness_includes,
            HARNESS_PERMITTED_INCLUDES,
            "the harness gained an include that is not in its permitted set",
        )

    def test_every_claim_holds(self):
        for claim, names in EXPECTED_CHECKS.items():
            for name in names:
                with self.subTest(claim=claim, check=name):
                    self.assertTrue(self.observed(name), "%s: %s" % (name, self.detail(name)))

    # --------------------------------------------------------------- the measured values

    def test_the_missing_status_hold_never_ends(self):
        self.assertEqual(self.values.get("seconds_held_without_a_status"), 1000.0)
        self.assertTrue(self.observed("a_lost_status_never_becomes_a_timer_disarm"))

    def test_the_preflight_window_is_the_stock_eleven_seconds(self):
        self.assertEqual(self.values.get("preflight_window_us"), 11_000_000.0)

    def test_two_doors_reach_the_takeoff_roll_and_both_are_guarded(self):
        self.assertEqual(self.values.get("takeoff_doors"), 2.0)
        self.assertEqual(self.values.get("release_hold_blocks"), 2.0)
        self.assertTrue(self.observed("every_takeoff_initialisation_is_guarded_by_its_own_release_check"))

    def test_there_is_one_automatic_landing_disarm(self):
        self.assertEqual(self.values.get("landing_disarm_calls"), 2.0)
        self.assertTrue(self.observed("there_is_one_automatic_landing_disarm"))

    def test_the_awaiting_takeoff_state_is_the_one_the_header_declares(self):
        self.assertEqual(self.values.get("awaiting_takeoff_state"), 1.0)

    # ------------------------------------------------------------------------ the seams

    def test_the_request_and_ack_topics_are_registered(self):
        registered = MSG_CMAKE.read_text(encoding="utf-8")
        self.assertIn("Phase5DisarmHandshakeRequest.msg", registered)
        self.assertIn("Phase5DisarmHandshakeAck.msg", registered)

    def test_the_topics_carry_exactly_the_fields_the_protocol_needs(self):
        """Field sets, not substrings: the point of the request carrying no geometry claim is that a
        *field* would be the claim, and that is what has to be absent."""
        request_fields = msg_fields(REQUEST_MSG)
        ack_fields = msg_fields(ACK_MSG)

        self.assertEqual(
            request_fields,
            {"timestamp", "protocol_version", "transaction_id", "attempt", "px4_boot_nonce",
             "armed_session_id"},
            "the request cannot be bound to a flight and a transaction with any less, and must not "
            "vouch for its own evidence with any more; `attempt` is the one addition, and it is not "
            "evidence -- it is the requester's own count of which attempt the transaction derives, "
            "which is the only way a receiver holding an installation can tell a later attempt from an "
            "earlier one, since the id alone has no order",
        )
        self.assertEqual(
            ack_fields,
            {"timestamp", "protocol_version", "transaction_id", "px4_boot_nonce", "armed_session_id",
             "armed_generation", "armed_since_us", "accepted", "refusal"},
            "the ack has to echo the identity and the transaction, add Commander's own generation, and "
            "name the arm cycle it is answering in: the generation is Commander's private count, so a "
            "boundary can only hold an installation against a moment it can also read for itself",
        )

    def test_the_two_sides_agree_on_the_protocol_version_and_the_refusals(self):
        """A version the two sides disagree about would make every request unanswerable, and a
        refusal code would stop meaning what the other side thinks it means."""
        header = HANDSHAKE_HEADER.read_text(encoding="utf-8")
        ack_source = ACK_MSG.read_text(encoding="utf-8")
        request_source = REQUEST_MSG.read_text(encoding="utf-8")

        declared = re.search(r"kProtocolVersion\s*=\s*(\d+)", header)
        self.assertIsNotNone(declared)
        version = declared.group(1)
        self.assertIn("uint8 PROTOCOL_VERSION = %s" % version, request_source)
        self.assertIn("uint8 PROTOCOL_VERSION = %s" % version, ack_source)

        # `DEFERRED`, `BEFORE_ARM` and `TRANSACTION_ORDER` are as load-bearing as the eight above and
        # are three different facts: one is this side's own record not having moved yet, one is a
        # request written for the flight before this one, and one is a request whose transaction is not
        # the one its own attempt counter derives -- or is not later than the installation already
        # held. A boundary that could not tell any of them from an acceptance would install a release
        # Commander never granted, and one that could not tell them from a refusal would give up on a
        # request that is perfectly good.
        for name in ("NONE", "PROTOCOL", "NO_TRANSACTION", "NO_IDENTITY", "TIME", "NOT_ARMED",
                     "GEOMETRY", "GEOMETRY_STALE", "DEFERRED", "BEFORE_ARM", "TRANSACTION_ORDER"):
            self.assertIn("REFUSAL_%s" % name, ack_source,
                          "the ack cannot report a refusal Commander has a reason for")
        for name, value in (("NONE", 0), ("PROTOCOL", 2), ("NO_TRANSACTION", 3), ("NO_IDENTITY", 4),
                            ("TIME", 5), ("NOT_ARMED", 6), ("GEOMETRY", 7), ("GEOMETRY_STALE", 8),
                            ("DEFERRED", 9), ("BEFORE_ARM", 10), ("TRANSACTION_ORDER", 11)):
            self.assertIn("REFUSAL_%s = %d" % (name, value), ack_source)
            self.assertIn("%s = %d" % (name, value), header)

    def test_commander_counts_the_arm_cycles_itself(self):
        """The armed generation is the one fact about the flight no publisher can assert, and it is
        what the accepted session is bound to -- so it must be Commander's own counter, bumped on
        Commander's own arm success rather than read from a topic."""
        header = COMMANDER_HEADER.read_text(encoding="utf-8")
        source = COMMANDER_SOURCE.read_text(encoding="utf-8")

        self.assertIn("_armed_generation", header)
        self.assertIn("uint64_t _armed_generation", header.replace("\n\t", " ").replace("  ", " "))
        self.assertIn("_armed_generation", source)
        # Bumped where the arm command succeeds, not where a message says the flight is armed.
        arm_success = source.find("_status_changed = true;")
        self.assertNotEqual(arm_success, -1, "the arm success path moved; the generation bump has to follow it")
        window = source[max(0, arm_success - 2000):arm_success]
        self.assertIn("++_armed_generation;", window, "the generation must be bumped on the arm edge")
        # And the member itself must never be assigned from anything the publisher says. Matched as a
        # whole identifier -- `disarm_armed_generation` and `record.armed_generation` are other
        # people's fields carrying the same word, and neither of them is this counter.
        writes = re.findall(r"(?<![\w.])_armed_generation\s*=(?!=)", source)
        self.assertEqual(writes, [], "the generation is Commander's own count, never an assignment")

    def test_commander_reads_the_landing_geometry_from_its_own_subscription(self):
        """The request deliberately carries no geometry claim. Commander has to decide on evidence it
        read itself, because a request that vouched for its own evidence is evidence of nothing."""
        header = COMMANDER_HEADER.read_text(encoding="utf-8")
        source = COMMANDER_SOURCE.read_text(encoding="utf-8")

        self.assertIn("_phase5_landing_target_sub", header)
        subscription = source.find("_phase5_landing_target_sub.update(")
        self.assertNotEqual(subscription, -1, "Commander must read the landing target itself")
        admission = source.find("Handshake::admitRequest(", subscription)
        self.assertNotEqual(admission, -1)
        geometry = source.find("_phase5_geometry_valid", subscription)
        self.assertNotEqual(geometry, -1)
        self.assertLess(subscription, admission, "the geometry has to be read before it is used")
        self.assertLess(subscription, geometry)

    def test_the_binding_is_never_sourced_from_the_request_it_judges(self):
        """`Phase5DisarmAcceptance::Local::identity` is read on every cycle, not only on the cycle a
        request arrives: it decides the reboot clear, whether a repeat request is this session's, and
        whether a status is about this flight at all.

        It must be Commander's own, because the request is judged *against* it. Filled in from the
        request's claim it would be a value compared with itself -- `matches` would agree
        unconditionally, and every identity check in the handshake and in the policy would be
        checking nothing. So the two sources are the session Commander already holds and, before
        there is one, the landing-geometry publisher -- a different topic, read by this side, that
        the boundary validated the release against independently. Neither is a message under
        judgement, which is also what makes a silent cycle a no-op: the boundary stops asking as soon
        as the release is installed, so the cycle after that must yield the flight already held.
        """
        source = COMMANDER_SOURCE.read_text(encoding="utf-8")

        self.assertNotIn(
            "local.identity = request.identity;",
            source,
            "a binding taken from the request it judges is a self-comparison, and the boot nonce, the "
            "session id and the geometry identity all rest on it",
        )

        held = source.find("local.identity = _phase5_acceptance.identity;")
        self.assertNotEqual(held, -1, "while a session is held the binding is the session's own flight")
        independent = source.find("local.identity = geometry.identity;")
        self.assertNotEqual(
            independent,
            -1,
            "before a session exists the binding has to come off a source this side read itself, or "
            "the release would be admitted on the requester's word about which flight it is",
        )
        guarded = source.rfind("Acceptance::inSession(_phase5_acceptance.state)", 0, held)
        self.assertNotEqual(guarded, -1, "the held-session branch has to be the guarded one")
        self.assertLess(guarded, held)
        self.assertLess(held, independent, "the held session is the narrower source")

        # ... and it is judged against the binding, not against the claim. The flight handed to the
        # shared predicate is Commander's own, with the arm edge beside it.
        admission = source.find("Handshake::admitRequest(request,")
        self.assertNotEqual(admission, -1, "the admission has to go through the shared predicate")
        window = source[admission:admission + 220]
        self.assertIn("local.identity", window, "the request is judged against this side's binding")
        self.assertNotIn("request.identity", window, "and never against its own claim")
        self.assertIn("_phase5_arm_edge_us", window,
                      "the moment this side armed is what a request from the flight before fails on")

        # The arm edge is Commander's own stamp, taken where the generation is bumped rather than
        # where a message says the vehicle is armed -- between the bump and the status change, which
        # is the arm-success path itself. And it is the *same* value this side publishes on
        # `vehicle_status.armed_time` rather than a second reading of the clock, because the boundary
        # holds an installation against the moment it reads there: two readings of one arm cycle would
        # be two numbers, and every takeoff would be held waiting for them to agree.
        bump = source.find("++_armed_generation;")
        edge = source.find("_phase5_arm_edge_us = _vehicle_status.armed_time;")
        changed = source.find("_status_changed = true;", bump if bump != -1 else 0)
        self.assertNotEqual(bump, -1, "the arm edge moved; the stamp has to follow it")
        self.assertNotEqual(edge, -1, "the moment this side armed is what refuses a replayed request")
        self.assertNotEqual(changed, -1)
        self.assertLess(bump, edge, "the stamp belongs to the arm edge, not to a message")
        self.assertLess(edge, changed, "and to the arm-success path, before the change is reported")

        # The model in the harness takes the same branch, so a change to either is a change to a test
        # rather than a silent divergence between the policy and the thing that drives it.
        harness = HARNESS_SOURCE.read_text(encoding="utf-8")
        self.assertIn("local.identity = record.identity;", harness)
        self.assertIn("local.identity = geometry.identity;", harness)
        self.assertNotIn("local.identity = claimed;", harness)

    def test_the_suppression_follows_the_local_session_and_not_the_topic(self):
        """`session_active` on the topic may hold a session open or end one after takeoff, but it may
        never *establish* one -- so the hold Commander applies comes from its own verdict."""
        source = COMMANDER_SOURCE.read_text(encoding="utf-8")

        self.assertIn("_phase5_acceptance", COMMANDER_HEADER.read_text(encoding="utf-8"))
        self.assertIn("phase5.suppress_landing_disarm", source)
        # The stock dwell must be the branch that runs when the policy does not hold.
        suppressed = source.find("if (phase5_holds)")
        stock = source.find("_auto_disarm_landed.set_hysteresis_time_from(false, _param_com_disarm_land.get()")
        self.assertNotEqual(suppressed, -1)
        self.assertNotEqual(stock, -1)
        self.assertLess(suppressed, stock, "the hold has to be decided before the stock dwell is armed")

    def test_the_phase3_activity_proof_is_bounded_and_local(self):
        """The preflight correction reads Phase 3's own state, with a finite age bound. It is not a
        Phase 5 suppression and not a global disable of the parameter."""
        source = COMMANDER_SOURCE.read_text(encoding="utf-8")
        header = COMMANDER_HEADER.read_text(encoding="utf-8")

        self.assertIn("_ground_alignment_status_sub", header)
        self.assertIn("phase3_alignment_active(", source)
        # A bound, not an unbounded extension: a finite age compared against an observed stamp.
        bound = re.search(r"kPhase3ActivityMaxAgeUs\s*=\s*([\d']+)", header)
        self.assertIsNotNone(bound, "the activity proof has no age bound")
        self.assertEqual(bound.group(1).replace("'", ""), "500000",
                         "the bound is the shared sample TTL, not a new number")
        self.assertIn("_phase3_alignment_last_active_us", header)

        # A publish is not a proof. A status can be republished every cycle, forever, by a publisher
        # whose alignment has stopped or whose bridge has stopped asking, and freshness alone cannot
        # tell that from a vehicle mid-alignment -- so the proof also requires the alignment's own
        # accepted-request counter to be moving. It is the one field on the topic that can only
        # advance when the alignment genuinely takes a new request.
        self.assertIn("status.accepted_sequence", source)
        progress = re.search(r"kPhase3ProgressMaxAgeUs\s*=\s*([\d']+)", header)
        self.assertIsNotNone(progress, "the proof has no bound on how long a stalled frame can hold it")
        self.assertEqual(progress.group(1).replace("'", ""), "2500000",
                         "the bound has to clear the bridge's request TTL with margin, or a live "
                         "alignment would be refused between requests")
        self.assertIn("_phase3_alignment_sequence_us", header)
        # The watermark moves when the sequence moves, and the bound is measured from it -- not from
        # the publish time, which is what the republished frame would refresh.
        watermark = source.find("if (status.accepted_sequence != _phase3_alignment_sequence)")
        self.assertNotEqual(watermark, -1, "the sequence has to be compared, not merely read")
        self.assertIn("_phase3_alignment_sequence_us = now;", source[watermark:watermark + 160])
        stalled = source.find("now - _phase3_alignment_sequence_us > kPhase3ProgressMaxAgeUs")
        self.assertNotEqual(stalled, -1, "the progress bound has to be applied to the watermark")

        # The protocol, for the same reason the Phase 5 statuses are versioned: an unknown state
        # machine that happens to use the same number for ACTIVE proves nothing.
        self.assertIn("status.protocol_version != ground_alignment_status_s::PROTOCOL_VERSION", source)

        # The identity latch is bound to one armed life, and an arm cycle *resets* it. A latch that
        # only ever refused would make the proof unavailable to every flight after the first, which
        # is a correction that silently stops correcting; a latch that never reset would let the arm
        # before this one hold this one's window open.
        self.assertIn("_phase3_alignment_generation != _armed_generation", source)
        self.assertIn("_phase3_alignment_ever_active = false;", source)
        # And the correction is a restart of the ordinary window, not a suppression and not a
        # disable: the window is re-armed at the same parameter-derived bound either way.
        self.assertIn("_auto_disarm_landed.set_state_and_update(false, now);", source)
        self.assertNotIn("disable_auto_disarm = true", source)
        self.assertNotIn("COM_DISARM_PRFLT) = 0", source)

    def test_commander_reads_the_session_record_the_exit_is_decided_on(self):
        """A session accepted at the boundary and never taken off is ended by the landing session's
        own record: an explicit statement, under this flight's identity, that no session is open.

        The policy half executes -- the harness drives all four sides of it and the takeoff that
        follows -- but the harness *plays* Commander, so the policy can only ever see what this side
        feeds it. The wiring is therefore the part that has to be pinned, and it is pinned as the
        three facts that make the branch a behaviour rather than a claim: the record is subscribed;
        it is read before the decision that uses it and on the same cycle; and the field carrying
        the lifecycle travels while `valid` does not. `valid` is false in the `Armed` state the
        release is installed in, so a reader holding that flag would end an accepted session on
        every cycle the aircraft spent waiting on the runway -- the unlatched window, which is what
        the whole alignment is spent in.

        `copy` and not `update`, unlike the handshake's acknowledgement: the record is published by
        the mode manager every cycle, so a cycle that found nothing has to keep the record it holds
        rather than read as "no record", which for this branch would be indistinguishable from a
        session that closed.
        """
        header = COMMANDER_HEADER.read_text(encoding="utf-8")
        source = COMMANDER_SOURCE.read_text(encoding="utf-8")

        self.assertIn("_phase5_session_record_sub", header)
        read = source.find("_phase5_session_record_sub.copy(")
        self.assertNotEqual(read, -1, "Commander has to read the landing session's record itself")
        self.assertNotIn("_phase5_session_record_sub.update(",
                         source,
                         "the record is published every cycle, so a silent cycle must not clear it")

        decision = source.find("Acceptance::evaluate(")
        self.assertNotEqual(decision, -1)
        self.assertLess(read, decision, "the record has to be read before the decision that uses it")

        # The view, field for field: the stamp the freshness bound is measured from, the protocol,
        # the two fields that make the record this flight's, and the state. The absence of `valid`
        # from this list is the decision, not an omission.
        window = source[read:decision]
        for carried in ("session.timestamp = session_message.timestamp;",
                        "session.protocol_version = session_message.protocol_version;",
                        "session.identity.px4_boot_nonce = session_message.px4_boot_nonce;",
                        "session.identity.armed_session_id = session_message.armed_session_id;",
                        "session.state = session_message.state;"):
            self.assertIn(carried, window, "the record's fields have to reach the view verbatim")
        self.assertNotIn("session.valid", source)

        # And the view is what the decision is handed, in the one call: a record read and not passed
        # is a record that ends nothing.
        call = source[decision:decision + 260]
        self.assertIn("session,", call, "the record has to travel into the decision")
        self.assertLess(call.index("status,"), call.index("session,"),
                        "the record travels beside the status, in the order the signature declares")

        # The wire, from this side: one message, one protocol number, and a reader that refuses a
        # record from any other. A drifting constant fails closed, but silently and in exactly the
        # window this branch exists for, so the two are compared rather than assumed.
        acceptance = ACCEPTANCE_HEADER.read_text(encoding="utf-8")
        version = re.search(r"kSessionRecordProtocolVersion\s*=\s*(\d+)", acceptance)
        self.assertIsNotNone(version, "the policy has no protocol bound on the record")
        self.assertIn("uint8 PROTOCOL_VERSION = %s" % version.group(1),
                      RECORD_MSG.read_text(encoding="utf-8"),
                      "the record's protocol number has to be the one the reader accepts")
        self.assertIn("session.protocol_version == kSessionRecordProtocolVersion", acceptance)
        # Identity-matched, or a record naming another flight would end this one -- the same refusal
        # the status gets, for the same reason: a message about another vehicle says nothing here.
        self.assertIn("session.identity.matches(record.identity)", acceptance)
        # And the ending is read off the *state*, in the record's own numbering, which is where
        # "this session closed" is separable from "this session has not latched yet".
        self.assertIn("runwaytakeoff::LandingSession::State::Idle", acceptance)
        self.assertIn("runwaytakeoff::LandingSession::State::Invalid", acceptance)

    # ------------------------------------------------------------------------ the suite

    def test_the_verifier_will_discover_this_suite(self):
        """`scripts/verify_phase5.py` finds tests by filename, so the name is the registration.

        Executed rather than pattern-matched. An earlier version of this test asserted only that the
        file was named `*_test.py`, contained `phase5`, and that the verifier's source mentioned
        `_test.py` -- all of which stay true if the verifier's search roots are changed so that it
        never looks in `PX4-Autopilot/test` at all. It would have reported success while the suite it
        guards was never run. The verifier's own discovery function is importable, so it is called.
        """
        name = Path(__file__).name
        self.assertTrue(name.endswith("_test.py"))
        self.assertIn("phase5", name)

        spec = importlib.util.spec_from_file_location("verify_phase5_under_test",
                                                      REPO_ROOT / "scripts" / "verify_phase5.py")
        module = importlib.util.module_from_spec(spec)
        # Registered before exec because the verifier defines dataclasses, which resolve their module
        # out of `sys.modules` while the class body is being processed.
        sys.modules[spec.name] = module
        spec.loader.exec_module(module)

        discovered = {Path(str(entry.get("path") or entry.get("source_relpath") or entry)).name
                      for entry in module.discover_phase5_tests(REPO_ROOT)}

        self.assertIn(name, discovered,
                      "the verifier does not discover this suite, so nothing it checks is run")

    def test_the_suite_never_starts_a_simulator(self):
        # Assembled rather than written out, so this check does not match its own source.
        source = Path(__file__).read_text(encoding="utf-8")
        for forbidden in ("px4" + "_sitl", "gaz" + "ebo", "sim" + "_vehicle", "make px" + "4"):
            self.assertNotIn(forbidden, source, "this suite must not start a simulator")

    def test_the_suite_is_independent_of_the_working_directory(self):
        """`scripts/verify_phase5.py` runs its entries with the repository root as cwd, and a
        developer runs them from the package directory. Both have to work, so every path here is
        anchored to this file rather than to the process's cwd."""
        source = Path(__file__).read_text(encoding="utf-8")
        self.assertIn("REPO_ROOT = Path(__file__).resolve().parents[2]", source)
        self.assertIn("TEST_DIR = Path(__file__).resolve().parent", source)
        # No module-level path is built from a bare relative literal.
        self.assertNotRegex(source, r'=\s*Path\("(?!\.\.)')

    def test_the_preflight_check_drives_the_production_hysteresis(self):
        """The preflight window is the one place a stock behaviour and a legitimate alignment
        disagree. It is measured against the timer the firmware runs, compiled from source -- a
        re-implementation would measure the re-implementation."""
        self.assertTrue(HYSTERESIS_SOURCE.exists())
        harness = HARNESS_SOURCE.read_text(encoding="utf-8")
        self.assertIn("systemlib::Hysteresis", harness)
        self.assertIn("set_hysteresis_time_from", harness)
        self.assertIn("set_state_and_update", harness)


if __name__ == "__main__":
    unittest.main()
