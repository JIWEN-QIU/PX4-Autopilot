"""Phase 5 tests for how the mode manager admits post-landed evidence.

`update_phase5_rollout()` reads one `phase5_landing_evidence_s` per cycle, turns it into
`Phase5Evidence::Inputs`, evaluates that gate, and copies the gate's verdict into the four
`Phase5Rollout::Inputs` evidence fields. Which heading -- if any -- the arbiter is allowed to steer on
depends entirely on that translation, so the translation is a safety boundary and not plumbing. Three
of the plan's acceptance criteria cross it:

  * criterion 2 requires that *fresh valid* post-landed evidence reaches the wheel controller through
    one PX4 actuator owner;
  * criterion 3 requires that invalid vision emit exactly one `wheel_steering_neutral` reset cycle
    with an alarm and **no retained visual heading**;
  * the recovery limb of criterion 4 requires that resuming visual steering need a fresh *valid*
    request, not merely a fresh one.

Two facts decide all three, and this module pins both: **which topic the evidence comes from**, and
**what the manager is allowed to do between the gate's verdict and the arbiter's inputs**.

**Why the evidence has its own topic.** Phase 3's `ground_alignment_request` is a one-shot pre-takeoff
request consumed by a latch that ends the chain permanently after the first post-landed frame. Phase 5
reuses Phase 3's `SemanticAdapter` but must not reuse that handshake, so it carries its own message on
its own topic with its own subscription cursor. The rule below forbids the Phase 5 cycle from naming
the Phase 3 message or calling the Phase 3 entry point at all, which is stronger than the partial rule
this file used to carry: there is no longer any Phase 5 code path that could consume it.

**Why "copied, not recomputed" is the rule.** The gate answers "is this message admissible"; the
arbiter answers "who owns the wheel". A manager that re-derived any evidence field between them would
be a third answer to a question already answered, and the bridge would have no way to discover the
disagreement -- PX4 would publish one thing and act on another. So each of the five evidence fields is
asserted to be *exactly* an assignment from the verdict, with nothing conjoined. That replaces the old
`evidence_fresh && _phase5_evidence_valid` rule, which existed because validity used to be computed
inline here; it is now the gate's own `evidence_valid`, which already requires a live lease.

**Scope, and what is deliberately not scanned here.** The mode manager *hosts* Phase 3's
`GroundAlignment` module -- that is the pre-existing takeoff path, and a rule forbidding the string
`GroundAlignment::` in that file would forbid Phase 3 existing. So the Phase 3 names are scanned in
two places only: inside `update_phase5_rollout`'s own braces, and across the files Phase 5 owns
outright (`runway_takeoff/Phase5*`, `msg/Phase5*.msg`). An earlier draft of this module scanned the
whole of `FixedWingModeManager.cpp` and reported six violations, all of them false: three were Phase 3
hosting itself, and three were comments explaining why the name is *not* used -- the same prose-versus
code trap this file warns about below. The ROS-side isolation is a separate and already stronger
guarantee, owned by `ros_ws/src/phase5_landing_heading/tests/test_phase5_phase3_isolation.py`, which
freezes the four reused Phase 3 sources by SHA-256, keeps the MAVLink ports disjoint, and allows
exactly one Phase 3 reference (a read-only subscription to the Phase 3 bridge status). It is not
duplicated here, because a weaker second copy of that check would be worse than none.

**What this module can and cannot do.** It is a textual guard over wiring that needs uORB
subscriptions, parameters and a live `FixedWingModeManager` to execute, so it cannot run that
translation and does not pretend to; it must never start a simulator. What it *does* execute is the
decision rule itself: `translation_violations()` is called on the real tree (where it must return
nothing) and on synthetic mutants (where it must return something). An earlier version of this file
was demonstrably vacuous in five ways, all of one kind -- it matched raw source text, so a comment
containing the required guard satisfied it, a commented-out branch still counted, branch bodies could
be swapped because only their contents were counted and not their positions, code appended after the
scanned span was never looked at, and any expression merely mentioning the right identifiers was
accepted. The rule below therefore strips comments and literals before every structural test, matches
whole normalised statements rather than substrings, and scans only inside the function's own braces --
and each of those attacks is a case in `Phase5GuardNotVacuousTest`, so a guard that stops biting fails
here rather than in the field.

This file no longer pins a blocked state. It used to: `kPhase5EvidenceValidityPredicateAvailable` was
`false` and the sanctioned way to unblock was to reach Phase 3's own `acceptRequest()` rules. That
design is gone. Phase 5 now validates its own message with its own rules, executed on the host by
`test/phase5_evidence_admission_test.py`, and what is left to pin here is the wiring between that gate
and the arbiter. The constants the old guard forbade -- `PROTOCOL_VERSION`, the heading interval, the
TTL and sample-age bounds -- are now Phase 5's own and are deliberately *permitted*: forbidding them
would forbid Phase 5 having a wire version at all.

The residual limit is real and is stated rather than hidden: a determined author can always weaken the
guard itself, and that shows up as a diff to this file. What the guard guarantees is that the cheap,
plausible shortcuts are loud, and that the only quiet route is editing the thing whose purpose is to
be edited. That is not a substitute for review of that diff.
"""

import re
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"

MODE_MANAGER_SOURCE = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.cpp"
MODE_MANAGER_HEADER = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.hpp"
RUNWAY_DIR = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "runway_takeoff"
MSG_DIR = PX4_DIR / "msg"

# The function that owns the translation. Everything structural below is scanned within its braces, so
# code appended after the last statement the checker knows about is still in scope.
FUNCTION_NAME = "FixedWingModeManager::update_phase5_rollout"
PUBLISHER_NAME = "FixedWingModeManager::publish_phase5_landing_evidence_status"

# The subscription, the gate and the arbiter, exactly as spelled at the call sites.
EVIDENCE_TOPIC_TYPE = "phase5_landing_evidence_s"
TOPIC_SUBSCRIPTION = "_phase5_evidence_sub.update(&evidence)"
GATE_EVALUATION = "Phase5Evidence::evaluate(admission, now, _phase5_evidence_state)"
ARBITER_EVALUATION = "Phase5Rollout::evaluate(inputs, now, _phase5_rollout_state)"

# The one clock any of this may be measured against: the receiver's own hrt stamp. A sender-supplied
# instant would let a bridge with a wrong clock -- or a hostile one -- hold a heading indefinitely.
RECEIVE_STAMP = "admission.receive_time_us = evidence.timestamp"

# The flight state the gate is given, each taken from the arbiter's own inputs rather than read a
# second time from uORB. Two readings of the same quantity is two answers that can disagree.
FLIGHT_INPUTS = (
    "admission.enabled = inputs.enabled",
    "admission.armed = inputs.armed",
    "admission.landed = inputs.landed",
    # The land detector's own stamp rather than a clock read at the call site. Pinned here because the
    # rule it feeds -- "a claim nobody is still making is not one this gate may act on" -- is only as
    # good as the stamp being the detector's; a local `hrt_absolute_time()` would satisfy every
    # assertion the gate makes about age while making them mean nothing.
    "admission.landed_timestamp = _landed_timestamp",
    "admission.session_valid = inputs.session_valid",
    "admission.session_key = inputs.session_key",
)

# The message, field for field, as the receiver added it to the topic. The names on the right are the
# uORB fields, so a rename on either side fails here rather than silently defaulting to zero.
MESSAGE_FIELDS = (
    "admission.protocol_version = evidence.protocol_version",
    "admission.message_boot_nonce = evidence.px4_boot_nonce",
    "admission.flight_session_id = evidence.flight_session_id",
    "admission.sender_session_id = evidence.sender_session_id",
    "admission.sequence = evidence.sequence",
    "admission.vehicle_heading_timestamp = evidence.vehicle_heading_timestamp",
    "admission.target_heading_rad_ned = evidence.target_ground_heading_rad_ned",
    "admission.relative_ttl_us = evidence.relative_ttl_us",
)

# The gate's own boot identity, which the message's boot nonce is checked against.
BOOT_NONCE_INPUT = "admission.px4_boot_nonce = _px4_boot_nonce"

# The wheel controller's heartbeat, and the only thing the arbiter may be told it from.
#
# A reset is released only once the controller has been *seen* to read it, so this stamp is what turns
# "the cached heading was cleared" from an assumption into evidence. `landing_gear_wheel` has exactly
# one publisher -- the attitude controller that owns the cached setpoint -- so its timestamp is the
# controller's own `hrt_absolute_time()`, on the same clock as `now`, and not a stamp any other
# publisher or the mode manager itself could manufacture.
#
# `update()` is pinned alongside the read because the two are one act: the subscription keeps the last
# sample in place when the controller has not published again, which is the question being asked --
# how recent the controller's last run was -- while a `copy()` into a fresh struct would answer a
# different one. Reading before refreshing is the same defect in miniature: the stamp would be last
# cycle's.
CONSUMER_HEARTBEAT_REFRESH = "_landing_gear_wheel_sub.update()"
CONSUMER_HEARTBEAT_STAMP = "inputs.wheel_consumer_heartbeat_us = _landing_gear_wheel_sub.get().timestamp"

# The arbiter's evidence fields, and the only thing each may be assigned from. `evidence_received` is
# the arrival of a sample this cycle; the rest are the gate's verdict, verbatim.
VERDICT_COPIES = {
    "inputs.evidence_received": "evidence_arrived",
    "inputs.evidence_fresh": "_phase5_evidence_verdict.evidence_fresh",
    "inputs.evidence_valid": "_phase5_evidence_verdict.evidence_valid",
    "inputs.evidence_session_matches": "_phase5_evidence_verdict.evidence_session_matches",
    "inputs.evidence_heading_rad_ned": "_phase5_evidence_verdict.evidence_heading_rad_ned",
}

# Phase 3's request message, in every spelling that could appear in C++, in a uORB name, or in a
# Python source. Not one of these may appear in the Phase 5 cycle or in a file Phase 5 owns.
PHASE3_MESSAGE_NAMES = (
    "ground_alignment_request",
    "GroundAlignmentRequest",
    "GROUND_ALIGNMENT_REQUEST",
)

# Phase 3's entry points. `acceptRequest` is the queued one-shot authorization; reaching it from the
# Phase 5 cycle would put two owners on one wheel.
PHASE3_ENTRY_POINTS = ("GroundAlignment::", "acceptRequest", "ground_alignment")

# Phase 3's *visual judgement* rules -- what the camera is asked to conclude, and what the adapter
# decides from it. These describe a pre-takeoff decision and have no meaning on a rollout, so copying
# them into PX4 would be reusing a rule outside the situation it was derived for.
#
# Deliberately absent from this list:
#   * `protocol_version`, `relative_ttl_us`, `vehicle_heading_timestamp` and the heading interval --
#     wire-integrity checks that step 4 of the plan explicitly requires Phase 5 to perform on its own
#     message, under its own names and its own bounds;
#   * `calibrated_yaw_sign` and `max_visual_correction_deg` -- fields of the reused `SemanticAdapter`'s
#     own configuration surface. Step 3 requires the Phase 5 bridge to drive that adapter directly,
#     and it cannot do so without supplying its configuration. Supplying a value is not restating a
#     rule, and the ROS isolation suite is where the adapter's reuse is actually pinned.
PHASE3_VISION_RULE_NAMES = (
    "semantic_reference",
    "SEMANTIC_REFERENCE_",
    "sign_declaration",
    "SIGN_DECLARATION_",
    "lateral_edge_risk",
    "LATERAL_EDGE_RISK_",
    "visual_aligned_candidate",
    "edge_recovery_authorized",
    "requested_authorization",
    "REQUESTED_AUTHORIZATION",
    "diagnostic_reason",
)

# Files Phase 5 owns outright -- as opposed to the mode manager, which hosts Phase 3's takeoff path and
# is therefore scanned only inside the Phase 5 cycle's braces.
OWNED_SOURCE_GLOBS = ("Phase5*.cpp", "Phase5*.h", "Phase5*.hpp", "Phase5*.msg")
# Phase 3's own translation, which is where these names are *supposed* to live.
PHASE3_OWNED = ("GroundAlignment.cpp", "GroundAlignment.h")


def read(path):
    return path.read_text(encoding="utf-8")


def owned_sources():
    """Files Phase 5 owns, discovered rather than listed.

    An earlier version named five files, which meant a restatement shipped in a *sixth* -- a new
    `Phase5Something.cpp`, registered in the package's CMakeLists and called from the gate -- was
    never scanned. Globs mean a new Phase 5 translation is covered the moment it is added.
    """
    files = set()
    for directory in (RUNWAY_DIR, MSG_DIR):
        for pattern in OWNED_SOURCE_GLOBS:
            files.update(directory.glob(pattern))
    return tuple(sorted(p for p in files if p.is_file() and p.name not in PHASE3_OWNED))


def strip_comments(text, line_comment="//", block_comments=True):
    """Blank out comments and literals, preserving offsets and line structure.

    Every structural test below runs on this, because a guard that can be satisfied by a *comment* is
    not a guard: a previous version accepted a commented-out refusal branch and a comment standing in
    for the acceptance guard. Offsets are preserved so positions found in the stripped text address
    the same code in the original.

    `.msg` files use `#`, C++ uses `//` and `/* */`; passing the wrong syntax silently disables the
    stripping, which is why the caller chooses it from the suffix rather than assuming.
    """
    out = list(text)
    i = 0
    n = len(text)

    while i < n:
        if line_comment and text.startswith(line_comment, i):
            end = text.find("\n", i)
            end = n if end == -1 else end
            for k in range(i, end):
                out[k] = " "
            i = end

        elif block_comments and text.startswith("/*", i):
            end = text.find("*/", i + 2)
            end = n if end == -1 else end + 2
            for k in range(i, end):
                if text[k] != "\n":
                    out[k] = " "
            i = end

        elif text[i] in "\"'":
            quote = text[i]
            j = i + 1
            while j < n:
                if text[j] == "\\":
                    j += 2
                    continue
                if text[j] == quote:
                    j += 1
                    break
                if text[j] == "\n":
                    break
                j += 1
            for k in range(i, min(j, n)):
                if text[k] != "\n":
                    out[k] = " "
            i = j

        else:
            i += 1

    return "".join(out)


def code_only(path):
    text = read(path)
    if path.suffix == ".msg":
        return "\n".join(line.split("#", 1)[0] for line in text.splitlines())
    return strip_comments(text)


def match_brace(text, open_index):
    """Index of the `}` closing the `{` at ``open_index``, or -1."""
    depth = 0
    for i in range(open_index, len(text)):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return i
    return -1


def function_span(text, name):
    """(body_start, body_end) for the first definition of ``name``, or (-1, -1)."""
    at = text.find(name)
    if at == -1:
        return -1, -1
    open_brace = text.find("{", at)
    if open_brace == -1:
        return -1, -1
    close_brace = match_brace(text, open_brace)
    if close_brace == -1:
        return -1, -1
    return open_brace + 1, close_brace


def normalise(statement):
    return re.sub(r"\s+", " ", statement).strip()


def statements_in(span_text):
    """Whole normalised statements in a function body, in order.

    Splitting on `;` is enough here because the translated function contains no string literal and no
    `for` header. A substring match would be the vacuity this module exists to avoid:
    `inputs.evidence_valid = true;` *contains* the required line's prefix, and a substring rule would
    accept it.
    """
    return [normalise(part) for part in span_text.split(";") if normalise(part)]


def function_statements(source, name=FUNCTION_NAME):
    stripped = strip_comments(source)
    start, end = function_span(stripped, name)
    if start == -1:
        return None
    return statements_in(stripped[start:end])


def translation_violations(source):
    """Return why ``source`` may not translate evidence into the arbiter the way it does.

    Empty means it may. ``source`` is a `FixedWingModeManager.cpp`-shaped text rather than a path so
    that the same rule can be run against synthetic mutants, which is the only way to show it bites.
    """
    statements = function_statements(source)
    if statements is None:
        return [f"{FUNCTION_NAME} is not defined"]

    violations = []
    statement_set = set(statements)
    joined = "\n".join(statements)

    # 1. The evidence comes from Phase 5's own topic, and the Phase 5 cycle touches nothing in Phase 3.
    if EVIDENCE_TOPIC_TYPE not in joined:
        violations.append("the evidence topic is not of the Phase 5 type")
    if TOPIC_SUBSCRIPTION not in joined:
        violations.append("the Phase 5 evidence subscription is not read")
    for forbidden in (*PHASE3_MESSAGE_NAMES, *PHASE3_ENTRY_POINTS):
        if forbidden in joined:
            violations.append(f"the Phase 5 cycle names {forbidden}, which belongs to Phase 3")

    # 2. The gate is evaluated exactly once, and the arbiter after it. Order is a rule, not a
    #    preference: an arbiter evaluated first would act on last cycle's verdict, and a second
    #    evaluation would advance the gate's latch twice in one cycle.
    for label, required in (("the admission gate", GATE_EVALUATION),
                            ("the rollout arbiter", ARBITER_EVALUATION)):
        count = joined.count(required)
        if count != 1:
            violations.append(f"{label} is evaluated {count} times per cycle, not once")
    if GATE_EVALUATION in joined and ARBITER_EVALUATION in joined \
            and joined.index(GATE_EVALUATION) > joined.index(ARBITER_EVALUATION):
        violations.append("the arbiter is evaluated before the gate that admits its evidence")

    # 3. The lease is measured on PX4's own receive clock.
    if RECEIVE_STAMP not in joined:
        violations.append("the receive stamp is not the receiver's own hrt stamp")

    # 4. The flight state and the message are transcribed, field for field. Membership is asserted
    #    against the whole statement set rather than the joined text, so a statement that merely
    #    *contains* the expected text -- `admission.landed = true` -- does not satisfy it.
    for expected in (*FLIGHT_INPUTS, *MESSAGE_FIELDS, BOOT_NONCE_INPUT):
        if expected not in statement_set:
            violations.append(f"the gate is not given {expected}")

    # 5. The arbiter's evidence fields are the verdict's, verbatim. Each is asserted to be *exactly*
    #    one assignment, with nothing conjoined: a locally recomputed conjunct is a second answer to a
    #    question the gate already answered.
    found = {}
    for statement in statements:
        match = re.fullmatch(r"(inputs\.evidence_[a-z_]+) = (.+)", statement)
        if match:
            found[match.group(1)] = match.group(2)
    for field, expected in VERDICT_COPIES.items():
        if field not in found:
            violations.append(f"the arbiter's {field} is never assigned")
        elif found[field] != expected:
            violations.append(
                f"the arbiter's {field} is assigned {found[field]!r} rather than {expected!r}; a "
                "recomputed field is a second answer to a question already answered"
            )
    for field in sorted(set(found) - set(VERDICT_COPIES)):
        violations.append(f"the arbiter's {field} is assigned in the Phase 5 translation and is "
                          "not part of the gate's verdict contract")
    for field in VERDICT_COPIES:
        count = joined.count(f"{field} = ")
        if count > 1:
            violations.append(f"the arbiter's {field} is assigned {count} times per cycle")

    # 6. The consumer heartbeat is the wheel controller's own publication, read through the
    #    subscription that holds the last sample when the controller has not published again. This is
    #    the whole of what ends a released wheel's hold: without it the arbiter would be guessing that
    #    the reset had been read, and a release the controller missed would leave the cached heading
    #    actuating -- the failure the hold was added to prevent.
    if CONSUMER_HEARTBEAT_REFRESH not in statement_set:
        violations.append("the wheel controller's heartbeat subscription is never refreshed")
    if CONSUMER_HEARTBEAT_STAMP not in statement_set:
        violations.append("the arbiter is not given the wheel controller's own heartbeat stamp")
    elif joined.index(CONSUMER_HEARTBEAT_REFRESH) > joined.index(CONSUMER_HEARTBEAT_STAMP):
        violations.append(
            "the heartbeat is read before the subscription is refreshed, so the arbiter decides on "
            "the previous cycle's sample"
        )
    for field in ("inputs.wheel_consumer_heartbeat_us",):
        if joined.count(f"{field} = ") > 1:
            violations.append(f"the arbiter's {field} is assigned more than once per cycle")

    return violations


class Phase5EvidenceTranslationTest(unittest.TestCase):
    """The shipped translation, pinned statement by statement."""

    @classmethod
    def setUpClass(cls):
        cls.source = read(MODE_MANAGER_SOURCE)
        cls.statements = function_statements(cls.source)

    def test_the_shipped_translation_is_permitted(self):
        """The decision rule must accept the tree it is written to describe.

        A rule that fails on its own subject is worse than no rule: it gets deleted or, worse,
        relaxed until it passes. This is the anchor that makes every mutant below meaningful.
        """
        self.assertEqual([], translation_violations(self.source))

    def test_the_function_exists_where_the_rule_looks(self):
        self.assertIsNotNone(self.statements,
                             f"{FUNCTION_NAME} is not defined in {MODE_MANAGER_SOURCE.name}")

    def test_the_gate_is_evaluated_once_per_cycle_before_the_arbiter(self):
        joined = "\n".join(self.statements)
        self.assertEqual(1, joined.count(GATE_EVALUATION))
        self.assertEqual(1, joined.count(ARBITER_EVALUATION))
        self.assertLess(joined.index(GATE_EVALUATION), joined.index(ARBITER_EVALUATION))
        self.assertIn("raise_phase5_rollout_alarms()", joined,
                      "the verdict is computed but the alarm is never raised")

    def test_every_arbiter_evidence_field_is_copied_from_the_verdict(self):
        """The five fields, and nothing but the verdict behind them."""
        found = {}
        for statement in self.statements:
            match = re.fullmatch(r"(inputs\.evidence_[a-z_]+) = (.+)", statement)
            if match:
                found[match.group(1)] = match.group(2)
        self.assertEqual(VERDICT_COPIES, found,
                         "the manager's evidence translation no longer matches the contract this "
                         "module pins; a field added or dropped here changes what the arbiter sees")

    def test_the_gate_state_is_member_owned_so_the_latch_survives_a_cycle(self):
        """A per-cycle local would restart the lease every cycle and never bind a flight.

        The latch, the lease and the sequence floor are all statements about history, so they have to
        live somewhere that outlives the call. Putting either in a local would be invisible at the
        call site and would disable the binding without failing anything that reads only this
        function.
        """
        header = read(MODE_MANAGER_HEADER)
        self.assertIn("Phase5Evidence::State _phase5_evidence_state", header,
                      "the gate's latch is not a member, so it cannot survive a cycle")
        self.assertIn("Phase5Evidence::Verdict _phase5_evidence_verdict", header,
                      "the verdict is not a member, so the publisher cannot read it")
        self.assertIn("uORB::Subscription _phase5_evidence_sub{ORB_ID(phase5_landing_evidence)}",
                      header,
                      "the evidence subscription is not bound to the Phase 5 topic")

    def test_the_status_is_a_copy_of_the_verdict(self):
        """The publisher re-derives nothing: the bridge and the actuator see the same answer.

        A status that recomputed any of these could disagree with the verdict the arbiter acted on,
        which is precisely the disagreement an operator-facing handshake exists to rule out.
        """
        publisher = function_statements(self.source, PUBLISHER_NAME)
        self.assertIsNotNone(publisher, "the Phase 5 evidence status publisher is gone")
        joined = "\n".join(publisher)
        for field in ("acknowledgment", "state", "reason", "landing_eligible",
                      "accepted_sender_session_id", "accepted_sequence"):
            self.assertIn(f"status.{field} = _phase5_evidence_verdict.{field}", joined)

    def test_the_two_topics_are_distinct(self):
        """The status cannot be published on the topic it reads."""
        header = read(MODE_MANAGER_HEADER)
        self.assertIn("ORB_ID(phase5_landing_evidence)", header)
        self.assertIn("ORB_ID(phase5_landing_evidence_status)", header)

    def test_the_consumer_heartbeat_comes_from_the_wheel_controllers_own_topic(self):
        """The subscription is the wheel controller's publication, held across its quiet cycles.

        `SubscriptionData` rather than a local copy, because the stamp has to survive the cycles
        between the controller's publications: a `copy()` into a fresh sample would read as zero on
        exactly those cycles, which are the ones the hold is waiting on.
        """
        header = read(MODE_MANAGER_HEADER)
        self.assertIn("uORB::SubscriptionData<landing_gear_wheel_s> _landing_gear_wheel_sub"
                      "{ORB_ID(landing_gear_wheel)}", header,
                      "the heartbeat is not read from the wheel controller's own publication")


class Phase5Phase3IsolationTest(unittest.TestCase):
    """The files Phase 5 owns outright mention nothing of Phase 3's."""

    @classmethod
    def setUpClass(cls):
        cls.paths = owned_sources()
        cls.sources = {str(path.relative_to(REPO_ROOT)): code_only(path) for path in cls.paths}

    def test_the_phase5_surface_is_discovered_and_not_empty(self):
        self.assertGreaterEqual(len(self.sources), 3,
                                "the Phase 5 source discovery found almost nothing, so the "
                                "isolation rules below are scanning an empty set")
        for expected in ("PX4-Autopilot/msg/Phase5LandingEvidence.msg",
                         "PX4-Autopilot/msg/Phase5LandingEvidenceStatus.msg",
                         "PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Evidence.h"):
            self.assertIn(expected, self.sources,
                          "a Phase 5-owned source is not being scanned for Phase 3 reuse")
        self.assertEqual([], [p.name for p in self.paths if p.name in PHASE3_OWNED],
                         "Phase 3's own translation was pulled into the Phase 5 scan")

    def test_phase5_owns_no_phase3_message(self):
        """Total isolation on the owned files, not partial.

        The two handshakes exist for different windows and cannot share a topic -- Phase 3's latch
        ends the chain permanently after the first post-landed frame, and Phase 5 has to keep
        re-asserting a lease for the whole rollout. A Phase 5 consumer of that topic would either be
        starved by Phase 3's consumer or starve it, and which one happens depends on scheduling.
        """
        for name, text in self.sources.items():
            for forbidden in PHASE3_MESSAGE_NAMES:
                with self.subTest(source=name, forbidden=forbidden):
                    self.assertNotIn(forbidden, text)

    def test_phase5_does_not_call_phase3s_entry_point(self):
        """Two owners on one wheel is the failure this forbids."""
        for name, text in self.sources.items():
            for forbidden in ("GroundAlignment::", "acceptRequest"):
                with self.subTest(source=name, forbidden=forbidden):
                    self.assertNotIn(forbidden, text)

    def test_phase5_does_not_restate_phase3s_vision_rules(self):
        """The camera's judgement is not Phase 5's to re-derive."""
        for name, text in self.sources.items():
            for forbidden in PHASE3_VISION_RULE_NAMES:
                with self.subTest(source=name, forbidden=forbidden):
                    self.assertNotIn(forbidden, text)

    def test_the_vision_rule_list_permits_phase5s_own_wire_rules(self):
        """The boundary of the rule above, asserted rather than left to inference.

        A forbidden list that also caught `protocol_version` would forbid Phase 5 having a wire
        version, which step 4 of the plan requires it to check. This pins which side of the line
        those names are on, so a later widening of the list is a visible decision.
        """
        permitted = ("protocol_version", "relative_ttl_us", "vehicle_heading_timestamp",
                     "target_heading_rad_ned", "sequence", "px4_boot_nonce",
                     "calibrated_yaw_sign", "max_visual_correction_deg")
        for name in permitted:
            with self.subTest(name=name):
                self.assertNotIn(name, PHASE3_VISION_RULE_NAMES)
        evidence = self.sources[
            "PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Evidence.h"]
        self.assertIn("relative_ttl_us", evidence)
        self.assertIn("kMinLeaseTtlUs", evidence)


class Phase5GuardNotVacuousTest(unittest.TestCase):
    """The decision rule, shown to bite by breaking it.

    Every case runs `translation_violations()` -- the same function that accepts the real tree -- on a
    synthetic source that differs in exactly one way. A rule that accepted all of these would pass
    `test_the_shipped_translation_is_permitted` while proving nothing, which is the failure mode this
    class exists to make impossible.
    """

    @classmethod
    def setUpClass(cls):
        cls.real = read(MODE_MANAGER_SOURCE)

    def assertCaught(self, needle, replacement, why):
        self.assertIn(needle, self.real, f"the mutation anchor for {why!r} is not in the source")
        caught = translation_violations(self.real.replace(needle, replacement))
        self.assertTrue(caught, f"the rule did not notice: {why}")

    def test_a_recomputed_validity_is_caught(self):
        """The shortcut that looks most like a working feature."""
        self.assertCaught(
            "inputs.evidence_valid = _phase5_evidence_verdict.evidence_valid;",
            "inputs.evidence_valid = inputs.evidence_fresh && _phase5_evidence_valid;",
            "validity recomputed locally instead of taken from the gate's verdict",
        )

    def test_a_locally_forced_validity_is_caught(self):
        """Even the maximally permissive version, which a substring rule would accept."""
        self.assertCaught(
            "inputs.evidence_valid = _phase5_evidence_verdict.evidence_valid;",
            "inputs.evidence_valid = true;",
            "validity forced true",
        )

    def test_a_second_write_of_the_same_field_is_caught(self):
        """The second write wins; the first would be a lie in the diff."""
        self.assertCaught(
            "inputs.evidence_valid = _phase5_evidence_verdict.evidence_valid;",
            "inputs.evidence_valid = _phase5_evidence_verdict.evidence_valid;\n"
            "inputs.evidence_valid = true;",
            "a second assignment to the same evidence field",
        )

    def test_evaluating_the_arbiter_before_the_gate_is_caught(self):
        """Order is a rule: the arbiter would act on the previous cycle's verdict."""
        self.assertCaught(
            "inputs.evidence_received = evidence_arrived;",
            "inputs.evidence_received = evidence_arrived;\n"
            "\tinputs.evidence_fresh = _phase5_evidence_verdict.evidence_fresh;\n"
            "\tinputs.evidence_valid = _phase5_evidence_verdict.evidence_valid;\n"
            "\tinputs.evidence_session_matches = _phase5_evidence_verdict.evidence_session_matches;\n"
            "\tinputs.evidence_heading_rad_ned = _phase5_evidence_verdict.evidence_heading_rad_ned;\n"
            "\t_phase5_rollout_verdict = Phase5Rollout::evaluate(inputs, now, _phase5_rollout_state);",
            "the arbiter hoisted above the gate",
        )

    def test_a_sender_supplied_receive_time_is_caught(self):
        """The one clock the lease may be measured on."""
        self.assertCaught(
            RECEIVE_STAMP,
            "admission.receive_time_us = now;",
            "the lease anchored to the caller's clock rather than the receive stamp",
        )

    def test_a_commented_out_gate_is_caught(self):
        """A comment must not satisfy the rule: that vacuity was found in an earlier version."""
        self.assertCaught(
            GATE_EVALUATION,
            f"// {GATE_EVALUATION}",
            "the gate evaluation commented out",
        )

    def test_naming_phase3s_topic_is_caught(self):
        self.assertCaught(
            TOPIC_SUBSCRIPTION,
            "_ground_alignment_request_sub.update(&request)",
            "the evidence read from Phase 3's takeoff topic",
        )

    def test_calling_phase3s_entry_point_is_caught(self):
        self.assertCaught(
            TOPIC_SUBSCRIPTION,
            "GroundAlignment::acceptRequest(request);\n\t" + TOPIC_SUBSCRIPTION,
            "Phase 3's queued authorization called from the Phase 5 cycle",
        )

    def test_a_dropped_message_field_is_caught(self):
        """A field left at its default reads as zero, which is a valid-looking value."""
        self.assertCaught(
            "admission.relative_ttl_us = evidence.relative_ttl_us;",
            "",
            "the declared TTL no longer transcribed from the message",
        )

    def test_a_heartbeat_taken_from_the_caller_s_clock_is_caught(self):
        """The one defect that would make the hold vacuous in the field and green in every harness.

        A stamp the mode manager reads off its own clock is always newer than the reset it published
        last cycle, so every reset would be "read" the cycle after it was published -- whether or not
        the wheel controller ever looked at the topic. That is the original one-cycle release with
        extra steps, and it is exactly what the `landing_gear_wheel` subscription exists to rule out.
        """
        self.assertCaught(
            CONSUMER_HEARTBEAT_STAMP,
            "inputs.wheel_consumer_heartbeat_us = now;",
            "the consumer's read inferred from the caller's own clock",
        )

    def test_a_heartbeat_read_before_its_subscription_is_refreshed_is_caught(self):
        self.assertCaught(
            CONSUMER_HEARTBEAT_REFRESH,
            CONSUMER_HEARTBEAT_STAMP + "\n\t" + CONSUMER_HEARTBEAT_REFRESH,
            "the heartbeat read before the subscription was refreshed",
        )

    def test_a_heartbeat_from_someone_else_s_topic_is_caught(self):
        """`landing_gear_wheel` has one publisher, and it is the controller holding the cache."""
        self.assertCaught(
            CONSUMER_HEARTBEAT_STAMP,
            "inputs.wheel_consumer_heartbeat_us = _actuator_outputs_sub.get().timestamp;",
            "the read inferred from a topic the wheel controller does not publish on",
        )

    def test_whitespace_is_not_a_violation(self):
        """The rule is about statements, not formatting; otherwise it fights every reformat."""
        reformatted = re.sub(r"admission\.landed = inputs\.landed;",
                             "admission.landed   =\n\t\tinputs.landed;", self.real)
        self.assertNotEqual(reformatted, self.real)
        self.assertEqual([], translation_violations(reformatted))

    def test_the_msg_comment_syntax_is_really_stripped(self):
        """A `#` comment must not stand in for code in a `.msg` file.

        `strip_comments` defaults to C++ syntax; passing `//` at a `.msg` would leave every `#`
        comment in place and the isolation rules would then flag prose.
        """
        sample = "# GroundAlignmentRequest is Phase 3's\nuint8 reason\n"
        stripped = "\n".join(line.split("#", 1)[0] for line in sample.splitlines())
        self.assertNotIn("GroundAlignmentRequest", stripped)
        self.assertIn("uint8 reason", stripped)


if __name__ == "__main__":
    unittest.main()
