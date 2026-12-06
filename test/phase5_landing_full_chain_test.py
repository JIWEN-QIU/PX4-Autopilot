#!/usr/bin/env python3
"""The Phase 5 post-landed chain, end to end on the host, without SITL.

Every other Phase 5 suite stops at a seam. `phase5_navigator_landing_binding_test.py` stops at the
mode manager's inputs; the manager's own scenarios stop at the topic the rollout publisher writes;
`phase5_evidence_admission_test.py` stops at `Phase5Evidence`'s `Inputs` struct. Each seam is worth a
suite, but a chain is not the sum of its links: a heading is only evidence if the encoding the bridge
emits is the encoding PX4 decodes, the topic the receiver fills is the topic the manager subscribes
to, and the heading the arbiter picks is the one the wheel controller ends up caching. Every one of
those is a place where two independently correct halves can disagree, and no suite that stops at a
seam can see it.

What this runs
--------------
One compiled process -- `phase5_navigator_landing_binding_harness.cpp` built with
`-DPHASE5_FULL_CHAIN_CODEC` -- and one live copy of the production bridge. Between them, nothing is
stubbed:

    guidance JSON -> SemanticAdapter -> Phase5LandingMavlinkTransport -> UDP
      -> the C dialect generated from this tree's own `development.xml`
      -> the MavlinkReceiver mapping -> `phase5_landing_evidence` -> `Phase5Evidence`
      -> `Phase5Rollout` -> `fixed_wing_runway_control`
      -> `FixedwingAttitudeControl` -> `WheelController`

The bridge is imported and instantiated as it ships, with the real `semantic_adapter.py` behind it --
the same adapter the Phase 3 node calls. It is given nothing the vehicle did not publish: the status
it steers from is transcoded out of `phase5_landing_evidence_status`, the topic the mode manager
fills. What it sends back is decoded the way
`MavlinkReceiver::handle_message_phase5_landing_evidence` decodes it. The dialect comes from PX4's
own generator, so the bytes carry the CRCs and lengths the firmware would compute.

The chain is driven through the states the plan names, in order: a real Phase 3 handoff (the arbiter
is only an authority for a flight that has one), an airborne phase and a fresh `landed=true` after it,
the vision verdict and the neutral cleanup that must precede the next one, and the native cycle that
captures the current yaw when the lease runs out. The wheel outcomes are read off the attitude
controller's own cached state, not off the topic that fed it.

What is asserted about the transcode, and why by source text
------------------------------------------------------------
The harness hand-copies two production mappings: the status it sends
(`src/modules/mavlink/streams/PHASE5_LANDING_STATUS.hpp`) and the evidence it decodes
(`MavlinkReceiver::handle_message_phase5_landing_evidence`). Neither can be linked into a host build
-- one is a stream header that includes the MAVLink serialiser, the other pulls in the whole
receiver -- so the copies exist, and this module asserts them against the originals, assignment by
assignment. A copy that had drifted would make the bridge read a handshake PX4 never sent, or PX4
admit a message the bridge never wrote; both look exactly like a dead link.

The mutations
-------------
A passing check proves nothing on its own. It can pass because the rule holds, because the scenario
never reached the branch, or because an earlier refusal masked it. So the rules the chain claims to
check are each broken in turn, and each mutant has to fail a check by name:

  * the session gate removed from the manager's rollout inputs;
  * the landed gate removed from `Phase5Evidence`;
  * the owed-neutral cleanup bypassed in `Phase5Rollout::evaluate`;
  * and the evidence mis-routed onto the Phase 3 companion link, which is a bridge-side rule and so
    is mutated on the bridge.

The first three copy `fw_mode_manager/` to a temporary directory, patch it, and compile the harness
against the copy; the fourth copies the two ROS script directories and imports the bridge from there.
The repository is never written to.
"""

from __future__ import annotations

import json
import re
import shutil
import socket
import sys
import tempfile
import threading
import time
import types
import unittest
from pathlib import Path

TEST_DIR = Path(__file__).resolve().parent
PX4_DIR = TEST_DIR.parent
REPO_ROOT = PX4_DIR.parent

ROS_SRC = REPO_ROOT / "ros_ws" / "src"
BRIDGE_SCRIPTS = ROS_SRC / "phase5_landing_heading" / "scripts"
ADAPTER_SCRIPTS = ROS_SRC / "px4_interface" / "scripts"

MANAGER_DIR = PX4_DIR / "src" / "modules" / "fw_mode_manager"
HARNESS = TEST_DIR / "phase5_navigator_landing_binding_harness.cpp"

sys.path.insert(0, str(TEST_DIR))

import phase5_navigator_landing_binding_test as binding  # noqa: E402

# The output the harness writes, in the convention the other host suites in this directory use.
CHECK_RE = re.compile(r"^CHECK (?P<name>\S+) (?P<verdict>PASS|FAIL)(?: (?P<detail>.*))?$")
SUMMARY_RE = re.compile(r"^SUMMARY checks=(?P<checks>\d+) failures=(?P<failures>\d+)$")

# The check names the scenario declares, read out of the harness rather than restated here: a
# coverage assertion that has to be hand-updated when a check is renamed fails for the wrong reason,
# and one that is derived cannot go stale. It is not circular -- the assertion is that the *run*
# produced every check the *source* declares, which is the property the suite is for.
DECLARED_CHECK_RE = re.compile(r'check\("(full_chain_\w+)"')

# The window the harness gives the bridge, read from the harness for the same reason.
ATTEMPTS_RE = re.compile(r"constexpr int kFullChainAttempts = (?P<value>[\d']+);")
POLL_MS_RE = re.compile(r"constexpr int kFullChainPollMs = (?P<value>[\d']+);")
TTL_ADVANCE_RE = re.compile(r"constexpr uint32_t kFullChainTtlUs = (?P<value>[\d']+);")

# The bridge's own lease, and the bounds it has to sit inside. `SemanticAdapter` refuses a TTL above
# the cached-advice timeout, and `Phase5Evidence` refuses one above its declared ceiling. The harness
# advances the clock past the TTL to run the lease out, so a bridge configured to outlive that
# advance would turn the expiry scenario into a second vision cycle and the check would pass for the
# wrong reason -- silently, because the vision branch is itself a legitimate outcome.
BRIDGE_RELATIVE_TTL_US = 150_000
BRIDGE_CACHED_ADVICE_TIMEOUT_SEC = 0.20

# The guidance the bridge is fed: a valid, fresh, stable command carrying a three-degree correction.
# The correction is what makes the target distinguishable from the vehicle heading, so a wheel that
# had cached the heading it was handed rather than the target it was asked for could not pass the
# checks below by coincidence.
GUIDANCE_CORRECTION_DEG = 3.0
GUIDANCE_JSON = json.dumps({
    "schema_version": 2,
    "available": True,
    "availability_reason": "ok",
    "correction_units": "degrees",
    "positive_correction_convention": "rightward_image_alignment_correction",
    "target": "reduce_runway_heading_error_to_zero",
    "freshness": "fresh",
    "stability": "stable",
    "visual_correction_deg": GUIDANCE_CORRECTION_DEG,
    "lateral_edge_risk": "none",
    "edge_recovery_authorized": False,
})

# `(name, file relative to fw_mode_manager/, exact source text, replacement)`. Each mutant has to
# compile -- a mutant that does not compile proves nothing about the checks -- and then fail. The
# anchor is asserted to appear exactly once, so a refactor that moves the rule fails loudly here
# rather than silently mutating nothing.
BEHAVIOURAL_MUTATIONS = (
    # The session gate on the arbiter's inputs. Both halves are in the anchor and both are replaced:
    # `session_active` needs `session_valid` and `session_matches`, and breaking only one of them
    # leaves the gate standing -- a mutant that runs the baseline while claiming to have removed it.
    ("the_session_gate_is_removed", "FixedWingModeManager.cpp",
     "\tinputs.session_valid = session.valid;\n"
     "\tinputs.session_matches = session.valid && session.px4_boot_nonce != 0\n"
     "\t\t\t\t && session.px4_boot_nonce == _px4_boot_nonce;",
     "\tinputs.session_valid = true;\n"
     "\tinputs.session_matches = true;"),
    # The eligibility rule's second half. The airborne latch alone would offer the entire parked
    # part of the flight as a rollout window.
    ("the_landed_gate_is_removed", "runway_takeoff/Phase5Evidence.cpp",
     "if (!inputs.landed) {", "if (false) {"),
    # The cleanup the whole of R1 is about: usable evidence in hand may not take the wheel while a
    # reset is still owed.
    ("the_owed_neutral_is_bypassed", "runway_takeoff/Phase5Rollout.cpp",
     "if (evidence_usable && !inputs.manual_override && state.neutral_owed) {", "if (false) {"),
    # The hold, put back to the one-cycle pulse it replaced. The release is still published -- so
    # every check about *a* release still passes -- but only on the cycle it is first issued, and the
    # cycle after it is the native NAN publish. That is the original defect exactly: `NAN` preserves
    # the cached setpoint, so a wheel controller that did not run on the release cycle keeps the
    # stale visual heading actuating, and the integrator behind it is never reset.
    ("the_release_is_a_pulse_again", "runway_takeoff/Phase5Rollout.cpp",
     "\tif (state.reset_pending) {", "\tif (false) {"),
    # The other half of the same rule: the evidence that the reset was read. Zero is what the arbiter
    # is given when no heartbeat has ever been seen, so a hold that can never end is exactly this --
    # and the failure it produces is the safe one, a wheel held neutral, which is why the check that
    # has to catch it is about ending the hold rather than about a heading.
    ("the_consumer_heartbeat_is_dropped", "FixedWingModeManager.cpp",
     "\tinputs.wheel_consumer_heartbeat_us = _landing_gear_wheel_sub.get().timestamp;",
     "\tinputs.wheel_consumer_heartbeat_us = 0;"),
    # The reviewed defect, put back exactly as it was: leaving the session dropped the carried
    # obligation instead of carrying it, on the reasoning that a wheel controller which is no longer
    # being steered clears itself. It does not -- its self-clearing branch needs the topic to have
    # gone stale, and a session that has just stopped publishing leaves the topic fresh. The anchor
    # starts at the comment above the assignment because the `!landed` branch below it carries the
    # same five lines of code for its own, different reason, and `manager_mutant` refuses an anchor
    # that is not unique.
    ("the_obligation_is_dropped_on_the_inactive_branch", "runway_takeoff/Phase5Rollout.cpp",
     "\t\t// authority and that has ended -- a later cycle must not read it back as authority to steer.\n"
     "\t\tconst bool was_latched = state.latched_vision;\n"
     "\t\tstate.latched_vision = false;\n\n"
     "\t\tif (was_latched && !state.reset_pending) {\n"
     "\t\t\tstate.neutral_owed = true;\n"
     "\t\t}",
     # The replacement has to leave the branch compilable against the source it mutates, and that
     # source now tells the ledger what the latch turned into a few lines further down. So the probe
     # drops the obligation on both sides -- nothing latched, nothing owed, nothing pending, and
     # therefore nothing for the ledger to be told -- which is the pre-fix behaviour exactly, since
     # the pre-fix code had no ledger to tell. The declaration stays because the lines below it still
     # ask whether a latch became an obligation, and the whole point of this mutant is that none did.
     "\t\t// probe: the obligation is dropped with the session that owed it.\n"
     "\t\tstate.latched_vision = false;\n"
     "\t\tstate.neutral_owed = false;\n"
     "\t\tstate.reset_pending = false;\n"
     "\t\tconst bool was_latched = false;"),
)

# The bridge-side mutant: the evidence addressed to the Phase 3 companion link instead of the Phase 5
# one. Phase 3 owns rx 14540 / tx 14580 and Phase 5 owns rx 14541 / tx 14581 precisely so the two
# contracts cannot be drained as each other; a bridge answering on the Phase 3 lane is the
# cross-wiring that split exists to make impossible.
TRANSPORT_MUTATION = (
    "the_evidence_is_mis_routed_onto_the_phase3_link", "phase5_landing_heading/scripts/phase5_landing_mavlink.py",
    "self._socket.connect((tx_host, tx_port))", "self._socket.connect((tx_host, 14580))",
)

# The bridge imports `rospy` at module scope. Only the name has to exist for the class under test to
# be importable -- the node wrapper that would call `rospy.get_param` is never constructed here -- so
# the stub is deliberately empty rather than a fake node API, and it takes part in no decision.
def _install_ros_stubs():
    if "rospy" in sys.modules:
        return

    rospy = types.ModuleType("rospy")
    rospy.get_param = lambda name, default=None: default
    rospy.loginfo = lambda *args, **kwargs: None
    rospy.logwarn = lambda *args, **kwargs: None

    std_msgs = types.ModuleType("std_msgs")
    msg = types.ModuleType("std_msgs.msg")

    class String:
        def __init__(self, data=""):
            self.data = data

    msg.String = String
    std_msgs.msg = msg

    sys.modules["rospy"] = rospy
    sys.modules["std_msgs"] = std_msgs
    sys.modules["std_msgs.msg"] = msg


def _harness_source():
    return HARNESS.read_text(encoding="utf-8")


def _full_chain_region():
    """The full-chain block's own text, so a name elsewhere in the file cannot be counted as its."""
    source = _harness_source()
    start = source.rfind("#if defined(PHASE5_FULL_CHAIN_CODEC)", 0, source.find("int main("))
    end = source.find("#endif // PHASE5_FULL_CHAIN_CODEC", start)
    if start == -1 or end == -1:
        raise AssertionError("the harness no longer contains a full-chain scenario block")
    return source[start:end]


def _declared_checks():
    return set(DECLARED_CHECK_RE.findall(_full_chain_region()))


def _harness_constant(pattern, name):
    match = pattern.search(_harness_source())
    if match is None:
        raise AssertionError("the harness no longer declares %s" % name)
    return int(match.group("value").replace("'", "").replace("_", ""))


def free_udp_port():
    """A port nothing is bound to, taken by binding and releasing it.

    Racy in principle and sufficient in practice: the harness and the bridge bind seconds to minutes
    apart, and a collision surfaces as a failed bind in the scenario rather than as a silent pass.
    """
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


class BridgeDriver:
    """The production bridge, run against the compiled vehicle over a loopback socket pair.

    The sockets are the only interface. `listen_port` is where the vehicle sends its status and where
    the bridge sends its evidence back; `bridge_port` is where the bridge listens. The transport
    `connect()`s the first and binds the second, so a status sent from anywhere else is dropped by
    the kernel -- which is why the harness sends and receives on one socket.

    The bridge is pull-driven, exactly as it is in flight: it decides on each guidance frame and does
    nothing between them. A thread therefore feeds it frames for as long as the harness runs, and
    everything the harness observes came out of one of those decisions.
    """

    def __init__(self, scripts_root, listen_port, bridge_port):
        _install_ros_stubs()

        bridge_scripts = Path(scripts_root) / "phase5_landing_heading" / "scripts"
        adapter_scripts = Path(scripts_root) / "px4_interface" / "scripts"

        for directory in (bridge_scripts, adapter_scripts):
            if not directory.is_dir():
                raise AssertionError("the bridge source tree is incomplete: %s" % directory)

        # Every module the bridge pulls in is dropped and re-resolved, so a mutant copy is a
        # different module object from the shipped one. Without this the second load would reuse the
        # first's `phase5_landing_mavlink` and `semantic_adapter` out of `sys.modules`, and the
        # mutation would be invisible -- a mutant that silently runs the baseline.
        for name in ("phase5_landing_heading_bridge", "phase5_landing_mavlink", "semantic_adapter"):
            sys.modules.pop(name, None)

        for directory in (adapter_scripts, bridge_scripts):
            entry = str(directory)
            while entry in sys.path:
                sys.path.remove(entry)
            sys.path.insert(0, entry)

        import phase5_landing_heading_bridge as bridge_module
        import semantic_adapter as adapter_module

        self.bridge_module = bridge_module
        self.adapter_module = adapter_module

        transport_module = sys.modules["phase5_landing_mavlink"]
        self.transport_module = transport_module
        self.transport = transport_module.Phase5LandingMavlinkTransport(
            # tx first: the endpoint this socket sends evidence to, which is where the harness listens.
            "udp://127.0.0.1:%d" % listen_port,
            # rx second: the port the bridge binds, which is where the harness sends the status.
            "udp://127.0.0.1:%d" % bridge_port,
            str(binding.PHASE5_DIALECT),
            target_system=1, target_component=1,
        )
        self.bridge = bridge_module.Phase5LandingHeadingBridge(
            adapter_module.SemanticAdapter(adapter_module.AdapterConfig(
                calibrated_yaw_sign=1,
                max_visual_correction_deg=12.0,
                heading_status_max_age_sec=0.25,
                cached_advice_timeout_sec=BRIDGE_CACHED_ADVICE_TIMEOUT_SEC,
                relative_ttl_us=BRIDGE_RELATIVE_TTL_US,
                aligned_correction_tolerance_deg=1.0,
            )),
            self.transport,
            request_tx_enabled=True,
            status_max_age_sec=0.5,
        )
        self.frames = 0
        self.error = None
        self._stop = threading.Event()
        self._thread = None

    def __enter__(self):
        self._thread = threading.Thread(target=self._pump, name="phase5-bridge", daemon=True)
        self._thread.start()
        return self

    def __exit__(self, *exc_info):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5.0)
        # The transport owns the socket and has no `close()` of its own -- it is built to live for the
        # life of the node -- so the end that opened it closes it. Left to the collector, each mutant
        # run would hold its port (and its connected peer) past the end of the test that used it.
        sock = getattr(self.transport, "_socket", None)
        if sock is not None:
            sock.close()
        return False

    def _pump(self):
        # A short sleep rather than a spin: the harness blocks for tens of milliseconds at a time
        # waiting for a reply, so a millisecond of latency is invisible and a busy loop over a
        # multi-minute compile is not.
        while not self._stop.is_set():
            try:
                self.bridge.consume_guidance(GUIDANCE_JSON, time.monotonic())
                self.frames += 1
            except Exception as exc:  # noqa: BLE001 -- recorded, and re-raised by the caller
                self.error = exc
                return
            time.sleep(0.002)


def parse_harness_output(text):
    """`{name: (passed, detail)}` and the summary counters, or an assertion if it did not finish."""
    checks = {}
    summary = None

    for line in text.splitlines():
        match = CHECK_RE.match(line.strip())
        if match is not None:
            checks[match.group("name")] = (
                match.group("verdict") == "PASS", match.group("detail") or "")
            continue
        match = SUMMARY_RE.match(line.strip())
        if match is not None:
            summary = (int(match.group("checks")), int(match.group("failures")))

    if summary is None:
        raise AssertionError(
            "the harness did not reach its summary line, so nothing below it can be read as a "
            "result:\n" + text[-8000:])
    return checks, summary


def run_full_chain(scripts_root=ROS_SRC, source_overrides=None, timeout_seconds=1800):
    """Compile the harness with the codec and fly the whole chain against a live bridge.

    Both ends are up before the scenario starts: the bridge binds its rx port in its constructor, so
    a harness that sent first would have its status dropped and would spend its whole wait budget on
    a link that was never broken.
    """
    listen_port = free_udp_port()
    bridge_port = free_udp_port()

    with BridgeDriver(scripts_root, listen_port, bridge_port) as driver:
        result = binding.build_and_run_harness(
            timeout_seconds=timeout_seconds,
            full_chain_ports=(listen_port, bridge_port),
            source_overrides=source_overrides,
        )

    if driver.error is not None:
        raise AssertionError(
            "the production bridge raised while driving the chain: %r" % (driver.error,))

    return result, driver


def manager_mutant(name, relative_path, old, new):
    """A copied `fw_mode_manager` with one exact substitution applied, and the override mapping.

    The whole directory is copied rather than the one file: the translation units here reach each
    other by quoted relative include, and a mutated `.cpp` compiled out of a directory holding only
    itself would resolve those includes to the originals -- a mutant that is half of one thing and
    half of another. The replacement's directory goes first on the include path, so the copy is what
    every translation unit in the build resolves.
    """
    work = Path(tempfile.mkdtemp(prefix="phase5_full_chain_mutant_%s_" % name))
    copied = work / "fw_mode_manager"
    shutil.copytree(MANAGER_DIR, copied, ignore=shutil.ignore_patterns("*.pyc", "__pycache__"))

    path = copied / relative_path
    if not path.is_file():
        raise AssertionError("the mutant target %s does not exist" % path)

    text = path.read_text(encoding="utf-8")
    if text.count(old) != 1:
        raise AssertionError(
            "the mutation anchor for %s (%s) appears %d times, not once; the rule it targets has "
            "moved, and this mutation would no longer prove anything:\n  %r"
            % (name, relative_path, text.count(old), old))

    path.write_text(text.replace(old, new), encoding="utf-8")

    return str(work), {str(MANAGER_DIR / relative_path): path}


def scripts_mutant(name, relative_path, old, new):
    """A copied `ros_ws/src` with one exact substitution, shaped so the bridge's imports resolve.

    `phase5_landing_heading_bridge.py` reaches its sibling `px4_interface/scripts` by walking up from
    its own location, so the copy has to preserve that shape rather than flatten the two packages
    into one directory.
    """
    root = Path(tempfile.mkdtemp(prefix="phase5_full_chain_scripts_%s_" % name))
    for package, source in (("phase5_landing_heading", BRIDGE_SCRIPTS),
                            ("px4_interface", ADAPTER_SCRIPTS)):
        shutil.copytree(source, root / package / "scripts")

    path = root / relative_path
    text = path.read_text(encoding="utf-8")
    if text.count(old) != 1:
        raise AssertionError(
            "the mutation anchor for %s (%s) appears %d times, not once:\n  %r"
            % (name, relative_path, text.count(old), old))
    path.write_text(text.replace(old, new), encoding="utf-8")
    return root


class Phase5FullChainTest(unittest.TestCase):
    """The chain, once, with nothing standing in for the production code."""

    @classmethod
    def setUpClass(cls):
        cls.result, cls.driver = run_full_chain()
        cls.checks, cls.summary = parse_harness_output(cls.result.stdout.decode("utf-8", "replace"))

    def _passed(self, *names):
        for name in names:
            self.assertIn(name, self.checks, "the harness never ran %s" % name)
            passed, detail = self.checks[name]
            self.assertTrue(passed, "%s failed: %s" % (name, detail))

    def test_every_declared_check_ran_and_passed(self):
        """Coverage first: the group assertions below are only meaningful if the run reached everything.

        The scenario returns early when the bridge does not answer, so a dead link would take out
        most of the checks and every remaining test here would pass on what was left. Comparing what
        ran against what the source declares is what closes that hole.
        """
        declared = _declared_checks()
        self.assertTrue(declared, "no full-chain checks are declared in the harness")
        missing = declared - set(self.checks)
        self.assertFalse(missing, "the scenario returned before these checks ran: %s"
                         % ", ".join(sorted(missing)))
        failures = {name: detail for name, (passed, detail) in self.checks.items() if not passed}
        self.assertEqual(self.summary[1], 0, "the full chain failed %d of %d checks:\n%s"
                         % (self.summary[1], self.summary[0],
                            "\n".join("%s: %s" % item for item in sorted(failures.items()))))
        self.assertEqual(self.result.returncode, 0)

    def test_the_chain_reached_a_real_phase3_handoff(self):
        self._passed(
            "full_chain_alignment_publishes_a_boot_identity",
            "full_chain_no_session_before_the_handoff",
            "full_chain_alignment_completes_the_handoff",
            "full_chain_handoff_opens_a_landing_session",
        )

    def test_the_chain_reached_a_flight_that_had_been_airborne_and_landed(self):
        self._passed(
            "full_chain_flight_is_landing_eligible",
            "full_chain_arbiter_finds_the_session",
            "full_chain_airborne_flight_is_not_eligible",
        )

    def test_the_bridges_own_bytes_were_admitted(self):
        """The seam no other suite can see: the encoding and the decoding agree."""
        self._passed(
            "full_chain_arbiter_finds_the_session",
            "full_chain_evidence_arrives_from_the_wire",
            "full_chain_evidence_is_admitted",
        )

    def test_the_original_wheel_controller_acted_on_the_wire_heading(self):
        self._passed(
            # The precondition the rest of this test rests on: the arbiter reserves the wheel against a
            # consumer, so the consumer has to have registered. In flight that is a given -- the
            # attitude controller runs from module init -- and the harness flies that half explicitly
            # and checks it, so a chain that reached the reservation with no registered consumer fails
            # here rather than at the reservation with nothing to say why.
            "full_chain_the_wheel_consumer_is_registered",
            "full_chain_vision_takes_the_wheel",
            "full_chain_wheel_caches_the_wire_heading",
            "full_chain_wheel_integrates_under_vision",
            "full_chain_wheel_command_is_published_for_the_vision_heading",
        )

    def test_new_evidence_cannot_skip_the_owed_neutral(self):
        """R1, executed rather than unit-tested: the cleanup precedes the heading, exactly once."""
        self._passed(
            "full_chain_airborne_cycle_hands_the_wheel_to_native",
            "full_chain_the_cleanup_message_was_in_flight",
            "full_chain_usable_evidence_does_not_skip_the_owed_neutral",
            "full_chain_the_cleanup_cycle_is_not_a_loss",
            "full_chain_neutral_clears_the_cached_heading",
            "full_chain_neutral_clears_the_integrator",
            "full_chain_the_cleanup_is_spent_exactly_once",
        )

    def test_the_lease_runs_out_and_the_wheel_goes_back_to_native(self):
        self._passed(
            "full_chain_evidence_expiry_releases_the_vision_heading",
            "full_chain_expiry_names_the_reason",
            "full_chain_expiry_clears_the_cached_heading",
            "full_chain_expiry_clears_the_integrator",
            "full_chain_native_cycle_hands_the_wheel_back",
            "full_chain_native_cycle_captures_the_current_yaw",
        )

    def test_a_second_message_takes_the_wheel_with_nothing_owed(self):
        """The other half of R1: once spent, the obligation does not come back."""
        self._passed(
            "full_chain_a_second_message_arrives_from_the_wire",
            "full_chain_the_second_message_is_admitted",
            "full_chain_the_second_message_takes_the_wheel_with_nothing_owed",
        )

    def test_the_obligation_survives_an_exit_the_consumer_skipped(self):
        """The reviewed defect, run on the production path rather than argued about.

        The feature is switched off with the wheel controller not running -- the exit the finding
        names, where the cycle the controller skipped is exactly the one it would have had to read.
        The latch the exit retires becomes an obligation, not a discharge: it is still standing after
        the exit, nothing is published for it while there is no window, and re-entry is the first
        cycle that can spend it. A chain that dropped it would go straight to native on re-entry with
        the visual heading still cached in the wheel controller.
        """
        self._passed(
            "full_chain_a_third_message_arrives_for_the_exit",
            "full_chain_the_third_message_arms_the_wheel_cache",
            "full_chain_param_rollout_off",
            "full_chain_the_exit_leaves_the_obligation_standing",
            "full_chain_the_exit_publishes_no_wheel_frame",
            "full_chain_param_rollout_back_on",
            "full_chain_the_carried_obligation_is_spent_on_re_entry",
            "full_chain_the_heading_the_exit_could_not_drop_is_cleared",
        )

    def test_the_controller_clears_itself_without_a_publish(self):
        """The other way the obligation ends, and the one that costs nothing.

        The feature is off again, but this time the wheel controller keeps running past the point
        where the topic is older than its own freshness bound. Past that bound it resets its
        integrator and clears the cached setpoint without reading anything PX4 published, so the
        obligation is discharged and no neutral frame was ever needed to do it. The proof takes two
        heartbeats rather than one, because a heartbeat is stamped at the end of the controller's
        cycle and a single late stamp says nothing about when the read began.
        """
        self._passed(
            "full_chain_param_rollout_off_again",
            "full_chain_the_controllers_own_branch_discharges_the_obligation",
            "full_chain_the_proof_cost_no_publish_at_all",
            "full_chain_the_disabled_branch_really_cleared_the_controller",
            "full_chain_param_rollout_back_on_again",
        )

    def test_the_send_bound_fails_closed_and_reaches_the_operator(self):
        """The state the operator has to act on.

        A consumer that never comes back cannot be talked out of a cached heading, so the obligation
        is allowed a fixed number of actual neutral frames and no more. Past them the arbiter stops
        sending, latches the fault, reports it on the events channel a person actually reads, and
        hands the wheel to native for the rest of the flight -- including when fresh valid evidence
        arrives afterwards, which is the case that would otherwise put a new heading on a controller
        still holding the old one.
        """
        self._passed(
            "full_chain_the_bound_starts_from_vision",
            "full_chain_the_bound_stops_the_sending",
            "full_chain_the_bound_reaches_the_operator",
            "full_chain_the_wheel_is_native_after_the_bound",
            "full_chain_a_faulted_cleanup_refuses_new_vision",
        )

    def test_the_phase3_request_path_stayed_out_of_the_evidence_lane(self):
        self._passed("full_chain_phase3_request_topic_is_not_evidence")

    def test_the_production_bridge_really_drove_the_exchange(self):
        """The negative control for the whole suite.

        Every check above would pass just as well if the harness had fabricated its own evidence --
        the codec, the mapping and the lease are all on the harness's side of the socket. What makes
        them evidence *about the bridge* is that the messages came from a process that read the topic
        the vehicle published and decided on it. `evidence_sent` and the frame count are that
        process's own accounting, and a bridge that never ran shows zero for both.
        """
        self.assertGreater(self.driver.frames, 0, "the bridge was never fed a guidance frame")
        self.assertGreater(self.driver.bridge.evidence_sent, 1,
                           "the bridge sent %d evidence messages; the chain has more than one exchange"
                           % self.driver.bridge.evidence_sent)

    def test_the_bridge_ran_the_shipped_adapter_from_the_shipped_file(self):
        """The chain's left end is the Phase 3 adapter, unchanged.

        `phase5_landing_heading_bridge.py` imports `semantic_adapter.SemanticAdapter` rather than
        re-implementing the correction arithmetic, and that is what makes the wheel heading evidence
        about the deployed conversion rather than about this suite's arithmetic. Asserted by module
        identity and by file, so a fork of the adapter fails here.
        """
        adapter = self.driver.bridge._adapter
        self.assertIs(type(adapter), self.driver.adapter_module.SemanticAdapter)
        self.assertEqual(Path(self.driver.adapter_module.__file__).resolve(),
                         (ADAPTER_SCRIPTS / "semantic_adapter.py").resolve())


class Phase5FullChainTranscodeDriftTest(unittest.TestCase):
    """The harness's two hand-made mappings, asserted against the production ones.

    Neither production file can be linked into a host build, so the copies are unavoidable; what is
    avoidable is the copies drifting. These are source-text assertions because the alternative -- a
    second implementation that agrees with itself -- is the failure they exist to catch.
    """

    def _function(self, name):
        body = _harness_source().split(name, 1)
        self.assertEqual(len(body), 2, "the harness no longer defines %s" % name)
        return body[1].split("\n}\n", 1)[0]

    def test_the_status_transcode_matches_the_production_stream(self):
        """`streams/PHASE5_LANDING_STATUS.hpp` is the bridge's whole view of the flight.

        Compared assignment by assignment rather than as a block: a whole-block comparison would pass
        on a reordering that changed nothing and fail on a rename that changed nothing either, which
        is the opposite of what is wanted.
        """
        stream = PX4_DIR / "src" / "modules" / "mavlink" / "streams" / "PHASE5_LANDING_STATUS.hpp"
        self.assertTrue(stream.is_file(), "the production status stream is missing: %s" % stream)
        production = stream.read_text(encoding="utf-8")

        message = re.search(r"mavlink_phase5_landing_status_t message\{\};(.*?)mavlink_msg_phase5",
                            production, re.S)
        self.assertIsNotNone(message, "the production status stream no longer fills a message")
        assignments = re.findall(r"message\.(\w+)\s*=\s*([^;]+);", message.group(1))
        self.assertTrue(assignments, "the production status stream assigns no fields")

        harness = self._function("fullChainSendStatus")
        for field, value in assignments:
            self.assertIn("message.%s = %s;" % (field, value.strip()), harness,
                          "the harness's status copy disagrees with the production stream on %s"
                          % field)

    def test_the_evidence_decode_matches_the_production_receiver(self):
        """`MavlinkReceiver::handle_message_phase5_landing_evidence` is the other direction.

        Every field the receiver writes is a field the harness's copy has to write, and the target
        check guarding them has to be the same check: a receiver that admitted a message for another
        vehicle and a copy that did not would make this scenario a test of the copy.
        """
        receiver = (PX4_DIR / "src" / "modules" / "mavlink" / "mavlink_receiver.cpp").read_text(
            encoding="utf-8")
        start = receiver.find("void MavlinkReceiver::handle_message_phase5_landing_evidence")
        self.assertNotEqual(start, -1, "the receiver no longer handles Phase 5 evidence")
        body = receiver[start:receiver.find("\n}\n", start)]

        harness = self._function("fullChainDecodeEvidence")

        for field in ("protocol_version", "px4_boot_nonce", "flight_session_id", "sender_session_id",
                      "sequence", "vehicle_heading_timestamp", "target_ground_heading_rad_ned",
                      "relative_ttl_us"):
            self.assertIn("uorb_evidence.%s = " % field, body,
                          "the receiver no longer maps %s; the harness copy is now a second contract"
                          % field)
            self.assertIn("out.%s = " % field, harness,
                          "the harness's evidence copy no longer maps %s" % field)

        # The arrival stamp is this side's clock and never the sender's: a sender-supplied instant
        # would let a bridge with a wrong clock hold a heading indefinitely.
        self.assertIn("uorb_evidence.timestamp = hrt_absolute_time();", body)
        self.assertIn("out.timestamp = hrt_absolute_time();", harness)
        # ...and the identity fields the routing rules read, on both sides.
        self.assertIn("MAV_COMP_ID_ALL", body)
        self.assertIn("MAV_COMP_ID_ALL", harness)
        self.assertIn("out.source_system = frame.sysid;", harness)
        self.assertIn("out.source_component = frame.compid;", harness)

    def test_the_harness_gives_the_bridge_a_real_wait(self):
        """The wait bound, read from the harness rather than restated, and required to be a real one.

        A wait of a handful of cycles would make every exchange check a race; a wait with no bound at
        all would hang the suite instead of failing it.
        """
        attempts = _harness_constant(ATTEMPTS_RE, "kFullChainAttempts")
        poll_ms = _harness_constant(POLL_MS_RE, "kFullChainPollMs")
        self.assertGreaterEqual(attempts * poll_ms, 5_000,
                                "the harness gives the bridge less than five seconds of wall clock")

    def test_the_expiry_advance_outlives_the_lease_it_means_to_run_out(self):
        """The one number that makes the expiry scenario mean what it says.

        The harness advances the clock past the bridge's `relative_ttl_us` to run the lease out. If
        the advance were shorter than the lease the message actually carried, the "expiry" cycle
        would be a second vision cycle and the check would pass for the wrong reason -- silently,
        because the vision branch is itself a legitimate outcome.
        """
        advance = _harness_constant(TTL_ADVANCE_RE, "kFullChainTtlUs")
        self.assertGreater(advance, BRIDGE_RELATIVE_TTL_US,
                           "the harness runs the clock out by %d us but the bridge leases for %d us"
                           % (advance, BRIDGE_RELATIVE_TTL_US))

        evidence_h = (MANAGER_DIR / "runway_takeoff" / "Phase5Evidence.h").read_text(encoding="utf-8")
        ceiling = re.search(r"kMaxLeaseTtlUs = ([\d']+);", evidence_h)
        self.assertIsNotNone(ceiling, "Phase5Evidence no longer declares a lease ceiling")
        self.assertLessEqual(BRIDGE_RELATIVE_TTL_US, int(ceiling.group(1).replace("'", "")))

    def test_the_guidance_this_suite_feeds_is_one_the_adapter_accepts(self):
        """The driver's JSON, validated by the production validator rather than by this file.

        If the guidance were refused, the bridge would silently send nothing and the harness would
        fail its wait -- which would read as a broken link rather than as a bad fixture, and would be
        debugged in the wrong place.
        """
        _install_ros_stubs()
        entry = str(ADAPTER_SCRIPTS)
        while entry in sys.path:
            sys.path.remove(entry)
        sys.path.insert(0, entry)
        sys.modules.pop("semantic_adapter", None)
        import semantic_adapter as adapter_module

        adapter = adapter_module.SemanticAdapter(adapter_module.AdapterConfig(
            calibrated_yaw_sign=1, max_visual_correction_deg=12.0, heading_status_max_age_sec=0.25,
            cached_advice_timeout_sec=BRIDGE_CACHED_ADVICE_TIMEOUT_SEC,
            relative_ttl_us=BRIDGE_RELATIVE_TTL_US, aligned_correction_tolerance_deg=1.0))
        reason, correction, _, _ = adapter._validate_command(json.loads(GUIDANCE_JSON))
        self.assertIsNone(reason, "the guidance fixture is refused: %s" % reason)
        self.assertAlmostEqual(correction, GUIDANCE_CORRECTION_DEG)


class Phase5FullChainMutationTest(unittest.TestCase):
    """Every rule the chain claims to check, checked by breaking it.

    A passing check proves nothing on its own: it can pass because the rule holds, because the
    scenario never reached the branch, or because an earlier refusal masked it. Compiling a mutant
    that breaks exactly one rule and requiring a check to fail by name is what separates those. The
    mutated sources live in a temporary directory and never touch the repository.
    """

    def _assert_caught(self, name, result, driver):
        output = result.stdout.decode("utf-8", "replace")
        self.assertIsNone(driver.error,
                          "the bridge raised under the %s mutant: %r" % (name, driver.error))
        self.assertNotEqual(
            result.returncode, 0,
            "the chain with %s mutated still passed every check, so no check in this suite is "
            "actually testing that rule:\n%s" % (name, output[-6000:]))
        failed = [line.split()[1] for line in output.splitlines()
                  if line.startswith("CHECK") and " FAIL" in line]
        self.assertTrue(failed, "the %s mutant failed with no failing check named:\n%s"
                        % (name, output[-6000:]))
        return failed

    def _run_manager_mutant(self, index):
        name, relative, old, new = BEHAVIOURAL_MUTATIONS[index]
        work, overrides = manager_mutant(name, relative, old, new)
        try:
            result, driver = run_full_chain(source_overrides=overrides)
        finally:
            shutil.rmtree(work, ignore_errors=True)
        return name, self._assert_caught(name, result, driver)

    def test_the_session_gate_is_load_bearing(self):
        name, failed = self._run_manager_mutant(0)
        self.assertIn("full_chain_no_session_before_the_handoff", failed)

    def test_the_landed_gate_is_load_bearing(self):
        name, failed = self._run_manager_mutant(1)
        self.assertIn("full_chain_airborne_flight_is_not_eligible", failed)

    def test_the_owed_neutral_is_load_bearing(self):
        """R1's own guard.

        With the cleanup branch removed, new evidence takes the wheel while a reset is still owed,
        and the check that says so is the one that has to fail.
        """
        name, failed = self._run_manager_mutant(2)
        self.assertIn("full_chain_usable_evidence_does_not_skip_the_owed_neutral", failed)

    def test_the_hold_is_load_bearing(self):
        """The release has to outlive the cycle it is published on.

        With the hold removed, the release is a single-cycle pulse. The check that catches it is the
        one about the cycle after: the manager is back to native and publishing NAN, which preserves
        the cached heading in any controller that did not happen to run on the release cycle. The
        chain run drives the controller once between every manager cycle, so the miss is made
        deterministic rather than waited for.
        """
        name, failed = self._run_manager_mutant(3)
        self.assertIn("full_chain_the_release_is_held_until_the_controller_reads_it", failed)

    def test_the_consumer_heartbeat_is_load_bearing(self):
        """The evidence that the release was read, and nothing else, is what ends the hold.

        Dropped to the value an unpublished topic produces, the hold never ends: the rollout is
        stranded with a neutral wheel for the rest of the flight. That is the fail-closed direction,
        which is why it takes a check about the hold *ending* to notice it -- a suite that only
        asserted the neutral was on the topic would call this a pass.
        """
        name, failed = self._run_manager_mutant(4)
        self.assertIn("full_chain_the_hold_ends_on_the_controllers_read", failed)

    def test_the_carried_obligation_is_load_bearing(self):
        """The finding this rework answers, and the check that has to catch its return.

        With the `!session_active` branch back to dropping the latch and the owed reset -- which is
        what it did before -- the exit looks clean and the wheel looks like nobody's business, while
        the heading the previous vision cycle wrote is still in the controller. The scenario stops
        the consumer across the exit, so there is no read for the dropped obligation to hide behind:
        the check that fails is the one about the obligation still standing on the far side of it,
        and re-entry is where a dropped obligation becomes a wheel that is never cleared.
        """
        name, failed = self._run_manager_mutant(5)
        self.assertIn("full_chain_the_exit_leaves_the_obligation_standing", failed)

    def test_the_evidence_lane_is_load_bearing(self):
        """The bridge addressing the Phase 3 companion link instead of the Phase 5 one.

        Nothing else changes -- the same payload, the same dialect, the same adapter -- so a run that
        still passed here would be reading evidence that never crossed the Phase 5 link.
        """
        name, relative, old, new = TRANSPORT_MUTATION
        scripts_root = scripts_mutant(name, relative, old, new)
        try:
            result, driver = run_full_chain(scripts_root=scripts_root)
        finally:
            shutil.rmtree(scripts_root, ignore_errors=True)
        failed = self._assert_caught(name, result, driver)
        self.assertIn("full_chain_evidence_arrives_from_the_wire", failed)

    def test_every_declared_mutation_has_a_test_that_runs_it(self):
        covered = [name for name in dir(self) if name.endswith("_is_load_bearing")]
        self.assertEqual(len(BEHAVIOURAL_MUTATIONS), 6,
                         "a mutation was added without a test to run it")
        self.assertEqual(len(covered), len(BEHAVIOURAL_MUTATIONS) + 1,
                         "the bridge-side mutation is counted in this total too")


if __name__ == "__main__":
    unittest.main(verbosity=2)
