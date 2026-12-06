"""The Phase 5 change, run as a differential against the Phase 3 code it must not disturb.

The Phase 5 ownership work reached into `runwaytakeoff::Phase5Rollout`, which is not a Phase 5
type in the sense that matters here: it is the arbiter for the post-landing wheel, and its decisions
on every cycle that is *not* post-landing-with-a-reserved-heading are Phase 3's decisions -- the
release, the neutral reset, the cached heading, the alarm, the disarm dwell. A change that added a
facility, an allocation path and seven new verdict fields to that type is exactly the kind of change
that alters a Phase 3 branch while every new-field test still passes.

Reading the diff is not a proof, because the proof has to cover inputs nobody wrote down. So this
suite takes the pre-change sources preserved at step 1
(`outputs/phase5_g005_implementation/baseline/PX4-Autopilot/...`), compiles the *same* host harness
against both that tree and the tree under test, drives both through a fixed battery of rollout
scenarios with the registration facility left unattached -- which is what the mode manager does when
`P5R_EN` is off -- and requires the two traces to be byte-identical.

What makes the comparison mean something:

  * **The two trees are checked to be different.** A differential that compiled one directory twice
    would pass forever. The suite asserts the current header carries the facility pointer and the
    baseline header does not, that the arbiter's own `State` is byte-identical between them, and that
    the baseline's `Verdict` field list is a strict prefix of the current one. Those three together
    are the shape the plan promised; a fourth difference would be a change nobody declared.
  * **The battery is checked to be non-vacuous.** Identical traces of a battery that never left the
    `disabled` branch would prove nothing. The suite requires the trace to reach every owner, the
    release, the reset, the cache-unconfirmed latch, the cleanup fault, the send-cap suspension, the
    stop-evidence alarm and the disarm approval -- the Phase 3 behaviours the change is most likely
    to have disturbed, and the same ones the snapshot suite covers from the other direction.
  * **The battery is checked to be deterministic.** Each build is run twice in-process and the two
    runs must agree. A trace that varies between two runs of one binary would make a cross-build
    match meaningless, and uninitialised state is precisely how that happens.
  * **The thresholds are read off the configuration.** The `VALUE` lines the harness prints are
    checked against the constants in the header actually compiled, so the battery is asserted to have
    been run under the real `kStopSpeedM_s`, `kResetAcksNeeded`, `kMaxNeutralFrames`,
    `kRunwayControlFreshnessUs` and the rest rather than under a copy of them.

The wheel path and the two files a host cannot link
----------------------------------------------
`runwaytakeoff::Phase5Rollout` is not the only Phase 3 code this change sits on. Three production
translation units are also Phase 3 execution paths, and the second half of this suite covers them,
because a differential that only ever compared the arbiter would be a differential over the file the
change was written in rather than over the paths the change reaches.

  * **`WheelController`** -- the only one of the three that is host-linkable, so it gets a real
    execution differential: `phase5_phase3_wheel_differential_harness.cpp` drives the three branches
    of the wheel block in `FixedwingAttitudeControl::Run()` as a fixed battery, and the same program
    is compiled against the pre-change controller and the one under test. The suite requires the two
    traces to be byte-identical, and it requires the differential to be *sensitive* -- but the two
    sides of that are not the ones an earlier draft claimed. The change does **not** give the three
    state fields declared starting values; the plan's declaration revert puts them back to the
    uninitialised members they were, so a controller nobody has driven holds whatever its storage
    held in *both* trees. What is required instead is (a) that the three declarations are byte-
    identical to the pre-change ones, (b) that the equality is between *defined* states, established
    by the production methods themselves rather than by the storage the object happens to land in,
    and (c) that the never-run read is exposed rather than papered over: two runs over two different
    fill patterns must answer differently, which is a measurement of the read and not a remark about
    it. A single-point mutation in the controller's arithmetic is what proves the comparison would
    have noticed a difference.
  * **`FixedwingAttitudeControl.cpp` and `FixedWingModeManager.cpp`** -- their differential is also
    source-level, as a tape: every Phase 3 statement of the wheel block, the heading producers and
    the frame timestamps must appear, in the same order and the same number of times, in both trees.
    A tape is not an execution, and it is not offered as one here; the execution of both files is
    the fourth differential below, and the tape stays because it catches a reordering the execution
    cannot be asked about.

The whole production tree, executed
-----------------------------------
A tape over two files is still a reading. The fourth differential is the one the plan's acceptance
actually asks for: **the whole host-buildable production tree, compiled twice from two source sets
that differ in exactly the production files this change touches, and driven through the same driver
over the same battery of scenarios for a byte-identical trace.**

The driver is the navigator-landing-binding harness, built and run by
`phase5_navigator_landing_binding_test.build_and_run_harness`, which links the real
`FixedWingModeManager.cpp`, the real navigator, plan, overlay, evidence admission and fault state
machine, and the real semantic adapter's own scenarios -- and executes them, rather than reading
them. The pre-change half is compiled from the copies preserved at step 1, staged into a complete
tree: `source_overrides` puts a replacement's own directory first on the include path, so the two
module directories are copied whole and the changed files put back, which is what makes a quoted
include from a staged file resolve to that tree rather than to the tree under test.

Three properties make the comparison mean something, and each is asserted:

  * **The staged tree is the preserved pre-change tree.** Every staged file is checked by digest
    against the copy preserved at step 1 and against the file it replaced, at the moment the build
    was launched -- a differential whose second build silently compiled the first tree would pass
    forever.
  * **Both builds ran the same driver over the same battery.** The banner, the summary, the check
    count and the check families are compared, so a build that stopped early cannot match by
    emitting less.
  * **The comparison is sensitive to the source it compiles.** A third build of the *same* staged
    tree, with one substitution in a file this change does not touch (`LandingGeometry::reasonToken`,
    whose answer is printed into the detail of hundreds of the driver's checks), must produce a
    different trace. That is what separates "the two trees agree" from "the second build was the
    first build".

The suite never starts a simulator, never touches the Phase 3 baseline copies, and never writes
outside its own temporary directory.
"""

import difflib
import hashlib
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"
TEST_DIR = Path(__file__).resolve().parent

RUNWAY_DIR = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "runway_takeoff"
ROLLOUT_HEADER = RUNWAY_DIR / "Phase5Rollout.h"
ROLLOUT_SOURCE = RUNWAY_DIR / "Phase5Rollout.cpp"
HARNESS_SOURCE = TEST_DIR / "phase5_phase3_differential_harness.cpp"

# The pre-change sources preserved at step 1. They are the reference the differential is against, so
# their absence is a failure rather than a skip: without them there is no differential, only a run.
BASELINE_RUNWAY_DIR = (
    REPO_ROOT / "outputs" / "phase5_g005_implementation" / "baseline" / "PX4-Autopilot"
    / "src" / "modules" / "fw_mode_manager" / "runway_takeoff"
)
BASELINE_HEADER = BASELINE_RUNWAY_DIR / "Phase5Rollout.h"
BASELINE_SOURCE = BASELINE_RUNWAY_DIR / "Phase5Rollout.cpp"

# The wheel path: the second, and the only executable, differential. Both compiles share the tree
# under test's support headers -- `lib/geo`, `mathlib`, `matrix` and the build directory -- so exactly
# one thing varies between them, which is which `fw_wheel_controller.{h,cpp}` pair is compiled.
FW_ATT_DIR = PX4_DIR / "src" / "modules" / "fw_att_control"
WHEEL_HEADER = FW_ATT_DIR / "fw_wheel_controller.h"
WHEEL_SOURCE = FW_ATT_DIR / "fw_wheel_controller.cpp"
ATT_CONTROL_SOURCE = FW_ATT_DIR / "FixedwingAttitudeControl.cpp"
MODE_MANAGER_SOURCE = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.cpp"
WHEEL_HARNESS_SOURCE = TEST_DIR / "phase5_phase3_wheel_differential_harness.cpp"

BASELINE_MODULES_DIR = (
    REPO_ROOT / "outputs" / "phase5_g005_implementation" / "baseline" / "PX4-Autopilot"
    / "src" / "modules"
)
BASELINE_FW_ATT_DIR = BASELINE_MODULES_DIR / "fw_att_control"
BASELINE_WHEEL_HEADER = BASELINE_FW_ATT_DIR / "fw_wheel_controller.h"
BASELINE_WHEEL_SOURCE = BASELINE_FW_ATT_DIR / "fw_wheel_controller.cpp"
BASELINE_ATT_CONTROL_SOURCE = BASELINE_FW_ATT_DIR / "FixedwingAttitudeControl.cpp"
BASELINE_MODE_MANAGER_SOURCE = BASELINE_MODULES_DIR / "fw_mode_manager" / "FixedWingModeManager.cpp"

# The include path both wheel compiles are given. Everything here belongs to the tree under test and
# none of it is Phase 5 code: these resolve the controller's own `lib/geo`, `mathlib` and `matrix`
# includes, which the change does not touch, so both builds see identical support code.
WHEEL_INCLUDE_DIRS = (
    "src", "src/lib", "platforms/common/include", "src/lib/matrix",
    "build/px4_sitl_default", "build/px4_sitl_default/src/lib",
)

# What the wheel harness may include. The controller it tests includes nothing at all, so a harness
# that reached for anything beyond the standard headers and the header under test would mean the
# execution differential had stopped being host-runnable.
WHEEL_PERMITTED_INCLUDES = {
    "<cmath>", "<cstdint>", "<cstdio>", "<cstring>", "<new>", '"fw_wheel_controller.h"',
}

# The wheel block's Phase 3 statements, in the order the block uses them. Ordered, because a Phase 3
# statement that moved is a Phase 3 behaviour that changed and a count of them would not notice.
#
# The comparison is scoped to the region between these two markers -- the block's own first two
# declarations and its last statement -- and that scoping is load-bearing rather than cosmetic: the
# Phase 5 work adds statements elsewhere in this file that are textually identical to statements here
# (`clear_phase5_owned_wheel()` ends with the same `_steering_wheel_yaw_setpoint = NAN;` this block
# uses), and a whole-file search would count those as Phase 3 statements and report a difference the
# block does not have.
CONSUMER_REGION_START = (
    "\t\tconst bool wheel_controller_enabled = _param_fw_w_en.get()"
    " && _vcontrol_mode.flag_control_auto_enabled"
)
CONSUMER_REGION_END = "\t\t_landing_gear_wheel.normalized_wheel_setpoint = PX4_ISFINITE(wheel_u) ? wheel_u : 0.f;"

PHASE3_CONSUMER_STATEMENTS = (
    "if (runway_control_recent && runway_control.wheel_steering_neutral) {",
    "const bool wheel_controller_enabled = _param_fw_w_en.get()",
    "_wheel_ctrl.reset_integrator();",
    "_steering_wheel_yaw_setpoint = NAN;",
    "if (PX4_ISFINITE(runway_control.wheel_steering_heading_rad)) {",
    "} else if (!PX4_ISFINITE(_steering_wheel_yaw_setpoint)) {",
    "_steering_wheel_yaw_setpoint = runway_control.wheel_steering_heading_rad;",
    "_steering_wheel_yaw_setpoint = euler_angles.psi();",
    "_wheel_ctrl.control_attitude(_steering_wheel_yaw_setpoint, euler_angles.psi());",
    "const float wheel_controller_output = wheel_controller_enabled ? _wheel_ctrl.control_bodyrate(dt,",
    "wheel_u = wheel_controller_output + runway_control.wheel_steering_nudging_rate;",
    "wheel_u = _manual_control_setpoint.yaw; // direct yaw stick to wheel steering",
    CONSUMER_REGION_END,
)

# The one statement the Phase 5 work inserts into the wheel block, and the only difference the region
# comparison is allowed to see. It is the refusal arm: a frame the arbitration claims and the ledger
# will not attribute to this object, on which the wheel holds the heading it is already on. Named here
# so that a second insertion cannot hide behind the first.
DECLARED_CONSUMER_INSERTIONS = ("_steering_wheel_yaw_setpoint = euler_angles.psi();",)

# The Phase 3 heading producers in the manager, and the frame stamps that identify a wheel frame. Every
# one of these is a statement the arbitration must keep making, and the manager's own comparison is
# over the whole file -- the Phase 5 work reaches this file's rollout section, and there is no region
# boundary to scan between.
#
# Two of them are reused as text by what the work adds: the release hold publishes a
# `release_hold_runway_control` whose frame stamp and neutral flags are spelled the way the Phase 3
# producer spells its own. The scan therefore matches from a statement boundary rather than anywhere in
# the line, so those longer statements are not counted as these ones -- see
# `phase3_statement_sequence`. The tape is what decides whether the reuse went too far: if the work had
# rewritten one of these statements rather than added a longer one beside it, the tape would show it.
PHASE3_MANAGER_STATEMENTS = (
    "alignment_runway_control.wheel_steering_heading_rad = _ground_alignment.active() ?",
    "fw_runway_control.wheel_steering_heading_rad = NAN;",
    "fw_runway_control.wheel_steering_heading_rad = phase3_handoff_heading_hold ?",
    "fw_runway_control.timestamp = now;",
    "alignment_runway_control.timestamp = now;",
    "hold_runway_control.timestamp = now;",
    "fw_runway_control.wheel_steering_neutral =",
    "fw_runway_control.wheel_steering_enabled =",
)

# The floor on each tape, so that a statement list which stopped matching both trees would fail rather
# than pass by finding nothing on either side.
MINIMUM_CONSUMER_TAPE = 12
MINIMUM_MANAGER_TAPE = 15

# What the wheel battery has to reach for the comparison to say anything, and the floor on its size.
WHEEL_REQUIRED_STEPS = 20
WHEEL_REQUIRED_SEQUENCES = ("A", "B", "C", "D", "E")

# The three state fields, as the pre-change header declares them: no initialiser on any of them. The
# plan's declaration revert is exactly this, so it is pinned as text here and compared byte for byte
# against the header under test rather than described.
WHEEL_STATE_DECLARATIONS = (
    "float _last_output;",
    "float _integrator;",
    "float _body_rate_setpoint;",
)

# The two fill patterns the controller is constructed on: all-zero bytes, and 1.0e7f repeated --
# finite, positive, far outside every range the controller clamps to, and not a pattern any real
# prior cycle produces.
WHEEL_RESIDUE_PATTERNS = ("R0", "R1")

# The prepared-state steps. The same two patterns again, this time with the production methods run in
# the one order that leaves nothing undefined: `reset_integrator()` writes the integrator, a finite
# `control_attitude()` writes the body-rate setpoint, and the first `control_bodyrate()` at or below
# the integration gate writes the last output without reading the other two first.
WHEEL_PREPARED_PATTERNS = ("P0", "P1")

# The prepared battery prints five values for each of its six enabled cycles and three for its neutral
# one, so the floor sits well below that but far above a run that stopped after the preparation.
WHEEL_PREPARED_MINIMUM_VALUES = 20

# The single-point substitution that proves the wheel comparison would have seen a difference. It
# multiplies the feed-forward term by 1 + 2^-10, which is exactly representable and moves every
# output the term contributes to by about a thousandth -- orders of magnitude above float epsilon and
# far below anything the controller clamps away.
WHEEL_SENSITIVITY_OLD = "\t_last_output = _body_rate_setpoint * _k_ff * groundspeed_scaler +"
WHEEL_SENSITIVITY_NEW = (
    "\t_last_output = 1.0009765625f * _body_rate_setpoint * _k_ff * groundspeed_scaler +"
)

CHECK_LINE = re.compile(r"^CHECK (?P<name>\S+) (?P<verdict>PASS|FAIL)(?: (?P<detail>.*))?$")
SUMMARY_LINE = re.compile(r"^SUMMARY checks=(?P<checks>\d+) failures=(?P<failures>\d+)$")
SCENE_LINE = re.compile(r"^SCENE (?P<name>\S+) run=(?P<run>\d+)$")
CYCLE_LINE = re.compile(
    r"^CYCLE (?P<scene>\S+) (?P<cycle>\d+) (?P<now>\d+) "
    r"reason=(?P<reason>\d+)/(?P<reason_token>\S+) owner=(?P<owner>\S+) "
    r"sa=(?P<session>\d) auth=(?P<authoritative>\d) we=(?P<wheel_enabled>\d) "
    r"wn=(?P<wheel_neutral>\d) wh=(?P<wheel_heading>\S+) "
    r"va=(?P<vision>\d) nri=(?P<reset_issued>\d) rp=(?P<reset_pending>\d) "
    r"cs=(?P<suspended>\d) cu=(?P<cache_unconfirmed>\d) cf=(?P<cleanup_fault>\d) "
    r"nfs=(?P<neutral_frames>\d+) al=(?P<alarm>\d) sea=(?P<stop_evidence_alarm>\d) "
    r"dd=(?P<defer_disarm>\d) dr=(?P<disarm_ready>\d) "
    r"sde=(?P<stop_dwell_elapsed>\d+) \| .*\| gate=(?P<gate>[01]{4}) owns=(?P<owns>[01]{4})$"
)
VALUE_LINE = re.compile(r"^VALUE (?P<name>\S+) (?P<value>\S+)$")
CLAMP_LINE = re.compile(r"^CLAMP (?P<kind>\S+) (?P<requested>\S+) (?P<bound>\S+)$")

# What the harness and the arbiter may include. Both are executed on the host -- that is the whole
# reason the policy is verifiable here -- so an include that only resolves inside the firmware would
# take the differential out of reach. The arbiter's own set is pinned by the snapshot suite; this is
# the harness's, which is allowed the printing and container headers and nothing else.
HARNESS_PERMITTED_INCLUDES = {
    "<cmath>", "<cstdint>", "<cstdio>", "<cinttypes>", "<initializer_list>", "<vector>",
    '"Phase5Rollout.h"',
}

# The fields this change adds to the arbiter's inputs. Present in the tree under test, absent from the
# baseline, named here for the same reason the verdict's additions are: a list of what is supposed to
# be different is what makes "everything else is the same" a statement instead of a hope.
DECLARED_NEW_INPUT_FIELDS = (
    "uint64_t speed_sample_us{0};",
    "Phase5WheelConsumerRegistry *phase5_registry{nullptr};",
)

# The floor on the pre-change field list, so a comparison that stopped reading either header would
# fail rather than pass by comparing two empty lists.
MINIMUM_INPUT_FIELDS = 15

# The floor on the number of `Inputs` constructions the scan below has to find. There are eighteen in
# the tree; the floor is well under that but far above a scan whose glob stopped matching.
MINIMUM_INPUTS_CONSTRUCTIONS = 10

# The two trees `Inputs` can be named from. It is a nested type of `Phase5Rollout`, so the only code
# that can construct one is the module that declares it and the host harnesses that include it -- and
# a scan that looked at the whole firmware would be reading thousands of files to answer a question
# about eighteen lines.
INPUTS_CONSTRUCTION_ROOTS = ("src/modules/fw_mode_manager", "test")

# A construction of `Inputs`: the type name, an object name, and whatever stands between the braces.
_INPUTS_CONSTRUCTION = re.compile(
    r"\bInputs\s+(?P<name>[A-Za-z_][A-Za-z0-9_]*)\s*\{(?P<body>[^}]*)\}", re.MULTILINE
)


def scan_inputs_constructions():
    """Every construction of `Inputs` under the two roots, split into positional and value ones.

    The point of the scan is the claim that inserting a field in the middle of `Inputs` reorders
    nobody's inputs: that holds exactly when every construction leaves the braces empty and assigns
    by name afterwards, and it stops holding the moment one caller writes its arguments in. So the
    answer is the list of constructions that do put something between the braces, with the file and
    line, and a count of the ones that do not.
    """
    positional = []
    empty = 0
    for root in INPUTS_CONSTRUCTION_ROOTS:
        for path in sorted((PX4_DIR / root).rglob("*")):
            if path.suffix not in (".cpp", ".h", ".hpp") or not path.is_file():
                continue
            for number, line in enumerate(path.read_text(encoding="utf-8", errors="replace").splitlines(), 1):
                for match in _INPUTS_CONSTRUCTION.finditer(line):
                    if match.group("body").strip():
                        positional.append("%s:%d: %s" % (path.relative_to(PX4_DIR), number,
                                                         line.strip()))
                    else:
                        empty += 1
    return positional, empty


# The fields the plan adds to the verdict. Present in the tree under test, absent from the baseline:
# the one difference that is supposed to be there, named so that it cannot become a hiding place.
DECLARED_NEW_VERDICT_FIELDS = (
    "frame_purpose",
    "ownership_token",
    "ownership_allocated",
    "ownership_refused",
    "ownership_refusal",
    "registry_obligation",
    "registry_fault",
)

# The fields the rework rounds add to the state the arbiter *carries*, as opposed to its verdict.
#
# `dwell_last_us` is the cycle the stop dwell last ran on, and it exists because the elapsed time is
# a subtraction: testing it only against `dwell_start_us` catches a clock that jumped behind the
# start and misses one that stepped back by less than the dwell has already run -- 1 s, 4 s, then
# 3.5 s, which is credited as 2.5 s of settling the vehicle never spent on the ground.
#
# `dwell_sample_us` is the stamp of the last speed sample the running dwell consumed, and it exists
# because the elapsed time is also a claim about an *interval*: freshness asks whether the current
# sample measures now, and neither it nor either clock check asks whether the interval was measured
# at all. A schedule that stopped for four seconds and then resumed supplies a start, an end and two
# fresh samples with nothing covering the stretch between them, and the difference is credited as a
# stop nobody watched. The chain rule the field carries -- each sample's coverage must meet the
# next one's, within `kSpeedSampleMaxAgeUs` -- is the arbiter's own record of that interval, and a
# break in it restarts the dwell with nothing elapsed.
#
# Both are appended, and they are the only additions:
# `test_the_arbiters_own_state_only_gained_the_declared_fields` requires the baseline's fields to be
# unchanged and in order ahead of them.
DECLARED_NEW_STATE_FIELDS = (
    "dwell_last_us",
    "dwell_sample_us",
)

# Behaviours the battery has to reach for the comparison to say anything. Each is a Phase 3 outcome
# this change sits on top of, and each is asserted to have occurred at least once in the trace.
REQUIRED_REASON_TOKENS = (
    "disabled",
    "not_landed",
    "vision_active",
    "evidence_invalid",
    "evidence_expired",
    "manual_override",
    "cleanup_owed",
    "cleanup_suspended",
    "cache_unconfirmed",
    "auto_disabled",
)

REQUIRED_OWNER_TOKENS = ("native", "vision", "neutral_reset")

REQUIRED_OBSERVATIONS = {
    "vision_authority": "vision",
    "neutral_reset_issued": "reset_issued",
    "cache_unconfirmed": "cache_unconfirmed",
    "cleanup_fault": "cleanup_fault",
    "cleanup_suspended": "suspended",
    "stop_evidence_alarm": "stop_evidence_alarm",
    "alarm": "alarm",
    "disarm_ready": "disarm_ready",
    "defer_disarm": "defer_disarm",
    "session_active": "session",
    "wheel_neutral": "wheel_neutral",
}

# A battery that stopped running early would still compare equal to itself. The scenario set has 23
# scenes and just over five thousand cycles; the floor is well below that but far above a partially
# emitted run.
MINIMUM_CYCLES = 4000
MINIMUM_SCENES = 20


def _cpp_float(text):
    """Render a C++ float literal the way the harness's `%.9g` of a float would."""
    value = float(text.rstrip("fF"))
    return "%.9g" % struct.unpack("f", struct.pack("f", value))[0]


def _struct_block(source, name):
    """The body of a `struct <name> { ... };` at one tab of indentation, comments stripped."""
    match = re.search(r"^\tstruct %s \{\n(?P<body>.*?)^\t\};$" % re.escape(name), source,
                      re.MULTILINE | re.DOTALL)
    if match is None:
        raise AssertionError("no `struct %s` found to compare" % name)
    return match.group("body")


# A member declaration: a type, an optional pointer or reference sigil, a name, and an optional
# brace initialiser. Matched rather than approximated, so that a declaration this does not understand
# is left out of the comparison instead of being silently mangled into a different one.
_DECLARATION_LINE = re.compile(
    r"^\t\t(?P<type>[A-Za-z_][A-Za-z0-9_:<>]*)\s+(?P<sigil>[*&]*)\s*"
    r"(?P<name>[A-Za-z_][A-Za-z0-9_]*)\s*(?P<init>\{[^}]*\})?;$"
)


def _declared_fields(body):
    """The member declarations in a struct body, in order, with comments removed."""
    stripped = re.sub(r"//[^\n]*", "", body)
    declarations = []
    for line in stripped.splitlines():
        match = _DECLARATION_LINE.match(line)
        if match:
            declarations.append(
                "%s %s%s%s;" % (match.group("type"), match.group("sigil"), match.group("name"),
                                match.group("init") or "")
            )
    return declarations


def _field_name(declaration):
    """The name a declaration declares, as `_declared_fields` rendered it."""
    match = _DECLARATION_LINE.match("\t\t" + declaration)
    if match is None:
        raise AssertionError("could not read a name out of %r" % declaration)
    return match.group("name")


def _compile(harness_path, source_dir, binary_path, timeout_seconds):
    """Compile the harness against one runway_takeoff directory."""
    result = subprocess.run(
        [
            "g++",
            "-std=gnu++17",
            "-O1",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-I", str(source_dir),
            "-o", str(binary_path),
            str(harness_path),
            str(source_dir / "Phase5Rollout.cpp"),
        ],
        cwd=str(REPO_ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=timeout_seconds,
    )
    if result.returncode != 0:
        raise AssertionError(
            "the differential harness did not compile against %s:\n%s"
            % (source_dir, result.stdout.decode("utf-8", "replace"))
        )


def build_and_run(timeout_seconds=600):
    """Build the harness against both trees and return their stdout, as text."""
    for path in (BASELINE_HEADER, BASELINE_SOURCE):
        if not path.is_file():
            raise AssertionError(
                "the pre-change sources the differential is against are missing at %s; the "
                "differential cannot be run as a tape of the current tree against itself" % path
            )

    with tempfile.TemporaryDirectory(prefix="phase5_phase3_differential_") as work_dir:
        outputs = {}

        for tag, source_dir in (("current", RUNWAY_DIR), ("baseline", BASELINE_RUNWAY_DIR)):
            binary = Path(work_dir) / ("differential_" + tag)
            _compile(HARNESS_SOURCE, source_dir, binary, timeout_seconds)

            run = subprocess.run(
                [str(binary)],
                cwd=str(REPO_ROOT),
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                timeout=timeout_seconds,
            )
            outputs[tag] = run.stdout.decode("utf-8", "replace")

    return outputs


def _compile_wheel(include_dir, source_dir, binary_path, timeout_seconds):
    """Compile the wheel harness against one `fw_wheel_controller` directory.

    `include_dir` is the directory the compiler resolves `"fw_wheel_controller.h"` from and
    `source_dir` the one it takes the implementation from; the harness itself, and the firmware
    support headers, are the same for both builds.
    """
    command = ["g++", "-std=gnu++17", "-O1", "-Wall", "-Wextra", "-Werror"]
    for directory in WHEEL_INCLUDE_DIRS:
        command += ["-I", directory]
    command += ["-I", str(include_dir), "-o", str(binary_path), str(WHEEL_HARNESS_SOURCE),
                str(source_dir / "fw_wheel_controller.cpp")]

    result = subprocess.run(
        command, cwd=str(PX4_DIR), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        timeout=timeout_seconds,
    )
    if result.returncode != 0:
        raise AssertionError(
            "the wheel differential harness did not compile against %s:\n%s"
            % (source_dir, result.stdout.decode("utf-8", "replace"))
        )


def build_and_run_wheel(timeout_seconds=600):
    """Build the wheel harness against both controllers and return their stdout, as text.

    A third build of the *pre-change* controller with one arithmetic substitution is included, and it
    exists for the same reason the full-tree differential's probe does: the two trees are supposed to
    agree, so their agreement cannot be evidence that the second compile read anything. The mutant is
    compiled from the pre-change directory with its implementation replaced by a copy of itself with
    one constant changed, and its trace has to differ from the tree under test.
    """
    for path in (BASELINE_WHEEL_HEADER, BASELINE_WHEEL_SOURCE):
        if not path.is_file():
            raise AssertionError(
                "the pre-change wheel controller the differential is against is missing at %s"
                % path
            )

    with tempfile.TemporaryDirectory(prefix="phase5_phase3_wheel_differential_") as work_dir:
        outputs = {}
        mutant_source = BASELINE_WHEEL_SOURCE.read_text(encoding="utf-8")
        if mutant_source.count(WHEEL_SENSITIVITY_OLD) != 1:
            raise AssertionError(
                "the wheel sensitivity probe site is not unique in %s (%d matches); a probe that "
                "rewrote more than one site would not be one substitution"
                % (BASELINE_WHEEL_SOURCE, mutant_source.count(WHEEL_SENSITIVITY_OLD))
            )

        mutant_dir = Path(work_dir) / "mutant_controller"
        mutant_dir.mkdir()
        for name in ("fw_wheel_controller.h", "fw_wheel_controller.cpp"):
            shutil.copyfile(BASELINE_FW_ATT_DIR / name, mutant_dir / name)
        (mutant_dir / "fw_wheel_controller.cpp").write_text(
            mutant_source.replace(WHEEL_SENSITIVITY_OLD, WHEEL_SENSITIVITY_NEW), encoding="utf-8"
        )

        builds = (
            ("current", FW_ATT_DIR, FW_ATT_DIR),
            ("baseline", BASELINE_FW_ATT_DIR, BASELINE_FW_ATT_DIR),
            ("sensitivity", mutant_dir, mutant_dir),
        )

        for tag, include_dir, source_dir in builds:
            binary = Path(work_dir) / ("wheel_" + tag)
            _compile_wheel(include_dir, source_dir, binary, timeout_seconds)

            run = subprocess.run(
                [str(binary)], cwd=str(PX4_DIR), stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, timeout=timeout_seconds,
            )
            outputs[tag] = run.stdout.decode("utf-8", "replace")

    return outputs


WHEEL_VALUE_LINE = re.compile(
    r"^VALUE (?P<sequence>\S+) (?P<cycle>-?\d+) (?P<name>\S+) (?P<bits>[0-9a-f]{8})$"
)


def wheel_values(output, sequences=None):
    """The wheel trace as `(sequence, cycle, name, bits)`, optionally for named sequences only.

    `sequences` is a collection of sequence tags rather than one tag, because the Phase 3 battery and
    the sensitivity measurement are different traces and a comparison that mixed them would be
    comparing the residue steps against the battery instead of each against its counterpart.
    """
    values = []
    for line in output.splitlines():
        match = WHEEL_VALUE_LINE.match(line.strip())
        if match is None:
            continue
        if sequences is not None and match.group("sequence") not in sequences:
            continue
        values.append((match.group("sequence"), int(match.group("cycle")),
                       match.group("name"), match.group("bits")))
    return values


def untagged(values):
    """The same trace with the sequence tag dropped, for comparing two steps of one battery."""
    return [(cycle, name, bits) for _, cycle, name, bits in values]


# A statement has to start where one can start: at the beginning of the line's text, or after
# something that is not part of an identifier. Without this, a statement list is a list of substrings
# and a *longer* statement containing one of them reads as that one -- `release_hold_runway_control
# .timestamp = now;` reads as `hold_runway_control.timestamp = now;`, and a tape meant to show that a
# Phase 3 statement is still being made reports an extra one that is really a different line.
def _statement_matchers(statements):
    """Each statement as a pattern that only matches it starting at a statement boundary."""
    return [(statement, re.compile(r"(?<![A-Za-z0-9_])" + re.escape(statement)))
            for statement in statements]


def phase3_statement_sequence(path, statements, start_marker=None, end_marker=None):
    """The Phase 3 statements a file contains, in the order they appear in it.

    A line that matches more than one statement is attributed to the first, which is why the lists
    above are kept in the order the file uses them. The result is a tape rather than a count: a Phase 3
    statement that moved, or that was dropped and replaced by an equal-looking one elsewhere, changes
    the tape while leaving any count of the statements unchanged.

    Each statement is matched from a statement boundary, so a declaration or a call that merely ends in
    one of these statements is not mistaken for it. The lists are written the way the file writes
    them, so this changes nothing about the statements that are genuinely there.

    When the two markers are given the scan is restricted to the region between them, inclusive, and
    their presence is required -- a region that could not be found would otherwise turn the comparison
    into a comparison of two empty tapes.
    """
    lines = path.read_text(encoding="utf-8").splitlines()

    if start_marker is not None or end_marker is not None:
        starts = [index for index, line in enumerate(lines) if line.rstrip() == start_marker.rstrip()]
        ends = [index for index, line in enumerate(lines) if line.rstrip() == end_marker.rstrip()]
        if len(starts) != 1 or len(ends) != 1:
            raise AssertionError(
                "%s: the region markers are not unique -- %d start, %d end"
                % (path.name, len(starts), len(ends))
            )
        if ends[0] <= starts[0]:
            raise AssertionError("%s: the region end precedes its start" % path.name)
        lines = lines[starts[0]:ends[0] + 1]

    sequence = []
    for line in lines:
        for statement, pattern in _statement_matchers(statements):
            if pattern.search(line):
                sequence.append(statement)
                break
    return sequence


def tape_edits(baseline, current):
    """What was done to one tape to get the other, as `difflib` describes it.

    Returned as three lists -- statements deleted from the baseline, statements replaced, and
    statements inserted into it -- so that a caller can assert about each separately instead of
    asserting equality and losing the reason it failed.
    """
    deleted, replaced, inserted = [], [], []
    matcher = difflib.SequenceMatcher(a=list(baseline), b=list(current), autojunk=False)
    for tag, i1, i2, j1, j2 in matcher.get_opcodes():
        if tag == "delete":
            deleted.append(list(baseline[i1:i2]))
        elif tag == "replace":
            replaced.append((list(baseline[i1:i2]), list(current[j1:j2])))
        elif tag == "insert":
            inserted.append(list(current[j1:j2]))
    return deleted, replaced, inserted


def split_runs(output):
    """The trace split by the harness's two in-process runs, with the run tag removed."""
    runs = {}
    current = None
    for line in output.splitlines():
        match = SCENE_LINE.match(line)
        if match:
            current = match.group("run")
            runs.setdefault(current, []).append("SCENE %s" % match.group("name"))
            continue
        if line.startswith("SCENE_END"):
            parts = line.split()
            if current is not None:
                runs.setdefault(current, []).append("SCENE_END %s" % parts[1])
            continue
        if line.startswith("CYCLE ") and current is not None:
            runs.setdefault(current, []).append(line)
    return runs


class Phase5Phase3DifferentialTest(unittest.TestCase):
    """The Phase 5 change against the Phase 3 sources it must leave alone."""

    @classmethod
    def setUpClass(cls):
        cls.outputs = build_and_run()
        cls.current = cls.outputs["current"]
        cls.baseline = cls.outputs["baseline"]

        cls.checks = {}
        cls.summary = None
        for line in cls.current.splitlines():
            stripped = line.strip()
            match = CHECK_LINE.match(stripped)
            if match:
                cls.checks[match.group("name")] = (
                    match.group("verdict") == "PASS",
                    match.group("detail") or "",
                )
                continue
            match = SUMMARY_LINE.match(stripped)
            if match:
                cls.summary = (int(match.group("checks")), int(match.group("failures")))

        cls.cycles = []
        for line in cls.current.splitlines():
            match = CYCLE_LINE.match(line)
            if match:
                cls.cycles.append(match.groupdict())

        cls.current_header = ROLLOUT_HEADER.read_text(encoding="utf-8")
        cls.baseline_header = BASELINE_HEADER.read_text(encoding="utf-8")

    # --- the harness itself ---------------------------------------------------------------------

    def test_the_harness_compiles_and_includes_nothing_from_the_firmware(self):
        includes = set(re.findall(r'^#include\s+(\S+)', HARNESS_SOURCE.read_text(encoding="utf-8"),
                                  re.MULTILINE))
        self.assertTrue(includes, "the harness declares no includes at all")
        self.assertEqual(
            includes - HARNESS_PERMITTED_INCLUDES, set(),
            "the differential harness must stay host-compilable; an include outside the permitted "
            "set takes the comparison somewhere this suite cannot run it",
        )

    def test_the_harness_reports_no_internal_failures(self):
        self.assertIsNotNone(self.summary, "the harness printed no SUMMARY line")
        checks, failures = self.summary
        self.assertGreater(checks, 0, "the harness declared no checks of its own")
        self.assertEqual(
            failures, 0,
            "the harness's own checks failed: %s" % {
                name: detail for name, (passed, detail) in self.checks.items() if not passed
            },
        )

    def test_the_declared_checks_all_ran_and_passed(self):
        expected = {
            "dwell_bound_cannot_be_loosened",
            "speed_bound_cannot_be_loosened",
            "disarm_deferral_fails_closed",
            "publish_gate_never_allows_disowned_content",
        }
        self.assertEqual(set(self.checks), expected)

    # --- the two trees are genuinely two versions -------------------------------------------------

    def test_the_two_compiled_trees_are_not_the_same_tree(self):
        # Without this, pointing both compiles at one directory would pass every other test here.
        self.assertIn("phase5_registry", self.current_header)
        self.assertNotIn(
            "phase5_registry", self.baseline_header,
            "the preserved pre-change header already carries the facility pointer, so it is not the "
            "pre-change header and the differential is not a differential",
        )
        self.assertNotEqual(
            ROLLOUT_SOURCE.read_bytes(), BASELINE_SOURCE.read_bytes(),
            "the tree under test and the preserved baseline are the same Phase5Rollout.cpp",
        )

    def test_the_arbiters_own_state_only_gained_the_declared_fields(self):
        # The plan's form of the claim was that the state the arbiter carries is byte-identical across
        # the change. The rework round adds one field to it, and the claim is therefore stated the way
        # it is actually true: every field the baseline carries is still carried, in the same order,
        # spelled and initialised the same way, and the only additions are the ones declared below by
        # name. Appended rather than identical, for the same reason the verdict's declared fields are:
        # a reader of the struct keeps reading what it read before.
        #
        # Extracted by the field that makes the arbiter's own State recognisable, because the facility
        # defines a `State` of its own in the tree under test.
        def arbiter_state(source):
            blocks = re.findall(r"^\tstruct State \{\n(?P<body>.*?)^\t\};$", source,
                                re.MULTILINE | re.DOTALL)
            matching = [block for block in blocks if "latched_vision" in block]
            self.assertEqual(len(matching), 1, "the arbiter's State was not found exactly once")
            return re.sub(r"//[^\n]*", "", matching[0])

        baseline_fields = _declared_fields(arbiter_state(self.baseline_header))
        current_fields = _declared_fields(arbiter_state(self.current_header))

        self.assertGreater(len(baseline_fields), 0, "no State fields were parsed from the baseline")
        self.assertEqual(
            current_fields[:len(baseline_fields)], baseline_fields,
            "the change reordered, altered or removed a field of the state the arbiter carries; the "
            "added fields must be appended so that every existing reader of the struct keeps reading "
            "what it read before",
        )

        added = current_fields[len(baseline_fields):]
        named = {_field_name(field) for field in added}
        self.assertEqual(
            named, set(DECLARED_NEW_STATE_FIELDS),
            "the arbiter's State gained fields other than the ones the rework rounds declare",
        )

    def test_the_verdict_only_gained_the_declared_fields(self):
        baseline_fields = _declared_fields(_struct_block(self.baseline_header, "Verdict"))
        current_fields = _declared_fields(_struct_block(self.current_header, "Verdict"))

        self.assertGreater(len(baseline_fields), 0, "no Verdict fields were parsed from the baseline")
        self.assertEqual(
            current_fields[:len(baseline_fields)], baseline_fields,
            "the change reordered or altered the existing Verdict fields; the added fields must be "
            "appended so that every Phase 3 reader of this struct keeps reading what it read before",
        )

        added = current_fields[len(baseline_fields):]
        named = {_field_name(field) for field in added}
        self.assertEqual(
            named, set(DECLARED_NEW_VERDICT_FIELDS),
            "the Verdict gained fields other than the seven the plan declares",
        )

    def test_the_inputs_gained_only_the_declared_fields(self):
        # Not "the additions are appended": `speed_sample_us` belongs with the speed it stamps, and
        # putting it there -- beside `speed_valid` and `ground_speed_m_s` -- is the difference between
        # a reader seeing the three fields that together decide whether a stop is evidence and a
        # reader seeing two fields and a stamp forty lines away. So the comparison is over what the
        # declarations say, not over where in the list they sit: remove the declared additions and
        # what is left has to be the pre-change list, in the pre-change order, wording for wording.
        baseline_fields = _declared_fields(_struct_block(self.baseline_header, "Inputs"))
        current_fields = _declared_fields(_struct_block(self.current_header, "Inputs"))

        self.assertGreaterEqual(
            len(baseline_fields), MINIMUM_INPUT_FIELDS,
            "too few of the pre-change Inputs fields were read for this comparison to mean anything",
        )

        declared = list(DECLARED_NEW_INPUT_FIELDS)
        for addition in declared:
            self.assertIn(
                addition, current_fields,
                "the declared addition %r is not in Inputs; the declaration no longer describes the "
                "tree" % addition,
            )
            self.assertNotIn(
                addition, baseline_fields,
                "the pre-change Inputs already carries %r, so it is not the pre-change header" % addition,
            )

        self.assertEqual(
            [field for field in current_fields if field not in declared], baseline_fields,
            "the pre-change Inputs fields are not intact and in order in the tree under test: this "
            "change may add a field but must not drop, reword or reorder one",
        )

        # And the reason an insertion in the middle is safe at all: every construction of `Inputs` in
        # the tree is value-initialised and then assigned by name, so no caller's argument order
        # depends on the declaration order. Asserted rather than asserted-in-a-comment, because it is
        # the whole justification for not appending.
        positional, empty = scan_inputs_constructions()
        self.assertEqual(
            positional, [],
            "Inputs is being brace-initialised with values in these places, which would bind them by "
            "declaration order and make any insertion a silent reordering of someone's inputs: %r"
            % (positional,),
        )
        self.assertGreaterEqual(
            empty, MINIMUM_INPUTS_CONSTRUCTIONS,
            "only %d value-initialised Inputs constructions were found, which is too few for the "
            "scan to be reading the tree that constructs them" % empty,
        )

    # --- the thresholds came from the configuration -----------------------------------------------

    def test_the_battery_ran_under_the_configured_thresholds(self):
        values = {}
        for line in self.current.splitlines():
            match = VALUE_LINE.match(line.strip())
            if match:
                values[match.group("name")] = match.group("value")

        expected = {}
        for name, kind in (
            ("kStopSpeedM_s", "float"),
            ("kHeadingLimit_rad", "float"),
        ):
            literal = re.search(r"static constexpr float %s = (\S+);" % name, self.current_header)
            self.assertIsNotNone(literal, "%s is not declared in the header" % name)
            expected[name] = _cpp_float(literal.group(1))

        for name in (
            "kDefaultStopDwellUs",
            "kMaxStopDwellUs",
            "kMaxNeutralFrames",
            "kMaxNeutralWindowUs",
            "kResetAcksNeeded",
            "kRunwayControlFreshnessUs",
            "kStatusProtocolVersion",
            "kStatusMaxAgeUs",
        ):
            literal = re.search(
                r"static constexpr (?:float|uint8_t|uint16_t|uint32_t|uint64_t) %s = (\S+);" % name,
                self.current_header,
            )
            self.assertIsNotNone(literal, "%s is not declared in the header" % name)
            expected[name] = str(int(literal.group(1).replace("'", ""), 0))

        self.assertEqual(values, expected)

    def test_the_clamped_bounds_agree_with_the_configured_limits(self):
        dwell_default = None
        dwell_max = None
        speed_max = None
        for line in self.current.splitlines():
            match = VALUE_LINE.match(line.strip())
            if match and match.group("name") == "kDefaultStopDwellUs":
                dwell_default = int(match.group("value"))
            if match and match.group("name") == "kMaxStopDwellUs":
                dwell_max = int(match.group("value"))
            if match and match.group("name") == "kStopSpeedM_s":
                speed_max = match.group("value")

        saw_loose_dwell = False
        saw_loose_speed = False
        for line in self.current.splitlines():
            match = CLAMP_LINE.match(line.strip())
            if not match:
                continue
            if match.group("kind") == "dwell":
                requested = int(match.group("requested"))
                bound = int(match.group("bound"))
                self.assertTrue(dwell_default <= bound <= dwell_max)
                if requested < dwell_default:
                    saw_loose_dwell = True
            elif match.group("kind") == "speed":
                bound = match.group("bound")
                self.assertNotIn(bound, ("NAN", "INF", "-INF"))
                self.assertLessEqual(float(bound), float(speed_max))
                if _cpp_float(match.group("requested")) != bound:
                    saw_loose_speed = True

        self.assertTrue(saw_loose_dwell, "no clamping case was exercised for the stop dwell")
        self.assertTrue(saw_loose_speed, "no clamping case was exercised for the stop speed")

    # --- determinism, then the differential itself -------------------------------------------------

    def test_the_battery_is_deterministic_within_each_build(self):
        for tag, output in self.outputs.items():
            runs = split_runs(output)
            self.assertEqual(
                set(runs), {"1", "2"},
                "the %s build did not emit both of its in-process runs" % tag,
            )
            self.assertEqual(
                "\n".join(runs["1"]), "\n".join(runs["2"]),
                "the %s build's two runs of the same battery disagree, so a cross-build match "
                "would not mean anything" % tag,
            )

    def test_the_battery_is_not_vacuous(self):
        self.assertGreaterEqual(len(self.cycles), MINIMUM_CYCLES, "the battery stopped early")

        reasons = {cycle["reason_token"] for cycle in self.cycles}
        self.assertEqual(
            set(REQUIRED_REASON_TOKENS) - reasons, set(),
            "the battery never reached some of the Phase 3 outcomes it exists to compare",
        )

        owners = {cycle["owner"] for cycle in self.cycles}
        self.assertEqual(set(REQUIRED_OWNER_TOKENS) - owners, set())

        for label, key in REQUIRED_OBSERVATIONS.items():
            self.assertTrue(
                any(cycle[key] == "1" for cycle in self.cycles),
                "the battery never observed %s, so the traces agree about a case that never ran"
                % label,
            )

        scenes = {cycle["scene"] for cycle in self.cycles}
        self.assertGreaterEqual(len(scenes), MINIMUM_SCENES)

    def test_every_scene_produced_a_trace(self):
        declared = re.findall(r"^SCENE (\S+) run=1$", self.current, re.MULTILINE)
        traced = {cycle["scene"] for cycle in self.cycles}
        self.assertEqual(set(declared), traced)

    def test_the_change_makes_no_difference_without_the_facility_attached(self):
        # The whole claim, and the only test here that could fail on a real defect rather than on a
        # missing guard: with `phase5_registry` null, the two builds make byte-identical decisions on
        # every cycle of every scenario, in the same order, under the same thresholds.
        if self.current == self.baseline:
            return

        current_lines = self.current.splitlines()
        baseline_lines = self.baseline.splitlines()
        self.assertEqual(
            len(current_lines), len(baseline_lines),
            "the two builds emitted different numbers of trace lines",
        )

        for index, (current_line, baseline_line) in enumerate(zip(current_lines, baseline_lines)):
            if current_line != baseline_line:
                context = baseline_lines[max(0, index - 2):index + 3]
                self.fail(
                    "line %d of the trace differs between the pre-change arbiter and the tree under "
                    "test with no Phase 5 facility attached:\n  baseline: %s\n  current:  %s\n"
                    "  context:\n%s"
                    % (index + 1, baseline_line, current_line,
                       "\n".join("    " + line for line in context))
                )

    def test_the_sources_under_test_are_the_ones_that_were_compiled(self):
        # The differential is only a differential if the second compile read the live tree. A stale
        # copy anywhere under the compile's include or source arguments would make this pass against
        # source that no longer exists.
        self.assertIn("phase5WheelConsumerRegistry", ROLLOUT_HEADER.read_text(encoding="utf-8"))
        self.assertIn("phase5WheelConsumerRegistry", ROLLOUT_SOURCE.read_text(encoding="utf-8"))
        self.assertNotIn("phase5WheelConsumerRegistry", BASELINE_SOURCE.read_text(encoding="utf-8"))


class Phase5Phase3WheelDifferentialTest(unittest.TestCase):
    """`WheelController` executed, pre-change and post-change, over the Phase 3 wheel branches."""

    @classmethod
    def setUpClass(cls):
        cls.outputs = build_and_run_wheel()
        cls.current = cls.outputs["current"]
        cls.baseline = cls.outputs["baseline"]
        cls.sensitivity = cls.outputs["sensitivity"]
        cls.current_header = WHEEL_HEADER.read_text(encoding="utf-8")
        cls.baseline_header = BASELINE_WHEEL_HEADER.read_text(encoding="utf-8")

    # --- the harness, and the fact that the two builds are two versions ---------------------------

    def test_the_harness_includes_nothing_but_the_controller_and_the_standard_headers(self):
        includes = set(re.findall(r'^#include\s+(\S+)', WHEEL_HARNESS_SOURCE.read_text(encoding="utf-8"),
                                  re.MULTILINE))
        self.assertTrue(includes, "the wheel harness declares no includes at all")
        self.assertIn('"fw_wheel_controller.h"', includes)
        self.assertEqual(
            includes - WHEEL_PERMITTED_INCLUDES, set(),
            "the wheel harness must stay host-compilable; it is an execution differential and an "
            "include from the firmware takes it out of reach",
        )

    def test_both_builds_ran_the_same_battery_to_completion(self):
        for tag, output in self.outputs.items():
            self.assertIn("HARNESS phase5_phase3_wheel_differential 1", output)
            self.assertIn("DONE", output, "the %s build did not run to completion" % tag)

    def test_the_two_compiled_controllers_are_not_the_same_controller(self):
        # The one difference the plan declares on this file, and the reason a differential is needed
        # at all: the tree under test adds the clear. Asserting the presence alone would pass on a
        # build that compiled one directory twice, so the absence on the other side is asserted too.
        self.assertIn("clear_phase5_owned_state", self.current_header)
        self.assertNotIn(
            "clear_phase5_owned_state", self.baseline_header,
            "the preserved pre-change header already carries the Phase 5 clear, so it is not the "
            "pre-change header and this is not a differential",
        )

    def test_the_three_state_declarations_are_byte_identical_to_the_pre_change_ones(self):
        # The plan's declaration revert, stated as the thing it is rather than as a property of a
        # rendering of it: the three members are the *same declarations* as before the change, with no
        # initialiser on either side, so a controller the aircraft default-initialises is exactly as
        # undefined in the tree under test as it was before. Read out of both headers and compared
        # verbatim, in order, so neither a re-added `{0.f}` nor a baseline edited to match one passes.
        def declarations(header):
            found = []
            for line in header.splitlines():
                candidate = line.strip()
                if candidate in WHEEL_STATE_DECLARATIONS and candidate not in found:
                    found.append(candidate)
            return found

        self.assertEqual(
            declarations(self.current_header), list(WHEEL_STATE_DECLARATIONS),
            "the three state declarations in the tree under test are not the pre-change declarations; "
            "each must carry no initialiser",
        )
        self.assertEqual(
            declarations(self.current_header), declarations(self.baseline_header),
            "the three state declarations differ between the trees, so the declaration revert is not "
            "in force and the equality below is not the equality the plan asked for",
        )

    def test_the_implementation_of_the_controller_is_unchanged(self):
        # The strongest statement available about this file, and the one that makes the equality below
        # unsurprising: the change to the wheel controller is a change to its declared starting state
        # and a new method, not to anything Phase 3 executes.
        self.assertEqual(
            WHEEL_SOURCE.read_bytes(), BASELINE_WHEEL_SOURCE.read_bytes(),
            "the wheel controller's implementation differs between the two trees; the differential "
            "above is then a comparison of two different Phase 3 algorithms",
        )

    # --- the battery is non-vacuous ---------------------------------------------------------------

    def test_the_battery_is_not_vacuous(self):
        values = wheel_values(self.current)
        self.assertGreaterEqual(
            len(values), WHEEL_REQUIRED_STEPS,
            "the wheel battery emitted too few values to have driven the branches",
        )
        sequences = {sequence for sequence, _, _, _ in values}
        self.assertEqual(
            set(WHEEL_REQUIRED_SEQUENCES) - sequences, set(),
            "the wheel battery never ran some of its sequences",
        )

        # Every value the wheel block publishes, on every branch, is in the trace: the cached setpoint,
        # the pre-clamp wheel output and the published setpoint are printed for each cycle of each
        # sequence, so a branch that silently stopped publishing would show up as a missing name.
        names = {name for _, _, name, _ in values}
        self.assertIn("published", names)
        self.assertIn("wheel_u", names)
        self.assertIn("cached_setpoint", names)
        self.assertIn("attitude_return", names)
        self.assertIn("bodyrate_return", names)

        # The virgin-controller sequence, which is the one whose answers are statements about starting
        # state rather than about computation.
        virgin = wheel_values(self.current, sequences=("E",))
        self.assertEqual(len(virgin), 3)
        self.assertEqual(
            {name for _, _, name, _ in virgin},
            {"attitude_return", "bodyrate_return", "first_finite"},
        )

    # --- the differential --------------------------------------------------------------------------

    def test_the_phase3_battery_traces_byte_identically_across_the_change(self):
        # The claim, over every sequence that drives the Phase 3 branches: given the same starting
        # state, the two controllers publish the same bits on every cycle. The residue steps are
        # excluded here and measured on their own below, because they are the one comparison that is
        # supposed to differ.
        battery = [values for values in wheel_values(self.current)
                   if values[0] in WHEEL_REQUIRED_SEQUENCES]
        self.assertTrue(battery, "no battery sequences were named to compare")
        self.assertEqual(
            [values for values in wheel_values(self.baseline)
             if values[0] in WHEEL_REQUIRED_SEQUENCES],
            battery,
            "the Phase 3 wheel battery differs between the pre-change controller and the one under "
            "test; the change was supposed to alter this file's declared starting state only",
        )

    def test_the_never_run_read_is_exposed_rather_than_masked(self):
        # The read the definition of the previous claim rests on, measured instead of asserted away.
        # A controller constructed on bytes nobody wrote is asked for a wheel command before anything
        # has prepared it; two runs over two fill patterns must answer differently, and it is the
        # answers that read state -- not the ones that compute it -- that have to move.
        #
        # This replaces an earlier proposition that a never-run controller "answers neutral in the tree
        # under test". It does not: with the plan's declaration revert there is nothing in either tree
        # that gives these three fields a starting value, so the honest claim is the exposure, and the
        # instruction reads are named separately from the computed one so that a tree which somehow
        # *did* zero them could not pass by making all three agree across patterns.
        steps = {}
        for tag, output in (("current", self.current), ("baseline", self.baseline)):
            for pattern in WHEEL_RESIDUE_PATTERNS:
                values = untagged(wheel_values(output, sequences=(pattern,)))
                self.assertEqual(
                    len(values), 3,
                    "the %s build's %s step did not emit its three values" % (tag, pattern),
                )
                steps[(tag, pattern)] = values

        for tag in ("current", "baseline"):
            state_reads = [entry for entry in steps[(tag, "R0")] if entry[1] != "first_finite"]
            self.assertTrue(state_reads, "the %s build emitted no state-returning read" % tag)
            self.assertNotEqual(
                steps[(tag, "R0")], steps[(tag, "R1")],
                "the %s build answered identically over zeroed and non-zero storage, so this step is "
                "not measuring the read it claims to measure -- and a never-run controller's answers "
                "would then be a property of the class rather than of the storage it landed in" % tag,
            )

        # And the exposure is the same exposure on both sides: this is not a difference the change
        # makes, it is the difference the change does *not* make, which is the whole point of the
        # declaration revert.
        self.assertEqual(
            steps[("current", "R0")], steps[("baseline", "R0")],
            "the two trees disagree about a never-run controller over zeroed storage",
        )

    def test_the_equality_is_between_defined_states_and_is_sensitive(self):
        # The differential proper, run from a state the *code* wrote. The harness prepares the
        # controller with the production methods -- `reset_integrator()`, a finite `control_attitude()`,
        # then the first `control_bodyrate()` at or below the integration gate -- before it runs the
        # battery, so the two traces below compare defined states rather than two guesses about the
        # storage. Finite input alone would not do it: `control_attitude()` leaves the last output
        # alone and `control_bodyrate()` leaves the setpoint alone, which is why the order is pinned.
        #
        # Without the sensitivity half, this could be a comparison of two programs that agreed by
        # accident -- or of one program compiled twice. A third build of the *pre-change* controller
        # with one constant in that arithmetic changed must trace differently, which is what makes the
        # equality a statement about the source the compiler read.
        steps = {}
        for tag, output in (("current", self.current), ("baseline", self.baseline),
                            ("sensitivity", self.sensitivity)):
            for pattern in WHEEL_PREPARED_PATTERNS:
                values = untagged(wheel_values(output, sequences=(pattern,)))
                self.assertGreaterEqual(
                    len(values), WHEEL_PREPARED_MINIMUM_VALUES,
                    "the %s build's %s step emitted %d values, too few for the prepared battery to "
                    "have driven the branches" % (tag, pattern, len(values)),
                )
                steps[(tag, pattern)] = values

        self.assertEqual(
            steps[("current", "P0")], steps[("current", "P1")],
            "the prepared battery traced differently over non-zero storage, so the preparation did "
            "not define all three state fields",
        )
        self.assertEqual(
            steps[("current", "P0")], steps[("baseline", "P0")],
            "the two controllers disagree on the prepared battery, so Phase 3's cycle-by-cycle "
            "behaviour is not the same in both trees",
        )
        self.assertNotEqual(
            steps[("sensitivity", "P0")], steps[("current", "P0")],
            "a build of the pre-change controller with one arithmetic constant changed traced "
            "identically to the tree under test, so this differential would not have noticed a change "
            "in the code it claims to compare",
        )


# --- the whole production tree, executed ---------------------------------------------------------
#
# The production files the change touches, as paths relative to `PX4-Autopilot`. The second build is
# compiled from the copy of each preserved at step 1; the third swaps one file the change leaves
# alone, to measure that the swap is what the compiler read.
BASELINE_TREE_ROOT = (
    REPO_ROOT / "outputs" / "phase5_g005_implementation" / "baseline" / "PX4-Autopilot"
)
PRE_CHANGE_SOURCES = (
    "src/modules/fw_att_control/FixedwingAttitudeControl.cpp",
    "src/modules/fw_att_control/FixedwingAttitudeControl.hpp",
    "src/modules/fw_att_control/fw_wheel_controller.cpp",
    "src/modules/fw_att_control/fw_wheel_controller.h",
    "src/modules/fw_mode_manager/FixedWingModeManager.cpp",
    "src/modules/fw_mode_manager/FixedWingModeManager.hpp",
    "src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp",
    "src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.h",
)

# The two module directories staged whole rather than file by file. `source_overrides` puts each
# replacement's own directory first on the include path, so a replacement whose siblings are missing
# turns a quoted include into a compile error -- `fatal error: fw_pitch_controller.h: No such file or
# directory` is how the first attempt at this build failed, and copying the directories is the fix.
PRE_CHANGE_MODULE_DIRS = (
    "src/modules/fw_att_control",
    "src/modules/fw_mode_manager",
)

# Of the eight files above, the one the change reads but does not rewrite. The Phase 5 reset the
# change added to the wheel controller is declared in the header -- the members it clears live there,
# and so does the method that clears them -- and the translation unit that implements the controller
# is untouched. Staging it back is therefore a no-op, and naming it here is what keeps that a
# recorded fact rather than a silent tolerance: a second file arriving in this set would mean the
# override had stopped covering something the change writes, which is the failure this is for.
PRE_CHANGE_UNTOUCHED_SOURCES = (
    "src/modules/fw_att_control/fw_wheel_controller.cpp",
)

# The sensitivity probe. A file this change does not touch, and one substitution in it: the answer
# `LandingGeometry::reasonToken` gives for the no-refusal case, which the driver prints into the
# detail of hundreds of its checks. A build that read the staged tree cannot miss it.
SENSITIVITY_SOURCE = "src/modules/fw_mode_manager/runway_takeoff/LandingGeometry.cpp"
SENSITIVITY_OLD = 'case REASON_NONE:\n\t\treturn "none";'
SENSITIVITY_NEW = 'case REASON_NONE:\n\t\treturn "none (sensitivity probe)";'
SENSITIVITY_MARK = "none (sensitivity probe)"

# The floor on the driver's own check count, and the scenario families the battery has to have
# reached. The driver runs just under seventeen hundred checks across the navigator, plan, overlay,
# evidence, adapter, rollout, fault and manager scenarios; the floor is well below that but far above
# a build that stopped after the first scenario group.
#
# `adapter_`, `heading_` and `frame_` are named because they are the paths the review named: the
# `SemanticAdapter` that turns the wire message into the attitude controller's input, the heading
# judgement that decides whether vision may steer, and the frame identity F1 binds the control frame
# to. A byte-identical trace over a battery that never entered them would prove nothing about them.
DRIVER_MINIMUM_CHECKS = 1600
DRIVER_REQUIRED_CHECK_FAMILIES = ("accept_", "adapter_", "fault_", "frame_", "heading_", "manager_",
                                  "refuse_", "rollout_")

# The one place the two traces are allowed to disagree, named check by check.
#
# The release boundary is where a Phase 5 landing session stops holding the aircraft on the ground and
# lets native takeoff start. This change put a Commander handshake in front of it: the boundary now
# asks, and waits for the answer, before it initialises the takeoff. The pre-change tree has no such
# step and cannot be made to have one -- a pre-change build cannot hand-shake -- so on the cycles the
# driver spends at that boundary the two trees genuinely do different things, and a trace comparison
# that insisted otherwise would be asserting that the feature had not been written.
#
# So the disagreement is declared rather than tolerated, and declared exactly: the names below are the
# complete set of checks that may differ, the test requires that set to be the whole of what differs
# and that every one of them pass in the tree under test, and everything else in a seventeen-hundred
# check trace is still compared byte for byte. A line that starts differing elsewhere fails, and a
# name here that stops differing also fails -- an entry outliving its divergence would be a hole in
# the comparison that no longer has a reason to be there.
#
# These are the release-boundary checks of `scenario_manager_ground_release`. The neighbouring
# `manager_release_` checks -- the session opening, the refused verdict, the foreign mission -- are
# deliberately absent: both trees decide those the same way, and they stay in the byte comparison.
#
# Each of the nine asserts the boundary is asking, or is holding while it waits, or takes the release
# only after an answer. A pre-change build has no handshake and releases on its first cycle, so it
# satisfies none of them: the set of checks whose verdict differs and the set that fail in the
# pre-change build are the same nine. The tree under test has to pass every one.
DECLARED_HANDSHAKE_HELD_CHECKS = (
    "manager_release_matching_verdict_asks_commander",
    "manager_release_request_names_this_flight",
    "manager_release_unanswered_request_holds_neutral",
    "manager_release_unanswered_request_repeats_transaction",
    "manager_release_commander_answers",
    "manager_release_matching_verdict_releases",
    "manager_release_stale_verdict_holds_neutral",
    "manager_release_stale_verdict_alarms_pending",
    "manager_release_foreign_identity_releases_again",
)

# The second declared divergence, added by the rework round, and declared separately because it has a
# different cause. The finding was that a mission which completes normally must not end Phase 5's
# protection: Commander commands `AUTO_LOITER` on the mission's own ending, so the pre-change chain
# test -- the takeoff state or the mission state, and nothing else -- closes the session at the end of
# every nominal flight, immediately before the landing rollout the session exists to supervise.
#
# The pre-change tree therefore fails these five, and it is not a handshake absence that explains
# them: it is the missing mission-completion clause. Naming them in their own tuple keeps that
# readable -- a reader asking "which divergences are about the handshake?" gets the nine above and
# nothing else -- and both sets are subject to the same discipline: the complete set of check names
# allowed to differ, each required to fail pre-change and pass in the tree under test, and an entry
# that stops diverging fails the comparison rather than becoming a permanent hole.
#
# The fourth is the race the finding opened on: a completion read on the cycle the transition
# arrives, which the pre-change chain test cannot satisfy at all -- `AUTO_LOITER` is not in its chain,
# so the session is closed on that cycle (`exited=1`, `reason=5` on the failing line above). It has
# the same cause as the other three and is declared here rather than in a tuple of its own.
#
# The fifth is the same nominal ending read on the clock the module actually has, and it is the case
# the rework round that fixed the loiter stamp's *source* added: the estimator's sample is published
# before the navigator's completion inside one iteration, so a loiter entry stamped from that sample
# is ordered before the completion that commanded it, and the ending is judged an exit. It fails
# pre-change for the same reason as the other four, and it is the only check in the scenario that
# reddens if the stamp goes back to the cycle's sample.
DECLARED_MISSION_COMPLETION_DIVERGENCE = (
    "manager_mission_completion_keeps_the_session",
    "manager_mission_completion_records_no_exit_reason",
    "manager_mission_completion_survives_the_landing_transition",
    "manager_mission_a_completion_read_on_the_transition_cycle_is_still_this_missions",
    "manager_mission_a_completion_older_than_the_cycle_sample_is_still_this_missions",
)

# What the trace comparison permits, and what the pre-change build is required to fail: the union of
# the two causes. The count assertion in `test_the_two_builds_ran_the_same_driver_over_the_same_battery`
# is the sum of the two lengths rather than the length of this tuple, so a name that arrived here
# without one of the two stated causes cannot pass as declared.
DECLARED_HANDSHAKE_DIVERGENCE = (DECLARED_HANDSHAKE_HELD_CHECKS
                                 + DECLARED_MISSION_COMPLETION_DIVERGENCE)


def _driver():
    """The module that builds the navigator-landing-binding driver, imported for that one function."""
    if str(TEST_DIR) not in sys.path:
        sys.path.insert(0, str(TEST_DIR))
    import phase5_navigator_landing_binding_test as binding
    return binding


def _sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def stage_pre_change_tree(destination):
    """A complete pre-change module tree, and the override map that points the build at it.

    Returns the override map and, for each staged file, the digests of the staged file, the copy
    preserved at step 1 and the file it replaced -- taken here, while the staging is happening,
    because the tree is gone by the time the build returns.
    """
    overrides = {}
    digests = {}

    for relative in PRE_CHANGE_MODULE_DIRS:
        target = destination / relative
        if target.exists():
            shutil.rmtree(target)
        shutil.copytree(PX4_DIR / relative, target)

    for relative in PRE_CHANGE_SOURCES:
        live = PX4_DIR / relative
        preserved = BASELINE_TREE_ROOT / relative
        staged = destination / relative

        if not preserved.is_file():
            raise AssertionError(
                "the pre-change copy of %s is missing at %s; without it the second build is not a "
                "pre-change build" % (relative, preserved)
            )

        shutil.copyfile(preserved, staged)
        overrides[str(live)] = staged
        digests[relative] = {
            "staged": _sha256(staged),
            "preserved": _sha256(preserved),
            "live": _sha256(live),
        }

    return overrides, digests


def build_and_run_full_tree(timeout_seconds=2400):
    """Compile and run the production driver three times and return the three traces.

    Once against the tree under test, once against the staged pre-change tree, and once against the
    same staged tree with one file the change does not touch probed -- all three by the same function,
    so no two of them can be built by commands that differ in anything but which sources they read.
    """
    binding = _driver()

    with tempfile.TemporaryDirectory(prefix="phase5_phase3_full_tree_") as work_dir:
        stage = Path(work_dir)
        overrides, digests = stage_pre_change_tree(stage)

        probed_source = PX4_DIR / SENSITIVITY_SOURCE
        probed_text = probed_source.read_text(encoding="utf-8")
        if probed_text.count(SENSITIVITY_OLD) != 1:
            raise AssertionError(
                "the sensitivity probe site is not unique in %s (%d matches); a probe that rewrote "
                "more than one site would not be one substitution"
                % (SENSITIVITY_SOURCE, probed_text.count(SENSITIVITY_OLD))
            )

        probed = stage / "sensitivity_probe.cpp"
        probed.write_text(probed_text.replace(SENSITIVITY_OLD, SENSITIVITY_NEW), encoding="utf-8")

        probed_overrides = dict(overrides)
        probed_overrides[str(probed_source)] = probed

        traces = {}
        for tag, source_overrides in (("current", None), ("baseline", overrides),
                                      ("sensitivity", probed_overrides)):
            result = binding.build_and_run_harness(
                timeout_seconds=timeout_seconds, source_overrides=source_overrides
            )
            traces[tag] = result.stdout.decode("utf-8", "replace")

    return {"traces": traces, "staged": digests}


class Phase5Phase3FullTreeDifferentialTest(unittest.TestCase):
    """The whole host-buildable production tree, executed pre-change and post-change.

    The differential the plan's acceptance asks for, and the reason it is not the wheel harness
    again: `FixedWingModeManager.cpp` and `FixedwingAttitudeControl.cpp` are the two files a tape
    can only read, and this suite runs them. The driver is the navigator-landing-binding harness,
    which links the real mode manager, navigator, landing plan, mission overlay, evidence admission,
    landing fault machine and semantic-adapter scenarios, executes them over a fixed battery, and
    prints a line per check -- so a byte-identical trace across the two source sets is a statement
    about what the production code did, not about what it says.
    """

    @classmethod
    def setUpClass(cls):
        cls.result = build_and_run_full_tree()
        cls.outputs = cls.result["traces"]
        cls.current = cls.outputs["current"]
        cls.baseline = cls.outputs["baseline"]
        cls.sensitivity = cls.outputs["sensitivity"]
        cls.staged = cls.result["staged"]

        cls.summaries = {}
        cls.checks = {}
        cls.verdicts = {}
        for tag, output in cls.outputs.items():
            names = []
            verdicts = {}
            for line in output.splitlines():
                match = CHECK_LINE.match(line.strip())
                if match:
                    names.append(match.group("name"))
                    verdicts[match.group("name")] = match.group("verdict") == "PASS"
                    continue
                match = SUMMARY_LINE.match(line.strip())
                if match:
                    cls.summaries[tag] = (int(match.group("checks")), int(match.group("failures")))
            cls.checks[tag] = names
            cls.verdicts[tag] = verdicts

    # --- the staged tree is the preserved pre-change tree ------------------------------------------

    def test_the_staged_tree_is_the_preserved_pre_change_tree(self):
        # Read at the moment the build was launched, not after: a differential whose second compile
        # silently read the tree under test would pass on every other test here.
        self.assertEqual(
            set(self.staged), set(PRE_CHANGE_SOURCES),
            "the staged override set is not the production file set the change touches",
        )

        for relative, digests in sorted(self.staged.items()):
            with self.subTest(source=relative):
                self.assertEqual(
                    digests["staged"], digests["preserved"],
                    "%s was staged from something other than the copy preserved at step 1, so the "
                    "second build is not a pre-change build" % relative,
                )

        # Which of the eight the change actually wrote. A file whose live copy still equals its
        # preserved copy is one the change left alone; staging it changes nothing, so it is neither
        # evidence for nor against the differential -- but it does have to be the file named above,
        # and every other file does have to have been rewritten, or the override set is wrong.
        untouched = sorted(
            relative for relative, digests in self.staged.items()
            if digests["staged"] == digests["live"]
        )
        written = sorted(
            relative for relative, digests in self.staged.items()
            if digests["staged"] != digests["live"]
        )
        self.assertEqual(
            untouched, sorted(PRE_CHANGE_UNTOUCHED_SOURCES),
            "the set of staged files the tree under test still matches is not the declared one, so "
            "the override either stopped covering a file the change writes or started covering one "
            "it does not",
        )
        self.assertEqual(
            written, sorted(set(PRE_CHANGE_SOURCES) - set(PRE_CHANGE_UNTOUCHED_SOURCES)),
            "the files the change rewrote are not the staged files minus the untouched one",
        )

    def test_the_arbiter_is_staged_too_and_the_facility_is_absent_from_it(self):
        # The facility the change added is the thing the driver would otherwise be compiling. Its
        # absence from the staged header is the one content difference between the two compiles that
        # a reader can see without a binary.
        self.assertIn("phase5WheelConsumerRegistry", ROLLOUT_HEADER.read_text(encoding="utf-8"))
        self.assertNotIn(
            "phase5WheelConsumerRegistry", BASELINE_HEADER.read_text(encoding="utf-8"),
            "the preserved arbiter header still carries the facility, so it is not the pre-change "
            "one and the staged tree is not a pre-change tree",
        )

    # --- both builds ran the same driver over the same battery -------------------------------------

    def test_the_two_builds_ran_the_same_driver_over_the_same_battery(self):
        for tag in ("current", "baseline"):
            self.assertIn(
                "HARNESS phase5_navigator_landing_binding", self.outputs[tag],
                "the %s build did not run the navigator-landing-binding driver" % tag,
            )
            self.assertIn(
                "SUMMARY checks=", self.outputs[tag],
                "the %s build did not reach its summary line, so it stopped early" % tag,
            )

        checks, failures = self.summaries["current"]
        baseline_checks, baseline_failures = self.summaries["baseline"]

        self.assertEqual(
            checks, baseline_checks,
            "the two builds did not run the same number of checks, so one of them stopped early or "
            "the battery is not the same battery",
        )
        self.assertGreaterEqual(
            checks, DRIVER_MINIMUM_CHECKS,
            "the driver ran too few checks for the trace to be the battery it claims to be",
        )
        self.assertEqual(
            failures, 0,
            "the driver under test reported failures, so the trace below is a trace of a failing "
            "battery",
        )
        # The pre-change build is expected to fail, and to fail exactly where it cannot do what the
        # tree under test does -- nowhere else. Two causes are declared, and the count is asserted
        # against the sum of the two rather than against a single tuple, so neither can quietly absorb
        # the other's checks. A number here that is not the declared one means the divergence has
        # spread beyond the two behaviours whose absence explains it.
        declared = DECLARED_HANDSHAKE_HELD_CHECKS + DECLARED_MISSION_COMPLETION_DIVERGENCE
        self.assertEqual(
            baseline_failures, len(declared),
            "the pre-change build failed %d checks; %d are declared: %d a build with no handshake "
            "cannot satisfy, and %d it cannot satisfy because the mission-completion clause is "
            "missing" % (baseline_failures, len(declared), len(DECLARED_HANDSHAKE_HELD_CHECKS),
                         len(DECLARED_MISSION_COMPLETION_DIVERGENCE)),
        )
        for name in declared:
            with self.subTest(check=name):
                self.assertFalse(
                    self.verdicts["baseline"][name],
                    "the pre-change build passes %s, so it is not the build this divergence was "
                    "declared for" % name,
                )
                self.assertTrue(
                    self.verdicts["current"][name],
                    "the tree under test does not pass %s, so the behaviour the divergence below "
                    "declares is not there to be declared" % name,
                )

    def test_the_battery_reached_the_paths_this_change_touches(self):
        # Identical traces of a battery that never entered the mode manager, the adapter or the
        # rollout would prove nothing. Each family below is a scenario group the driver runs against
        # one of those, and each has to have produced checks.
        names = self.checks["current"]
        self.assertTrue(names, "the driver printed no checks at all")
        for family in DRIVER_REQUIRED_CHECK_FAMILIES:
            with self.subTest(family=family):
                self.assertTrue(
                    any(name.startswith(family) for name in names),
                    "the battery never reached the %s scenarios, so the traces agree about a path "
                    "that never ran" % family,
                )

    # --- the differential --------------------------------------------------------------------------

    def test_the_whole_production_tree_traces_byte_identically_across_the_change(self):
        # The claim, and the only test here that could fail on a real defect rather than on a missing
        # guard: with the same driver and the same battery, the pre-change production tree and the
        # tree under test make the same decision on every check -- except at the release boundary,
        # where this change put the handshake, and there the pre-change tree is named exactly.
        current_lines = self.current.splitlines()
        baseline_lines = self.baseline.splitlines()

        self.assertEqual(
            len(current_lines), len(baseline_lines),
            "the two builds emitted different numbers of trace lines",
        )

        diverged = []
        for index, (current_line, baseline_line) in enumerate(zip(current_lines, baseline_lines)):
            if current_line == baseline_line:
                continue

            current_check = CHECK_LINE.match(current_line.strip())
            baseline_check = CHECK_LINE.match(baseline_line.strip())
            if (current_check is not None and baseline_check is not None
                    and current_check.group("name") == baseline_check.group("name")
                    and current_check.group("name") in DECLARED_HANDSHAKE_DIVERGENCE):
                diverged.append(current_check.group("name"))
                continue

            # The summary line counts those checks, so it is compared by its count rather than by its
            # text; the failure count it carries is asserted in the battery test above.
            stripped_current = current_line.strip()
            stripped_baseline = baseline_line.strip()
            if SUMMARY_LINE.match(stripped_current) and SUMMARY_LINE.match(stripped_baseline):
                self.assertEqual(
                    SUMMARY_LINE.match(stripped_current).group("checks"),
                    SUMMARY_LINE.match(stripped_baseline).group("checks"),
                    "the two summaries disagree about the number of checks that ran",
                )
                continue

            context = baseline_lines[max(0, index - 3):index + 4]
            self.fail(
                "line %d of the trace differs between the preserved pre-change tree and the tree "
                "under test:\n  pre-change: %s\n  current   : %s\n  context:\n%s"
                % (index + 1, baseline_line, current_line,
                   "\n".join("    " + line for line in context))
            )

        # And the declaration is exactly the divergence, in both directions: no declared name went
        # quiet, and nothing outside the declaration moved.
        self.assertEqual(
            sorted(set(diverged)), sorted(DECLARED_HANDSHAKE_DIVERGENCE),
            "the set of checks whose trace line differs is not the declared set: the divergence "
            "either spread beyond the release handshake or stopped covering something it names",
        )
        self.assertEqual(
            len(diverged), len(set(diverged)),
            "a declared check diverged on more than one line: %r" % (diverged,),
        )

    # --- and the comparison is sensitive to the source it compiles ----------------------------------

    def test_the_comparison_is_sensitive_to_the_source_it_compiles(self):
        # The one way this differential could pass while proving nothing is a second build that
        # compiled the first tree, and no assertion about the files on disk can rule that out: the
        # pre-change tree is *supposed* to behave identically, so its own trace cannot be evidence
        # that it was read. A third build of the same staged tree, with one substitution in a file
        # this change does not touch, is.
        self.assertIn(
            SENSITIVITY_MARK, self.sensitivity,
            "the probe file's answer never reached the trace, so this build did not measure what "
            "the comparison is sensitive to",
        )
        self.assertNotIn(
            SENSITIVITY_MARK, self.baseline,
            "the pre-change build already carries the probe, so it is not the pre-change build",
        )
        self.assertNotEqual(
            self.sensitivity, self.baseline,
            "a build of the staged tree with one file's answer changed traced identically, so the "
            "override did not reach the compiler and the differential above measured nothing",
        )
        self.assertEqual(
            self.checks["sensitivity"], self.checks["baseline"],
            "the probe changed which checks ran, so it is a different battery rather than the same "
            "one with one answer changed",
        )

    def test_the_probe_file_is_not_one_the_change_touched(self):
        # A sensitivity probe inside the change's own files would only re-ask the question the
        # differential already asks. This one is a file the change leaves alone -- which is exactly
        # what the absence of a preserved copy of it says, since step 1 preserved only what the
        # implementation touched -- so what it measures is the build, not the change.
        self.assertNotIn(SENSITIVITY_SOURCE, PRE_CHANGE_SOURCES)
        self.assertFalse(
            (BASELINE_TREE_ROOT / SENSITIVITY_SOURCE).exists(),
            "%s was preserved at step 1, so it is a file the change touched and this probe is not "
            "the build measurement it claims to be" % SENSITIVITY_SOURCE,
        )


class Phase5Phase3RegionTest(unittest.TestCase):
    """The two Phase 3 files no host binary can link: their Phase 3 statements, compared as a tape."""

    def test_the_pre_change_copies_of_both_files_are_present(self):
        for path in (BASELINE_ATT_CONTROL_SOURCE, BASELINE_MODE_MANAGER_SOURCE):
            self.assertTrue(
                path.is_file(),
                "the pre-change copy of %s is missing; without it there is no source-level "
                "differential, only an assertion about the current tree" % path.name,
            )

    def _consumer_tape(self, path):
        return phase3_statement_sequence(
            path, PHASE3_CONSUMER_STATEMENTS,
            start_marker=CONSUMER_REGION_START, end_marker=CONSUMER_REGION_END,
        )

    def _manager_tape(self, path):
        return phase3_statement_sequence(path, PHASE3_MANAGER_STATEMENTS)

    def test_the_consumer_changed_the_wheel_block_by_insertion_only(self):
        # The reason this is a source comparison rather than an execution one: this file needs uORB,
        # `ModuleParams` and generated parameter headers to link, so no host binary can run it. The
        # requirement is a differential over the changed path, and for this file the changed path is
        # reachable only as source -- so the wheel block's Phase 3 statements are compared as an
        # ordered tape, which catches a moved or reworded statement as well as a deleted one.
        baseline = self._consumer_tape(BASELINE_ATT_CONTROL_SOURCE)
        current = self._consumer_tape(ATT_CONTROL_SOURCE)

        self.assertGreaterEqual(
            len(baseline), MINIMUM_CONSUMER_TAPE,
            "too few Phase 3 statements of the wheel block were found in the pre-change file for this "
            "comparison to mean anything: %r" % (baseline,),
        )

        deleted, replaced, inserted = tape_edits(baseline, current)
        self.assertEqual(
            deleted, [],
            "the Phase 5 work removed Phase 3 statements from the wheel block: %r" % (deleted,),
        )
        self.assertEqual(
            replaced, [],
            "the Phase 5 work rewrote Phase 3 statements in the wheel block: %r" % (replaced,),
        )
        self.assertEqual(
            inserted, [list(DECLARED_CONSUMER_INSERTIONS)],
            "the wheel block's only declared addition is the refusal arm; the tape shows a different "
            "set of insertions: %r" % (inserted,),
        )

        # And the insertion is where the arm is: immediately before the heading chain it precedes,
        # which is the one place it can be and still hold the wheel for the cycle it refuses.
        matcher_index = current.index(DECLARED_CONSUMER_INSERTIONS[0])
        self.assertEqual(
            current[matcher_index + 1], "if (PX4_ISFINITE(runway_control.wheel_steering_heading_rad)) {",
            "the refusal arm no longer sits immediately before the heading chain",
        )

    def test_the_manager_keeps_every_phase3_statement_in_the_same_order(self):
        baseline = self._manager_tape(BASELINE_MODE_MANAGER_SOURCE)
        current = self._manager_tape(MODE_MANAGER_SOURCE)

        self.assertGreaterEqual(
            len(baseline), MINIMUM_MANAGER_TAPE,
            "too few Phase 3 statements of the heading producers were found in the pre-change file: "
            "%r" % (baseline,),
        )
        self.assertEqual(
            current, baseline,
            "the Phase 3 heading producers and frame stamps are not the same tape in both trees; the "
            "Phase 5 work may add to this file but must not reorder, reword or drop any of them",
        )

    def test_the_statement_lists_actually_match_these_files(self):
        # A statement list that no longer matches a tree would make the comparisons above pass by
        # finding nothing on both sides, which is the failure mode a tape comparison is most exposed
        # to. Every declared statement must be found in both trees at least once.
        for label, tape in (
            ("consumer", self._consumer_tape(ATT_CONTROL_SOURCE)),
            ("consumer (pre-change)", self._consumer_tape(BASELINE_ATT_CONTROL_SOURCE)),
            ("manager", self._manager_tape(MODE_MANAGER_SOURCE)),
            ("manager (pre-change)", self._manager_tape(BASELINE_MODE_MANAGER_SOURCE)),
        ):
            statements = (PHASE3_CONSUMER_STATEMENTS if label.startswith("consumer")
                          else PHASE3_MANAGER_STATEMENTS)
            missing = [statement for statement in statements if statement not in tape]
            self.assertEqual(
                missing, [],
                "these Phase 3 statements of the %s were not found, so the tape comparison no longer "
                "covers them: %s" % (label, missing),
            )

    def test_the_files_under_test_are_the_ones_the_change_wrote(self):
        # The differential above compares the live tree; this pins the fact that the live tree is the
        # one that carries the Phase 5 work, so a comparison against a stale copy of the file would
        # not pass.
        self.assertIn("settle_phase5_registration", ATT_CONTROL_SOURCE.read_text(encoding="utf-8"))
        self.assertNotIn(
            "settle_phase5_registration",
            BASELINE_ATT_CONTROL_SOURCE.read_text(encoding="utf-8"),
        )
        self.assertNotEqual(
            ATT_CONTROL_SOURCE.read_bytes(), BASELINE_ATT_CONTROL_SOURCE.read_bytes(),
        )
        self.assertNotEqual(
            MODE_MANAGER_SOURCE.read_bytes(), BASELINE_MODE_MANAGER_SOURCE.read_bytes(),
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
