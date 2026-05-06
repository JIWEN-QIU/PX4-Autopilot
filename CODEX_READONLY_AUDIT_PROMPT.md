# CODEX_READONLY_AUDIT_PROMPT.md — False Lateral Center Lock Audit

> Status: Draft v0.1  
> Purpose: Direct prompt for Codex read-only audit.  
> Intended use: Copy this into Codex after placing `AGENTS.md` and `PROJECT_BRIEF.md` in the repo.

---

## Prompt

Read `AGENTS.md` and `PROJECT_BRIEF.md` first.

Work in **read-only audit mode**.

Do not modify files.  
Do not create files.  
Do not tune gains.  
Do not delete logic.  
Do not change launch defaults.  
Do not run destructive commands.

Use the current local working tree as the source of truth.  
Do not assume GitHub `main` is up to date if local files differ.

---

## 1. Audit Target

Focus on the current core failure mode:

```text
false lateral center lock
```

Meaning:

```text
The visual geometry pipeline may report lat_hw ≈ 0
while the aircraft is not truly aligned with the runway centerline.

The controller may then enter straight_hold / center_hold too early,
weakening heading correction and causing residual heading error or scenario failure.
```

The current strategic question is:

```text
When is lat_hw≈0 trustworthy,
and when is it false lateral center lock?
```

---

## 2. Files to Inspect

Inspect at least these files:

```text
scripts/runway_vision_node.py
scripts/runway_inference.py
fixed_wing_vm_bundle_20260416/control_interface.py
fixed_wing_vm_bundle_20260416/utils.py
scripts/runway_ground_align_controller.py
scripts/runway_ground_motion_assist.py
scripts/runway_rc_override_bridge.py
scripts/runway_closed_loop_monitor.py
scripts/runway_closed_loop_recorder.py
launch/runway_ground_align_closed_loop.launch
```

If some files are missing, explicitly report that.

---

## 3. Logs to Inspect

Use closed-loop CSV logs if available, especially:

```text
B-left1
B-right1
B-left2
C-left2
```

If the exact files are available, inspect them.

If not available, state what evidence is missing and how to obtain it.

Important fields include:

```text
elapsed_s
head_deg
lat_hw
conf
geom_src
lat_src
lat_center_trusted
zero_lat_susp
far_two_side
hold_blk_lat
straight_hold
straight_lat_ready
straight_head_ready
straight_blk_start
straight_blk_center
center_hold
startup_boost
startup_armed
head_prio
conv_protect
lat_used
lat_ctrl
head_term
lat_term
raw
scaled
limited
filtered
cmd
straight_hdg_cmd
yaw_deg_s
speed_mps
```

If pose / ground-truth lateral offset is unavailable, explicitly state that limitation.

---

## 4. Required Data-Flow Trace

Trace the full code path:

```text
image
-> segmentation mask
-> largest component / geometry extraction
-> centerline / trend / span analysis
-> heading_error_deg
-> lateral_error_runway_half_width
-> lateral_source / geometry_source
-> lateral_center_trusted / near_lateral_zero_suspicious
-> controller hold gates
-> steer_cmd
-> ground_motion_assist / manual_control bridge
```

For every key value, answer:

1. Which file and function produce it?
2. Which ROS topic publishes it?
3. Which node consumes it?
4. Which parameter controls it?
5. Which CSV fields can verify it?
6. Which scenarios show its behavior?

---

## 5. Questions to Answer

Answer the following.

### 5.1 Lateral Error Computation

Explain exactly how `lateral_error_runway_half_width` is computed.

Include:

- source file;
- function name;
- use of `near_span`;
- use of `trend_centerline_x`;
- use of `image_center_x`;
- how `runway_width_px` is selected;
- how `lateral_source` is determined;
- conditions under which `lat_hw` can become near zero.

### 5.2 Lateral Source Semantics

Explain the meaning and risk of each relevant `lateral_source`, including:

```text
observed_near_span
trend_extrapolated_border_clipped
trend_extrapolated_single_side
trend_extrapolated_narrow_span
image_center_fallback
```

Do not assume any source is always good or always bad.

### 5.3 False Lateral Center Lock

Explain how the following chain can occur:

```text
lat_hw≈0
-> straight_lat_ready=true
-> straight_hold enters
-> heading correction is weakened
-> large heading residual remains
```

Identify exact files/functions/conditions involved.

### 5.4 B-left2 Failure

Using CSV evidence if available, explain why B-left2 fails.

Specifically answer:

- when `lat_hw` becomes near zero;
- whether `head_deg` is still large at that time;
- when `straight_hold` enters;
- whether `startup_boost` blocks it;
- whether `straight_hold_lateral_priority` contributes;
- whether `lat_center_trusted` / `zero_lat_susp` would have helped.

### 5.5 C-left2 Improvement and C-right1 Regression

Explain why C-left2 improved compared with B-left2.

Also explain why C-right1 may have worsened.

Do not propose simply deleting `heading_priority_untrusted_lateral_sources` unless you can explain how to avoid hurting right1.

### 5.6 E-Stage Trust Fields

Audit the E-stage fields if present:

```text
lateral_center_trusted
near_lateral_zero_suspicious
far_two_side_support
hold_blocked_untrusted_lateral
```

Answer:

- Where are they computed?
- What exact logic defines them?
- Are they too strict, too loose, or missing important evidence?
- Can they distinguish true lateral center from false lateral center?
- In which scenarios might they over-block or under-block `straight_hold`?
- Are they suitable as a default gating mechanism yet?

### 5.7 Startup Boost Interaction

Explain the interaction between:

```text
startup_boost
straight_hold_require_startup_boost_inactive
straight_hold_lateral_priority
lateral-only startup boost experiment overrides
```

Specifically answer:

- what the code default behavior is;
- what the B-group experiment override behavior is;
- why lateral-only startup boost may fail to block straight_hold when `lat_hw` is falsely small;
- why simply restoring heading-triggered startup boost may or may not be safe.

---

## 6. Candidate Changes

After the audit, propose 2-3 candidate changes.

Do not implement them.

Each candidate must include:

1. objective;
2. files/functions likely affected;
3. minimal implementation strategy;
4. expected effect;
5. why it is not just a gain tweak;
6. what evidence would support it;
7. what evidence would falsify it;
8. rollback strategy.

Candidates should prefer geometry/trust/adapter-layer improvements over controller gain tuning.

Do not propose:

- hard-coded scene logic;
- permanent lateral bias;
- reverting to `best_old.pt`;
- broad controller rewrite;
- deleting old logic wholesale;
- changing multiple mechanisms at once.

---

## 7. Cross-Scenario Risk Table

For every candidate change, include this table:

| Scenario | Expected benefit | Possible regression | Evidence needed |
|---|---|---|---|
| center | | | |
| left1 | | | |
| right1 | | | |
| left2 | | | |
| right2 | | | |

A candidate is not acceptable if it only fixes one scenario while likely breaking another.

---

## 8. Required Output Format

Respond in Chinese.

Keep technical names in English.

Use this structure:

```text
1. Facts observed
2. Data-flow trace
3. CSV evidence
4. Inferences
5. Uncertainties
6. Candidate explanations
7. Candidate changes
8. Cross-scenario risk tables
9. Recommended next step
```

Separate facts from inferences.

If evidence is missing, say so explicitly.

Do not claim a scenario is fixed unless validation data supports it.

===== END FILE =====
