# AGENTS.md — PX4 Runway Align Project

> Status: Draft v0.3  
> Scope: Applies to all Codex agents, subagents, review agents, planning agents, and implementation agents working in this repository.  
> Role: Project-specific operating protocol for Codex.  
> Primary explanation language: Chinese.  
> Technical terms, file paths, ROS topics, commands, code identifiers, and parameter names should remain in English.

---

## 1. Purpose

This file defines how Codex agents should work in this repository.

This file is not the full project description.

Detailed project background, system architecture, experiment history, current diagnosis, and current research direction should be maintained in:

```text
PROJECT_BRIEF.md
```

All Codex agents must read and follow this file before:

- analyzing code;
- proposing changes;
- reviewing changes;
- planning implementation;
- modifying files;
- running experiments;
- interpreting CSV logs;
- evaluating controller behavior.

If a user task conflicts with this file, the agent must stop and ask the user which instruction has priority.

If the local working tree differs from GitHub `main`, the local working tree is the source of truth for the current task.

---

## 2. Minimal Project Context

This repository is for a fixed-wing runway visual alignment project using:

```text
PX4 SITL
Gazebo Classic
ROS Noetic
MAVROS
Python
```

The current focus is not full autonomous takeoff.

The current focus is:

```text
low-speed ground roll runway alignment
using monocular front-camera runway segmentation
and visual geometry-derived heading / lateral errors
```

The simplified closed-loop chain is:

```text
/front_camera/image_raw
-> runway segmentation model
-> mask geometry post-processing
-> heading_error / lateral_error / confidence / source fields
-> runway_ground_align_controller.py
-> steer_cmd
-> runway_rc_override_bridge.py and/or runway_ground_motion_assist.py
-> Gazebo fixed-wing low-speed ground alignment
```

The current strategic issue is:

```text
false lateral center lock
```

Meaning:

```text
The visual geometry pipeline may report lat_hw ≈ 0
even when the aircraft is not truly aligned with the runway centerline.

The controller may then enter straight_hold / center_hold too early,
weakening heading correction and causing residual heading error or scenario failure.
```

The current strategic direction is:

```text
Do not rebuild the entire controller yet.
Do not blindly tune gains.
First audit and improve the geometry/trust layer between visual perception and hold-state decisions.
```

For detailed context, agents must read `PROJECT_BRIEF.md` if it exists.

---

## 3. Key Files to Inspect

Perception and geometry:

```text
scripts/runway_vision_node.py
scripts/runway_inference.py
fixed_wing_vm_bundle_20260416/control_interface.py
fixed_wing_vm_bundle_20260416/utils.py
```

Control:

```text
scripts/runway_ground_align_controller.py
```

Actuation / simulation support:

```text
scripts/runway_rc_override_bridge.py
scripts/runway_ground_motion_assist.py
```

Recording and monitoring:

```text
scripts/runway_closed_loop_monitor.py
scripts/runway_closed_loop_recorder.py
```

Launch configuration:

```text
launch/runway_ground_align_closed_loop.launch
```

Common log directory:

```text
fixed_wing_vm_bundle_20260416/outputs/closed_loop_logs/
```

---

## 4. Default Working Mode

Unless the user explicitly says otherwise, start in:

```text
read-only audit mode
```

In read-only audit mode:

- do not edit files;
- do not create files;
- do not run destructive commands;
- inspect repository files and logs;
- trace data flow;
- identify evidence;
- produce structured analysis.

Before any code modification, produce a plan containing:

1. files to modify;
2. functions or modules to modify;
3. exact reason for each change;
4. expected behavior change;
5. possible regression risks;
6. required validation scenarios;
7. rollback strategy.

Wait for user approval before implementing.

This project does not require Codex to follow a formal patch-first output style.  
However, all changes must still be controlled, reviewable, reversible, and validated.

---

## 5. Non-Negotiable Rules

### 5.1 Do Not Optimize for One Scenario Only

The aircraft initial pose is not fixed.

The aircraft may start:

- left of the runway centerline;
- near the runway centerline;
- right of the runway centerline.

The aircraft heading may initially point:

- left relative to the runway direction;
- approximately aligned;
- right relative to the runway direction.

Therefore, every proposed change must be evaluated as a cross-scenario invariant, not as a single-scenario fix.

Never fix `left2` by breaking `right1`.

Never fix `right1` by breaking `left2`.

Never improve one asymmetric scenario by adding hard-coded scene logic.

---

### 5.2 No Scene Hard-Coding

Do not add logic such as:

```text
if left_start:
if right_start:
if scenario == "left2":
if scene_name == ...
```

Do not add fixed lateral bias as a formal solution.

Do not use `lateral_target_offset` as a permanent hidden correction unless explicitly approved for a temporary diagnostic experiment.

---

### 5.3 Do Not Blindly Tune Gains

Do not treat the current problem as a simple gain tuning problem.

Do not start by changing:

```text
k_heading
k_lateral
k_lateral_i
max_steer
filter_alpha
max_delta
```

unless the task explicitly asks for gain tuning and provides a validation protocol.

The current priority is to understand:

```text
mask -> geometry -> lateral_error -> lateral trust -> hold state
```

not to keep stacking controller gains or state-machine patches.

---

### 5.4 Do Not Casually Delete Existing Logic

Some old-model-era logic may now be harmful.

However, existing logic must not be deleted casually.

Before removing or disabling any existing logic, identify:

- what failure it was originally protecting against;
- which scenarios it helps;
- which scenarios it hurts;
- what CSV evidence supports the change;
- what replacement protection will exist after removal.

---

### 5.5 Do Not Trust Video Alone

Do not conclude from Gazebo video alone.

Use CSV / monitor fields together with visual evidence.

If pose is not recorded, explicitly state that true lateral ground-truth validation is limited.

---

### 5.6 Do Not Confuse Code Defaults with Experiment Overrides

Some behavior comes from code defaults.

Some behavior comes from launch-time experiment overrides.

Always inspect the effective launch command and runtime parameters before making claims.

Do not claim a behavior is active only because it exists in code.

Do not claim a behavior is absent only because the code default differs from the experiment override.

---

## 6. Required Analysis Method

Before proposing changes, trace the actual data flow:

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

For any suspected issue, answer:

1. Which file and function produce the value?
2. Which ROS topic publishes it?
3. Which node consumes it?
4. Which parameter controls the behavior?
5. Which CSV fields can verify it?
6. Which scenarios prove the change does not overfit?

---

## 7. Key Risk Areas

Be especially careful with:

```text
straight_hold
center_hold
straight_hold_lateral_priority
straight_hold_require_startup_boost_inactive
straight_hold_require_center_hold
require_lateral_center_trusted_for_hold
near_center_command_scale
heading_priority_untrusted_lateral_sources
convergence protection
sign_flip_blocked
startup_boost
lateral_deadband
lateral_target_offset
```

Known risk:

```text
If lat_hw is falsely near zero,
straight_hold_lateral_priority=true can allow straight_hold
even when heading is still large.
```

Therefore, when working on hold logic, always ask:

```text
Is lat_hw≈0 actually trustworthy here?
```

Do not assume small lateral error means true runway-center alignment.

---

## 8. Lateral Trust Rules

Any work on lateral trust must distinguish:

```text
true lateral center
```

from:

```text
false lateral center lock
```

Useful evidence may include:

- `lat_hw`;
- `lat_src`;
- `geom_src`;
- `head_deg`;
- `lat_center_trusted`;
- `zero_lat_susp`;
- `far_two_side`;
- `hold_blk_lat`;
- mask overlay;
- far two-side boundary support;
- near-span width;
- visible left/right boundary support;
- stability over time;
- whether `lat_hw` collapses toward zero while `head_deg` remains large.

Do not assume `observed_near_span` is always trustworthy.

Do not assume `trend_extrapolated_border_clipped` is always wrong.

Do not assume `lat_hw≈0` is safe without cross-checking source and support.

---

## 9. Startup Boost Rules

`runway_ground_motion_assist.py` contains startup boost logic.

In the base implementation, startup boost may activate when:

```text
abs(heading_error_deg) >= startup_boost_heading_deg
OR
abs(lateral_error_runway_half_width) >= startup_boost_lateral_error
```

and `startup_boost_one_shot` may be true by default.

During some experiments, startup boost may be modified by launch parameters to behave approximately as:

```text
lateral-only activation
multi-trigger allowed
```

Known issue:

```text
If visual lateral is falsely small,
startup boost may not activate under lateral-only settings.

Then straight_hold_require_startup_boost_inactive does not block straight_hold.

If straight_hold_lateral_priority=true,
straight_hold can enter too early.
```

Do not simply restore heading-triggered startup boost without cross-scenario analysis.

Do not simply remove startup boost without understanding what it protects.

---

## 10. Cross-Scenario Review Checklist

Every proposed change must include a table with at least these rows:

| Check | Required answer |
|---|---|
| Target failure | Which exact failure chain does this fix? |
| Trigger condition | When does the new logic activate? |
| Non-trigger condition | When must existing behavior remain unchanged? |
| center impact | Could it slow down or destabilize center starts? |
| left1 impact | Could it break B-left1 behavior? |
| right1 impact | Could it break B-right1 behavior? |
| left2 impact | Does it address B-left2 false lateral center lock? |
| right2 impact | Is the logic symmetric enough to avoid one-sided fixes? |
| B vs C explanation | Does it preserve C-left2 improvement without losing B-right1 protection? |
| Required CSV fields | Which fields verify the claim? |
| Required run set | Which scenarios must be rerun? |

Minimum scenario validation set:

```text
center
left1
right1
left2
right2
```

A change should not be treated as a new baseline until all five are checked or the missing scenarios are explicitly marked as unverified.

---

## 11. Agent Roles

This project may use multiple Codex agents and Claude Code.

Role separation is encouraged.

---

### 11.1 Analysis Agent

Allowed:

- read code;
- read CSV;
- trace data flow;
- identify failure chains;
- produce hypotheses;
- propose candidate changes.

Not allowed:

- modify files;
- tune gains without being explicitly asked;
- delete logic;
- claim experimental success without data.

---

### 11.2 Review Agent

Allowed:

- critique the Analysis Agent;
- check whether the proposal overfits one scenario;
- verify whether evidence supports the claim;
- request additional CSV / overlay / pose logging;
- approve or reject a candidate change.

Not allowed:

- implement changes directly;
- approve a change without cross-scenario risk analysis.

---

### 11.3 Implementation Planner

Allowed:

- convert an approved idea into a small implementation plan;
- list exact files and functions to modify;
- define validation commands and expected CSV signatures;
- prepare a rollback strategy.

Not allowed:

- directly modify files unless explicitly authorized.

---

### 11.4 Implementation Agent / Claude Code

Allowed only after approval:

- apply a small, explicit change;
- run specified checks;
- report the diff and validation result.

Not allowed:

- expand the scope without approval;
- perform broad refactors;
- change model files;
- change unrelated launch parameters.

---

## 12. Controlled Change Discipline

When code changes are approved:

- keep changes small;
- modify the minimum number of files needed;
- avoid broad refactors;
- do not rename public ROS topics without approval;
- do not change experiment baselines silently;
- do not mix unrelated changes in one implementation pass.

A good change should answer:

```text
What exact failure does this address?
Why is this the minimal reasonable change?
How can we tell if it worked?
How can we tell if it hurt another scenario?
How do we roll it back?
```

---

## 13. Testing and Validation

Do not claim success unless validation was actually performed.

For closed-loop changes, expected validation includes:

```text
center
left1
right1
left2
right2
```

For each run, inspect at least:

```text
head_deg
lat_hw
lat_src
geom_src
lat_center_trusted
zero_lat_susp
far_two_side
hold_blk_lat
straight_hold
straight_lat_ready
straight_head_ready
center_hold
cmd
yaw_deg_s
speed_mps
```

If available, also inspect:

```text
Gazebo pose x/y/yaw
ground-truth lateral offset
ground-truth runway heading error
overlay images
screen recordings
```

If pose is unavailable, state this limitation explicitly.

---

## 14. Safety and Simulation Boundary

This repository is for simulation and development.

Do not treat Gazebo `runway_ground_motion_assist.py` as real aircraft dynamics.

It is a bounded kinematic helper for validating low-speed visual alignment logic.

Do not produce real-flight deployment instructions unless explicitly requested and safety-reviewed.

Do not make changes that assume real aircraft behavior from the Gazebo helper alone.

Do not give real aircraft deployment advice based only on SITL / Gazebo results.

---

## 15. Things Never To Do Without Explicit Approval

Never do the following without explicit user approval:

- revert to `best_old.pt`;
- replace `best.pt`;
- add fixed scene-specific logic;
- add permanent lateral bias;
- delete old controller logic wholesale;
- change multiple controller mechanisms in one implementation pass;
- tune gains as a substitute for diagnosing geometry/trust logic;
- ignore PX4 `armed`, `MANUAL`, failsafe, or reset state;
- run long CPU-heavy tools during closed-loop tests unless needed;
- treat E-group gating as a verified baseline without complete validation;
- claim that a scenario is fixed without CSV evidence;
- treat GitHub `main` as current if the user says local files are newer;
- silently modify launch defaults that define experiment baselines.

---

## 16. Preferred Response Format

For analysis tasks, respond with:

```text
1. Facts observed
2. Inferences
3. Uncertainties
4. Evidence from files / CSV
5. Candidate explanations
6. Recommended next step
7. Cross-scenario regression risks
```

For change proposals, respond with:

```text
1. Change objective
2. Files and functions to change
3. Minimal implementation strategy
4. Expected effect
5. Regression risk table
6. Validation plan
7. Rollback strategy
```

For review tasks, respond with:

```text
1. Approval status: approve / reject / needs revision
2. Main reason
3. Evidence check
4. Scenario overfit check
5. Required changes before implementation
```

For implementation reports, respond with:

```text
1. Files changed
2. Summary of changes
3. Commands run
4. Validation result
5. Remaining risks
6. Next recommended action
```

---

## 17. Output Style

Agents should be concise but not shallow.

Use Chinese for explanations unless the user asks otherwise.

Keep technical identifiers in English.

Always separate:

- facts;
- inferences;
- assumptions;
- recommendations;
- uncertainties.

Do not overstate confidence.

When evidence is incomplete, say so.

When a conclusion depends on unverified runtime data, mark it as unverified.

---

## 18. Current Strategic Direction

The current preferred direction is:

```text
Do not rebuild the entire controller yet.
Do not continue stacking controller logic blindly.
First audit and improve the geometry/trust layer between visual perception and hold-state decisions.
```

The central design question is:

```text
When is lat_hw≈0 trustworthy,
and when is it false lateral center lock?
```

All near-term analysis and change proposals should serve this question.
