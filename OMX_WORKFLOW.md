# OMX_WORKFLOW.md — Multi-Agent Workflow for PX4 Runway Align

> Status: Draft v0.1  
> Scope: Workflow guide for using oh-my-codex / OMX-style multi-agent orchestration in this repository.  
> This file defines process, not project theory.  
> Detailed project background should be maintained in `PROJECT_BRIEF.md`.  
> Agent behavior rules should be maintained in `AGENTS.md`.

---

## 1. Purpose

This file describes how to use a multi-agent Codex workflow for this project.

The goal is not to let multiple agents freely modify code.

The goal is to separate responsibilities:

```text
analysis
-> review
-> implementation planning
-> controlled implementation
-> validation review
```

This project is sensitive to cross-scenario regressions.  
A change that improves one scenario may break another.

Therefore, multi-agent orchestration should be used to reduce overfitting and reasoning mistakes, not to increase uncontrolled implementation speed.

---

## 2. Recommended Agent Roles

### 2.1 Analysis Agent

Primary responsibility:

```text
Understand the issue.
Trace code paths.
Analyze CSV evidence.
Produce hypotheses and candidate changes.
```

Allowed:

- read repository files;
- inspect CSV logs;
- trace topic/data flow;
- identify failure chains;
- propose candidate explanations;
- propose candidate changes.

Not allowed:

- edit files;
- create new files;
- tune gains;
- delete logic;
- claim success without validation data.

Expected output:

```text
1. Facts observed
2. Inferences
3. Uncertainties
4. Evidence from files / CSV
5. Candidate explanations
6. Candidate changes
7. Cross-scenario regression risks
```

---

### 2.2 Review Agent

Primary responsibility:

```text
Challenge the Analysis Agent.
Check whether the proposal is evidence-backed and cross-scenario safe.
```

Allowed:

- review the Analysis Agent's reasoning;
- inspect the same files and CSV logs;
- identify missing evidence;
- reject scenario-specific fixes;
- request additional validation;
- approve or reject candidate changes.

Not allowed:

- implement changes directly;
- approve changes without cross-scenario review;
- rely on video-only evidence.

Expected output:

```text
1. Approval status: approve / reject / needs revision
2. Main reason
3. Evidence check
4. Scenario overfit check
5. Required changes before implementation
```

---

### 2.3 Implementation Planner

Primary responsibility:

```text
Convert an approved idea into a small, concrete implementation plan.
```

Allowed:

- identify exact files and functions to modify;
- define minimal implementation steps;
- define validation commands;
- define expected CSV signatures;
- define rollback strategy.

Not allowed:

- modify files unless explicitly authorized;
- expand the scope beyond the approved idea.

Expected output:

```text
1. Change objective
2. Files/functions to modify
3. Step-by-step implementation plan
4. Expected behavior change
5. Regression risk table
6. Validation plan
7. Rollback strategy
```

---

### 2.4 Implementation Agent / Claude Code

Primary responsibility:

```text
Implement an approved plan exactly.
```

Allowed:

- modify only the approved files/functions;
- run approved checks or tests;
- report changed files and commands run.

Not allowed:

- expand the scope;
- change unrelated parameters;
- perform broad refactors;
- change model files;
- alter experiment baselines silently.

Expected output:

```text
1. Files changed
2. Summary of changes
3. Commands run
4. Validation result
5. Remaining risks
6. Next recommended action
```

---

### 2.5 Validation Reviewer

Primary responsibility:

```text
Evaluate whether the implementation is supported by evidence.
```

Allowed:

- inspect CSV logs;
- compare before/after behavior;
- check cross-scenario results;
- identify regressions;
- approve or reject the change as a new baseline.

Not allowed:

- declare success without evidence;
- ignore missing scenarios;
- treat a partial run as full validation.

Expected output:

```text
1. Validation status: pass / fail / inconclusive
2. Evidence summary
3. Scenario-by-scenario result
4. Regression risks
5. Missing evidence
6. Recommendation
```

---

## 3. Default Multi-Agent Flow

The recommended flow is:

```text
Step 1: Analysis Agent
Step 2: Review Agent
Step 3: Implementation Planner
Step 4: User approval
Step 5: Implementation Agent / Claude Code
Step 6: Validation Reviewer
Step 7: User decision on whether to accept as baseline
```

No implementation should occur before Step 4.

No change should be accepted as a baseline before Step 6.

---

## 4. First Recommended Task

The first multi-agent task should be read-only.

Suggested task title:

```text
Read-only audit of false lateral center lock
```

Suggested Analysis Agent prompt:

```text
Read AGENTS.md and PROJECT_BRIEF.md first if they exist.

Work in read-only audit mode.

Do not modify files.

Inspect the current local working tree, not only GitHub main.

Focus on the false lateral center lock problem:
lat_hw may become near zero while heading remains large,
causing straight_hold / center_hold to activate too early.

Trace the data flow:
image -> segmentation mask -> geometry -> lateral_error_runway_half_width
-> lateral_source / geometry_source
-> lateral_center_trusted / near_lateral_zero_suspicious
-> runway_ground_align_controller hold gates
-> steer_cmd.

Use the B-left1, B-right1, B-left2, and C-left2 CSV logs if available.

Explain:
1. where lat_hw is computed;
2. when lat_hw can become near zero;
3. why B-left2 enters straight_hold too early;
4. why C-left2 improved but C-right1 worsened;
5. whether the E-stage trust fields are sufficient or too coarse;
6. what evidence is missing;
7. 2-3 candidate minimal changes, without implementing them.

For every candidate change, include cross-scenario risk for:
center, left1, right1, left2, right2.
```

Suggested Review Agent prompt:

```text
Review the Analysis Agent's output.

Do not modify files.

Check whether the analysis is evidence-backed.

Reject any proposal that:
- only fixes one scenario;
- relies on video alone;
- tunes gains without diagnosing geometry/trust;
- removes old logic without explaining what it protected;
- ignores center / left1 / right1 / left2 / right2 regression risk.

Return:
1. approval status;
2. strongest supported conclusion;
3. weakest unsupported claim;
4. required revisions;
5. whether implementation planning may proceed.
```

Suggested Implementation Planner prompt:

```text
Convert only the Review Agent-approved idea into an implementation plan.

Do not modify files.

List:
1. exact files;
2. exact functions;
3. minimal code changes;
4. expected CSV behavior;
5. validation scenarios;
6. rollback strategy.

Do not include unrelated refactors.
Do not change model files.
Do not change experiment baselines silently.
```

---

## 5. Recommended Validation Set

For any controller or geometry/trust change, validate at least:

```text
center
left1
right1
left2
right2
```

For each run, inspect:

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

If pose is unavailable, state that limitation explicitly.

---

## 6. Acceptance Criteria for a New Baseline

A change may be considered a new baseline only if:

- all five scenarios are tested or missing scenarios are explicitly marked;
- the change improves or preserves B-group behavior in `center`, `left1`, and `right1`;
- the change addresses B-left2 false lateral center lock or explains why not;
- no scenario-specific hard-coding is introduced;
- the result is supported by CSV fields, not video alone;
- all changed files and parameters are listed;
- rollback is straightforward.

---

## 7. Failure Modes to Watch

Multi-agent workflows can fail in project-specific ways.

Watch for:

### 7.1 Analysis Drift

The Analysis Agent may overfocus on one scene.

Countermeasure:

```text
Review Agent must check all five scenarios.
```

### 7.2 Implementation Scope Creep

The Implementation Agent may modify more than the approved plan.

Countermeasure:

```text
Implementation Planner must list exact files/functions.
User approval is required before implementation.
```

### 7.3 False Consensus

Multiple agents may agree without independent evidence.

Countermeasure:

```text
Review Agent must cite specific code paths and CSV fields.
```

### 7.4 Tool Overhead

Running multiple agents may consume time and context without progress.

Countermeasure:

```text
Use multi-agent flow for high-risk design decisions,
not for every tiny edit.
```

### 7.5 Experiment Pollution

Concurrent tools or long-running agents may affect closed-loop performance.

Countermeasure:

```text
Avoid heavy background tools during Gazebo closed-loop tests.
Record PX4 armed / MANUAL / failsafe / reset state.
```

---

## 8. When Not to Use Multi-Agent Flow

Do not use the full multi-agent flow for:

- trivial typo fixes;
- formatting-only changes;
- comments-only edits;
- one-line diagnostics explicitly requested by the user.

For these, a single controlled implementation may be enough.

Use the full multi-agent flow for:

- controller behavior changes;
- geometry/trust logic changes;
- launch parameter baseline changes;
- changes affecting `straight_hold`, `center_hold`, `startup_boost`, or lateral trust;
- changes that may affect multiple scenarios differently.

---

## 9. Relationship to Other Files

This file defines workflow.

It does not replace:

```text
AGENTS.md
PROJECT_BRIEF.md
CODEX_CUSTOM_INSTRUCTIONS.md
```

Priority:

```text
User task
-> AGENTS.md
-> PROJECT_BRIEF.md
-> OMX_WORKFLOW.md
-> CODEX_CUSTOM_INSTRUCTIONS.md
```

If these files conflict, stop and ask the user which one should govern the current task.
