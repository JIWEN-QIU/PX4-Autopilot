
---

## 9. The rework round

Six review findings, all `major`, were returned against the state recorded in §1–§8. This section
records what changed for each, what was executed to support it, and what is left open. Everything
above has been regenerated against this state; where a count or a claim in §2–§7 no longer matched,
the section above was corrected rather than left standing.

### 9.1 F1 — the control frame was not bound to the status frame

*Finding*: the consumer registered its consumption from the independently-published
`phase5_rollout_status` (the old lines 257–299) but did the actual steering from the wheel frame read
much later (531–536), and then executed the original control branch unconditionally (548–590). No
shared token or frame identity joined the two, so a refused `consumeVision` did not stop the Phase 5
heading from being executed.

*Change*: the arbitration and the control frame are now joined by publication time.
`FixedwingAttitudeControl::run_phase5_wheel_consumer` computes
`const bool frame_bound = (runway_control.timestamp == status.timestamp);` and every Phase 5 decision
is conditioned on it. This is an exact identity rather than a heuristic: the manager writes both
frames in one `Run()` with one `now`, so a status whose stamp is not the stamp on the control frame
describes a frame this object is not holding. A Phase 5 vision status that is *not* frame-bound, or
that the ledger refuses, now takes a **refusal arm** that clears this object's Phase 5 claim and
releases the wheel — the wheel no longer steers on a heading the arbitration did not attribute.

A Phase 3 request is untouched: the frame-bound check is inside the `FRAME_PURPOSE_PHASE5_VISION`
branch, and a legacy-purpose status returns before it, so no Phase 3 request gained a rejection
condition. That is asserted by the differential's `PHASE3_*` scenario set, not by inspection.

### 9.2 F2 — no autonomous expiry

*Finding*: on a missing or stale status the consumer simply returned, and only the manager's CLEANUP
frame could clear it. Nothing held a lease deadline, so if the manager was late or the cleanup frame
was missed, the old heading stayed in the wheel. The harness called `markOwed` and `completeCleanup`
directly instead of exercising a real expiry.

*Change*: the consumer holds a lease. `_phase5_lease_deadline_us` is set to `now +
kRunwayControlFreshnessUs` on every accepted vision frame — deliberately the same bound the module
already uses to call a status stale, so a lease and a freshness check cannot disagree about the same
frame. The expiry is checked **before anything in the function can return**, which is what makes it
autonomous: no status at all, a status too old to act on, and a status naming no Phase 5 purpose are
exactly the three cycles the lease exists for. On expiry `release_phase5_wheel()` clears the
controller state and reports the result **on the frame that same cycle publishes**, so the receipt
and the act it attests travel together and cannot be read apart. `_phase5_lease_deadline_us` and
`_phase5_had_ownership` are reset on destruction, so a new instance does not inherit an earlier
flight's lease.

### 9.3 F3 — an OWED obligation could be revived by VISION

*Finding*: `advanceResetAcks` released the local cleanup hold on a stale heartbeat timestamp even when
the ledger still said the obligation was owed, and `consumeVision` allowed `OWED → ACTIVE`.

*Change*: both halves are now gated on the ledger. The stale-heartbeat discharge reads
`inputs.phase5_registry->obligation()` and keeps the hold while the ledger reports
`POSSIBLY_OWNED`, `ACTIVE`, `OWED` or `FAULT`; it is the ledger's answer that ends the hold, not the
heartbeat. `consumeVision` refuses `REGISTRY_REFUSED_OBLIGATION_OPEN` for an `OWED` obligation, with
the two closures the plan allows — a receipt from the owning instance, or a verified rebuild proof —
as the only routes out. Waiting cannot deadlock: what the consumer waits on is its own lease, which
runs out on a bound that depends on nothing in the manager, so the release happens on the first cycle
after the ledger agrees there is nothing left to close.

### 9.4 F4 — premature registration and an unconditional clear

*Finding*: the grantable registration was written from the constructor, before `init()` could fail,
and a full Phase 5 clear ran unconditionally with no residue gate, so an instance that had never held
Phase 5 ownership entered the new cleanup path.

*Change*: both moved behind `settle_phase5_registration()`, called once from the first `Run()`. The
constructor now only *reaches for* the registry; the instance is taken and the grant requested on the
first cycle the object is actually running. The reason is stated in the code: a consumer that is
grantable but never runs is exactly the state a heading is reserved into and never acted on, and the
ledger would then be describing a consumer that does not exist. `init()` is not the place either — it
returns before the work item is scheduled.

The clear is now conditional on `residueMarked()`, the *ledger's* record that a heading was reserved
in this process and no closure has been recorded since. With no such record there is nothing to
repair, and clearing would be this object reaching into controller state that no Phase 5 ownership
ever touched. `init()`'s failure path no longer revokes anything, because there is nothing to revoke.

This change caused the harness regression recorded in §2.8(b) and §2.10; both suites now assert the
registration as an explicit precondition.

### 9.5 F5 — the registry readers and writers were not serialized

*Finding*: only the sequence was atomic; the remaining snapshot fields were plain shared fields, and
`task_spawn` constructs the consumer object on a thread the ledger does not cover, so a construction-
time registration write could overlap the manager's queue access.

*Change*: the confinement is now asserted rather than assumed, and the single-writer property is
established by the F4 change. Every mutating entry point brackets itself exactly once with
`openSnapshot()` / `closeSnapshot()`, and `openSnapshot()` latches `REGISTRY_REFUSED_OVERLAP` if it
finds the counter already odd — so a second writer is *detected and latched*, not silently tolerated.
Combined with F4, no registry write happens from the constructor any more: the registration is
written from the first `Run()`, which runs on `wq:nav_and_controllers`, the same work queue the
manager's own cycles run on (`FixedWingModeManager.cpp:70`, `FixedwingAttitudeControl.cpp:46`). The
two objects are therefore confined to one thread and no lock is needed. `registrationUnchanged()`
requires an even `before.sequence`, so a pair containing a read the facility could not vouch for is
rejected rather than compared.

### 9.6 F6 — the Phase 3 differential did not cover the changed paths

*Finding*: `phase5_phase3_differential_test.py` compiled only `Phase5Rollout.cpp`. It did not cover
the modified `FixedWingModeManager`, `FixedwingAttitudeControl` or `WheelController`, and did not run
the original vision, the heading judgement or the `SemanticAdapter`; validity booleans were standing
in for the real path.

*What was added, and what it can and cannot be.*

1. **A real execution differential for `WheelController`** — `phase5_phase3_wheel_differential_harness.cpp`,
   one source compiled against both trees. This is the one Phase 5-changed translation unit that is
   also a Phase 3 execution path *and* is host-linkable, so it is the one that can be executed rather
   than read. Battery A–E produces byte-identical traces across the two trees; the differential is
   proven non-vacuous and proven **sensitive**, because the residue measurement (R0 vs R1) shows the
   two trees answering *differently* when the controller is constructed on non-zero storage. That
   difference is the finding: the pre-change controller's three state fields are uninitialised
   members, so a never-run controller's answer depends on what the storage happened to hold — the
   first draft of the battery disagreed between trees on sequences after the first for exactly this
   reason. The working tree declares those fields' starting values, which is strictly stronger, and
   the harness measures the difference rather than remarking on it.
2. **A region-scoped source differential for the two files no host binary can link.**
   `FixedWingModeManager.cpp` and `FixedwingAttitudeControl.cpp` need uORB, `ModuleParams` and the
   generated parameter headers, so no host binary can execute them; that is a property of the build,
   not a choice. The differential compares them as **source tape**: for `FixedwingAttitudeControl.cpp`
   the wheel block is compared region-scoped (lines 655–731 vs baseline 365–418) and the change is
   required to be **insertion-only** — no deletions, no replacements, and exactly the one declared
   insertion, positioned immediately before the heading chain. For `FixedWingModeManager.cpp` the tape
   must be exactly equal. A separate test asserts that the statement lists actually occur in the files
   they claim to summarise, so a list that matched vacuously on both sides fails instead of passing.
3. **The ROS half** — the original vision, the heading judgement and the `SemanticAdapter` — is
   exercised by `phase5_landing_full_chain_test.py`, which runs the real bridge
   (`phase5_landing_heading_bridge.py`) with the real `px4_interface/scripts/semantic_adapter.py`
   behind it, end to end. That suite is green at 27 tests after the rework.

*Residual, stated rather than hidden.* The two non-host-linkable translation units are compared as
source tape and region structure, not executed. Their *behaviour* under the change is covered by the
full-chain suite and the ROS suites, and by the arbiter differential for the parts that live in
`Phase5Rollout.cpp`, but there is no single executed byte-for-byte differential over
`FixedWingModeManager.cpp`'s or `FixedwingAttitudeControl.cpp`'s own compiled cycle, because no host
binary can be linked from them. Closing that would need a PX4-internal test target (an SITL-side
harness or a uORB-free extraction of the wheel block), which is a change to the test infrastructure
this goal did not approve. That is the one part of F6 this rework does not claim to have closed.

### 9.7 Commands run for this round, with their real cwd and argv

| cwd | argv | result |
|---|---|---|
| `/home/raychill/FixedWing_Vision_Landing` | `python3 PX4-Autopilot/test/phase5_phase3_differential_test.py` | 27 tests, OK |
| `/home/raychill/FixedWing_Vision_Landing` | `python3 PX4-Autopilot/test/phase5_landing_full_chain_test.py` | 27 tests, OK, 294 s (log `post_change/full_chain_rework.log`) |
| `/home/raychill/FixedWing_Vision_Landing` | `python3 PX4-Autopilot/test/phase5_navigator_landing_binding_harness.cpp` (compiled, then run) | `SUMMARY checks=62 failures=0`, rc 0 |
| `/home/raychill/FixedWing_Vision_Landing` | the eleven Phase 5 suites other than the full chain | all OK (§5.3, §5.4, §5.5) |
| `/home/raychill/FixedWing_Vision_Landing` | `bash /tmp/regen_patches.sh` | forward 11 files / 2515 lines, reverse 2515 lines |
| `/tmp/pv_fwd` | `patch -p1 < patches/forward.patch` then `cmp` ×11 | every file byte-identical |
| `/tmp/pv_rev` | `patch -p1 < patches/reverse.patch` then `cmp` ×11 | every file matches `baseline/…` |

The earlier failing full-chain run is retained as evidence, not deleted:
`post_change/full_chain_27.log` is the 7-check failure the F4 change caused, and
`post_change/full_chain_27_rerun.log` is the same suite after the precondition was made explicit.
