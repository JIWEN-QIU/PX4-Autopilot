# Phase 5 landing-rollout status: who is steering the nose wheel after touchdown, and whether the
# rollout has stopped.
#
# The landing-session topic reports what PX4 captured for this flight and the landing-target topic
# reports what the uploaded landing pattern was turned into. This topic reports the window those two
# do not cover: the rollout. Between touchdown and Mission completion nothing in the tree owned the
# wheel, and `wheel_steering_heading_rad = NAN` on the landing publish is defined to *preserve* the
# attitude controller's cached heading rather than clear it, so a heading latched earlier kept
# actuating with no freshness check and no way for an operator to see it.
#
# The topic carries no setpoint, target or command for the vehicle. It reports one arbitration
# decision per cycle, the fields that decision produced, and the disarm approval.
#
# Three distinctions are load-bearing:
#
#   * `session_active` is not `authoritative`. The session is live from the accepted handoff until
#     disarm, rearm or reboot. Vision may own wheel content only after PX4 reports landed.
#     The explicit preland_neutral owner clears native cached yaw during this flight's LAND approach
#     before landed; it grants no visual authority and does not acknowledge rollout cleanup.
#
#   * `owner == neutral_reset` is a hold, not a single cycle and not a state the rollout is stuck in.
#     Releasing visual authority costs a publish with `wheel_steering_neutral` set -- the only
#     mechanism in the tree that clears the cached heading -- and that publish is repeated until the
#     wheel controller is seen to have read it, because `fixed_wing_runway_control` is a latest-value
#     topic read on the controller's own schedule and a release published once can be missed
#     entirely. `neutral_reset_issued` marks the release itself, `reset_pending` marks every cycle
#     the release is being held on (including that one), and `reset_cycles` counts how many releases
#     this rollout has cost. `reset_pending` is what tells a reader that the wheel is neutral because
#     a clear is still owed rather than because the rollout was released and never came back.
#
#   * `disarm_ready` is an approval, not an action. Commander owns disarming; this topic only says
#     the stop dwell has run out on continuously valid ground speed. `defer_disarm` is the request to
#     hold Commander's own landing auto-disarm for as long as this rollout has not approved a stop.
#
# Validity: every field below is meaningful only while `enabled` is true and the topic is fresh.
# `px4_boot_nonce` and `armed_session_id` are carried so a consumer can tell a decision about the
# flight in front of it from one left over from the flight before, and can drop a deferral request
# that belongs to a session that has ended.

uint64 timestamp # [us] PX4 hrt publication time

uint8 PROTOCOL_VERSION = 1
uint8 protocol_version

uint8 OWNER_NATIVE = 0
uint8 OWNER_VISION = 1
uint8 OWNER_NEUTRAL_RESET = 2
uint8 OWNER_PRELAND_NEUTRAL = 3
uint8 OWNER_PX4_LINE = 4

uint8 REASON_NONE = 0
uint8 REASON_DISABLED = 1
uint8 REASON_NOT_ARMED = 2
uint8 REASON_AUTO_DISABLED = 3
uint8 REASON_SESSION_INVALID = 4
uint8 REASON_SESSION_MISMATCH = 5
uint8 REASON_NOT_LANDED = 6
uint8 REASON_VISION_ACTIVE = 7
uint8 REASON_MANUAL_OVERRIDE = 8
uint8 REASON_EVIDENCE_INVALID = 9
uint8 REASON_EVIDENCE_EXPIRED = 10
uint8 REASON_AWAITING_EVIDENCE = 11
uint8 REASON_CLEANUP_OWED = 12
uint8 REASON_CLEANUP_SUSPENDED = 13
uint8 REASON_CACHE_UNCONFIRMED = 14

# The wheel-consumer registration facility refused this cycle's visual authority. Added last so that
# every value before it keeps its number: a reader that knows only the first fifteen reasons reads
# this one as unrecognised rather than as one of them.
uint8 REASON_OWNERSHIP_REFUSED = 15
uint8 REASON_PRELAND_NEUTRAL = 16
uint8 REASON_LINE_ACTIVE = 17
uint8 REASON_LINE_UNAVAILABLE = 18
uint8 REASON_LINE_STOPPED = 19

uint8 FRAME_PURPOSE_LEGACY = 0
uint8 FRAME_PURPOSE_PHASE5_VISION = 1
uint8 FRAME_PURPOSE_PHASE5_CLEANUP = 2
uint8 FRAME_PURPOSE_PHASE5_LINE = 3

uint8 REGISTRY_OK = 0
uint8 REGISTRY_REFUSED_NO_PROCESS = 1
uint8 REGISTRY_REFUSED_NO_CONSUMER = 2
uint8 REGISTRY_REFUSED_CONSUMER_NOT_GRANTABLE = 3
uint8 REGISTRY_REFUSED_STALE_INSTANCE = 4
uint8 REGISTRY_REFUSED_PROCESS_MISMATCH = 5
uint8 REGISTRY_REFUSED_OBLIGATION_OPEN = 6
uint8 REGISTRY_REFUSED_TOKEN_MISMATCH = 7
uint8 REGISTRY_REFUSED_TOKEN_CLOSED = 8
uint8 REGISTRY_REFUSED_FAULT_LATCHED = 9
uint8 REGISTRY_REFUSED_CAPACITY = 10
uint8 REGISTRY_REFUSED_NO_OBLIGATION = 11
uint8 REGISTRY_REFUSED_PURPOSE = 12

uint8 OBLIGATION_NONE = 0
uint8 OBLIGATION_POSSIBLY_OWNED = 1
uint8 OBLIGATION_ACTIVE = 2
uint8 OBLIGATION_OWED = 3
uint8 OBLIGATION_CLOSED_ACK = 4
uint8 OBLIGATION_CLOSED_BY_REBUILD = 5
uint8 OBLIGATION_FAULT = 6

# The operator opted in (`P5R_EN`). With this false the landing controller publishes exactly what it
# published before Phase 5 existed, and every field below is at its neutral value.
bool enabled

# The rollout arbitration is in force for this flight: enabled, armed, an automatic landing
# controller running, and a session record that attests it. This is the scope the Commander disarm
# deferral is bound to.
bool session_active

# This cycle's wheel-control content came from this arbitration rather than from another controller's
# publish. Requires a live session and PX4's own landed estimate, and additionally requires that the
# controller which published this cycle either carries the arbitration's fields (the stock landing
# controllers apply them into their own frame) or is the rollout publisher itself. Through a takeoff
# ground roll the land detector *forces* `landed` true and the takeoff controller publishes wheel
# fields of its own, so this is false there even though the arbitration is willing to steer.
bool authoritative

uint8 owner
char[16] owner_token # [-] [@invalid empty when owner == 0]
uint8 reason
char[32] reason_token # [-] [@invalid empty when reason == 0]

# The fields the arbiter published into `fixed_wing_runway_control` this cycle. Recorded so a reader
# can see what the wheel controller was actually handed, including on the release cycle, rather than
# having to infer it from `owner`. Cleared to their neutral values (`false`, `false`, `NaN`) while
# `authoritative` is false: on those cycles the arbitration published nothing, so there is no
# arbitration content to report and a reader must not take these for the fields in force.
bool wheel_enabled
bool wheel_neutral
float32 wheel_heading_rad_ned # [rad] NaN when native rollout steering is in force

# Fresh valid visual evidence is actuating, and a visual heading was released *this cycle*. Mutually
# exclusive; both false is native.
bool vision_authority
bool neutral_reset_issued

# The release is still being held: a clear is owed to the wheel controller and it has not been seen to
# read it yet. True on every cycle of the hold, including the release itself, so `neutral_reset_issued`
# is a strict subset of it.
#
# Unlike the wheel fields above, this is not cleared when `authoritative` is false: the obligation
# outlives the cycle it is carried on. `landed` bounces, and a hold started before the bounce is still
# owed after it, so a reader that saw `reset_pending` true and then a cycle with nothing published can
# tell a hold in abeyance from a hold that was dropped. A wheel neutral with this false is the
# released-and-settled case, which is a different thing to see in a log and a different thing to act
# on; a hold that never ends is a wheel controller that stopped, not a rollout that is stuck.
bool reset_pending

# Usable evidence was lost. Deliberately not set for a rollout that never had any: native fallback
# is the ordinary case, and alarming on it would make the alarm meaningless for the case that
# matters.
bool alarm

# The second alarm axis, and the reason it is not folded into `alarm`: that one is about visual
# heading evidence and this one is about the stop criterion, and an operator told only "alarm" could
# not tell which of the two to go and look at.
#
# Set while `defer_disarm` is being asked for and the ground-speed sample `disarm_ready` is defined
# on is not valid. In that state the deferral has no way to end: the dwell cannot run, so the
# approval can never be granted, and Commander is left holding its own landing auto-disarm
# indefinitely. Deliberately not a release of the deferral -- Commander's fallback disarms on the
# landing estimate alone, so it would disarm an aircraft whose stop was never measured.
#
# Set for as long as the condition lasts, and cleared by the first valid sample that follows it, so a
# recurrence is reported again. It never releases the deferral and it is not a timeout.
bool stop_evidence_alarm

# The disarm approval and its request. `defer_disarm` asks Commander to hold its landing auto-disarm
# while the rollout has not approved a stop; `disarm_ready` is that approval, and is only ever true
# after `stop_dwell_elapsed_us` has reached the bound on continuously valid ground speed.
bool defer_disarm
bool disarm_ready
uint64 stop_dwell_elapsed_us # [us] continuous settled time; 0 when the dwell is not running
uint64 stop_dwell_bound_us # [us] `P5R_STOP_DWELL`, or the default when the parameter is out of range

# The evidence the dwell was measured against, reported so the approval can be audited rather than
# trusted. `speed_valid` false is what restarts the dwell; it never counts as a settled sample.
bool landed
bool speed_valid
float32 ground_speed_m_s # [m/s] NaN when the estimator reports no valid speed

# The instant `ground_speed_m_s` is a measurement of, and how old that makes it at publication.
#
# `speed_valid` is the estimator's opinion of the sample, not of its age, and the stop criterion
# requires both: a latest-value topic hands back the previous sample with `v_xy_valid` still true, so
# a vehicle whose estimator had stopped would go on reporting a valid zero speed. The dwell is
# therefore judged against this stamp rather than against the read cycle, which is also why a cycle
# that re-reads the cached sample ages it instead of renewing it. Zero means the sample carried no
# usable stamp, which is treated as no measurement rather than as a fresh one.
uint64 speed_sample_us # [us] the sample's own stamp; 0 when none is usable
uint64 speed_age_us # [us] saturating age at publication; 0 when the stamp is unusable or non-monotone

# The release this cycle's `disarm_ready` is an approval of. `disarm_ready` on its own is a bool, and
# a bool is not a binding: the transaction is deterministic in the flight's identity and the attempt,
# so it repeats across an arm cycle and across a reboot, and the armed generation repeats across every
# attempt within one arm cycle. A consumer that acts on the approval -- Commander -- matches both
# against the release it installed, so an approval from another attempt on the same session, from the
# same session on another arm cycle, or replayed off a latest-value topic is not this flight's.
#
# Both are zero when there is no installed release to bind to, which is a refusal rather than a
# wildcard: an approval that names no release is not an approval of anything.
uint64 disarm_transaction_id # the transaction Commander accepted, as the boundary holds it
uint64 disarm_armed_generation # Commander's own arm-cycle count that accepted it

# How many release cycles this rollout has cost, and the evidence state that produced the current
# decision -- both diagnostics, neither actuates anything.
uint32 reset_cycles
bool evidence_received
bool evidence_fresh
bool evidence_valid
bool evidence_session_matches

# The flight this arbitration belongs to. A consumer must drop a deferral request whose identity
# does not match the live session.
uint64 armed_session_id
uint64 px4_boot_nonce

# The cleanup obligation is intact but there is no cycle that can carry it. The release publish costs
# a frame, and not every cycle has one to spend: the mode that is running may have its own wheel
# publisher, and the arbiter must never put a second frame on the topic in a cycle another controller
# already published on. This is true for as long as the obligation is owed and no such window exists,
# including the whole of the inactive branch -- a session that ended with a release still owed is the
# case this field was added for, and the reason `reset_pending` is no longer cleared there.
#
# Deliberately distinct from `alarm` and from `cleanup_fault`: the obligation is not lost and nothing
# has failed, but a reader told only `reset_pending` could not tell a hold that is progressing from
# one that has nowhere to go.
bool cleanup_suspended

# The obligation could not be discharged and the arbiter has stopped trying. Latched: it is entered
# when the send bound is exhausted with the wheel controller still not seen to have read a release
# and no proof of clearance, and it is the one Phase 5 state the flight stack cannot leave on its own.
# While set, the arbiter publishes no wheel content, refuses new visual heading evidence, and leaves
# the wheel to native and manual input.
#
# An operator-led recovery is required. It is reported separately from `cleanup_fault`'s two
# neighbouring alarms because its remedy is neither of theirs -- it says the cached heading is
# unconfirmed, and therefore that this wheel controller must not be steered by vision again for this
# flight. Reporting the cache cleared, treating the native NaN heading as safe, or counting the
# rollout as accepted while this is set would all be false.
bool cleanup_fault

# Neutral frames this obligation has actually cost, counted at the publish rather than at the
# decision: a cycle where the arbiter wanted to release and the mode published its own wheel frame
# instead spends none of the bound and does not increment this. Compare against the arbiter's own
# bound (`P5R` cleanup cap, currently 100 frames) to see how close the obligation came to failing.
uint32 neutral_frames_sent

# ---------------------------------------------------------------------------------------------
# The wheel-consumer registration facility's side of the same cycle.
#
# Everything below is appended, and every one of it is neutral when the facility is not attached:
# `frame_purpose` is `LEGACY`, the token is zero, both flags are false and the identity fields are
# zero. That is the whole of the compatibility story -- a flight that never attaches a facility, and
# a flight whose wheel consumer never registers, both produce exactly the bytes this topic produced
# before these fields existed, and a consumer that does not know a purpose reads `LEGACY` and matches
# nothing against anything.
#
# The purpose and the token are here rather than on `fixed_wing_runway_control` because that topic's
# wheel fields are written by the controller for the cycle and the arbiter may only write the three
# wheel fields into it. The consumer pairs the frame it read with the status of the same arbitration
# cycle; the token is immutable for the life of the obligation, so the pairing cannot drift.
# ---------------------------------------------------------------------------------------------

# What this cycle's arbitration is for. `FRAME_PURPOSE_LEGACY` when no facility is attached, and also
# on every cycle the facility refused: a refusal is not a Phase 5 claim on the wheel, so nothing is
# matched against the ledger and the wheel path behaves as it always did.
uint8 frame_purpose

# The immutable token of the obligation this cycle belongs to, zero when there is none. A cleanup the
# arbiter had no window to publish still carries its purpose and this token, which is what lets the
# consumer clear the wheel on its own initiative during a stretch the arbiter cannot publish on.
uint64 ownership_token

# A new owner and token were reserved on this cycle, as opposed to an existing reservation being
# re-affirmed. Reported so that "a new ownership" and "the same one again" are distinguishable
# without reading the facility.
bool ownership_allocated

# The facility refused this cycle's visual authority, and why. The evidence itself may be perfectly
# good; the wheel is still not handed to it, because the facility cannot say which live consumer
# would take it. The wheel is native's for the cycle and nothing visual is latched.
bool ownership_refused
uint8 registry_refusal

# The facility's ledger and latch, so the operator-facing status shows what the arbitration was
# actually attributed to rather than only what it decided. `registry_fault` is latched and only an
# operator ends it; while it is set no new ownership may be granted.
uint8 registry_obligation
bool registry_fault
bool registry_residue_marked

# Which consumer the facility currently attributes the wheel to, and which process it believes it is
# in. Reported so a consumer can compare what the facility thinks of it with what it knows of itself,
# and so a reader can tell "no consumer is registered" from "this consumer was replaced". Zero means
# no registration, never "the first one".
uint64 wheel_consumer_process_id
uint32 wheel_consumer_instance
uint32 wheel_consumer_rebuild_sequence
uint64 wheel_consumer_registration_us # [us] last change to the registration ledger

# ---------------------------------------------------------------------------------------------
# The cycle's own identity, the visual sample it is judging, and the landing edge it is counting.
#
# Appended, and every one of them is neutral on a topic published by a build that did not have
# them, so the compatibility story is the same as the block above: a reader that does not know a
# field reads the neutral value and concludes nothing from it.
# ---------------------------------------------------------------------------------------------

# Monotone count of publications on this topic since boot. Every other field here is a level, and a
# level cannot distinguish a rollout that is holding a decision from one that has stopped
# publishing entirely -- a latest-value topic hands back the last sample either way, and the two
# look identical to a reader that arrived late. The sequence makes "this is a new cycle" something
# the message says rather than something the reader infers from the clock.
uint32 cycle_sequence

# The visual sample this cycle's authority rests on, and how old it is.
#
# Reported separately from the four `evidence_*` booleans because those say whether the lease is
# admissible and this says when it was taken: a lease is fresh or stale by its own TTL, but a
# consumer that only sees the verdict cannot tell a bridge that went quiet from one that is
# speaking and being refused, and cannot see the evidence aging towards the point where the
# rollout will have to release the wheel.
#
# `vision_sample_us` is the PX4 receive stamp of the evidence message that granted the lease, so it
# is on the same clock as this topic's own timestamp and the age is a subtraction of two readings
# of one clock. It survives the lease's expiry -- a stale sample is still the last sample -- and is
# zero only when no lease was ever granted. `vision_sample_age_us` is saturating and is zero in
# exactly that case, so "no evidence" never reports as an infinite age.
uint8 VISION_QUALITY_NONE = 0     # no evidence has been received for this flight at all
uint8 VISION_QUALITY_LIVE = 1     # a lease is granted and still inside its TTL
uint8 VISION_QUALITY_EXPIRED = 2  # a lease was granted and has since expired
uint8 VISION_QUALITY_REFUSED = 3  # evidence arrived and was refused; `reason` names why
uint8 vision_quality
uint64 vision_sample_us # [us] the granting sample's receive stamp; 0 when no lease was granted
uint64 vision_sample_age_us # [us] saturating age at publication; 0 when no lease was granted

# The landed edge, counted here rather than left to be reconstructed from the level.
#
# `landed` above is PX4's estimate for the cycle and bounces during a rollout -- the land detector
# is re-evaluated every cycle and a rollout on a rough surface produces edges in both directions.
# A reader that only has the level cannot count how many times the rollout restarted, and a reader
# that assumed one edge per session would count a bounce as a landing. The count is of false-to-true
# edges observed by this publisher within the current armed session, and it restarts with the
# session: a number that carried across a disarm would be a number about two flights.
uint32 landed_transitions
uint64 landed_transition_us # [us] the most recent false-to-true edge; 0 when there has not been one

