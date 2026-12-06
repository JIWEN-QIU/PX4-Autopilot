# Commander's own record of the Phase 5 landing auto-disarm: what it held, what it released, and what
# the vehicle actually disarmed on.
#
# Why this topic exists rather than a reader of the two that already do
# -------------------------------------------------------------------
# `phase5_rollout_status` carries `disarm_ready` and `defer_disarm`, and those are the *request*. The
# decision is Commander's: it owns the landing auto-disarm, it admits the session at the ground
# release, and it is the only module that can say whether the hold was in force, what it was bound to,
# and whether the disarm then happened. Reading the request and calling it the decision would report
# a suppression that had already ended, an approval that was re-checked and refused, or -- the case
# that matters most -- a vehicle that is still armed while the rollout believes it asked to stop.
# `vehicle_status.latest_disarming_reason` does record the reason a disarm took effect, but it cannot
# distinguish a Phase 5 stop-verified disarm from an ordinary `COM_DISARM_LAND` that fired because no
# Phase 5 session was ever admitted, and it says nothing at all about a hold that never released.
#
# So the two questions are answered separately and both are here:
#
#   * *What is Commander doing about the landing auto-disarm?* `suppress_landing_disarm` is the hold,
#     reported with the session and transaction it is bound to, and with the verdict that produced it.
#     It is a function of Commander's *local* accepted session, so it stays true through a rollout
#     status that has gone missing, stale or foreign -- which is exactly when an operator needs it.
#
#   * *Did the disarm happen, and why?* `disarm_executed` and `disarm_reason` are written where the
#     disarm is actually performed, not where it is requested. `disarm_ready` on the rollout topic
#     means "the boundary approved"; this means "Commander acted". They are different fields on
#     different topics because they are different claims, and the whole point of the stop criterion
#     is that the second one must never be inferred from the first.
#
# The state, clear and disarm numbering is the wire contract. `state` and `clear_reason` mirror
# `Phase5DisarmAcceptance::State` and `::ClearReason`; `disarm_reason` mirrors
# `vehicle_status`'s `ARM_DISARM_REASON_*` values, so a log reader can compare this against
# `vehicle_status` directly instead of translating between two spellings of the same enum.

uint64 timestamp # [us] PX4 hrt publication time
uint8 PROTOCOL_VERSION = 1
uint8 protocol_version

# --- the acceptance verdict, as Commander holds it ---------------------------------------------

uint8 STATE_NOT_ACCEPTED = 0        # no Phase 5 session has been admitted for this flight
uint8 STATE_AWAITING_TAKEOFF = 1    # admitted at ground release, still on the ground
uint8 STATE_IN_FLIGHT = 2           # admitted, flying, the rollout has not begun
uint8 STATE_LANDED_AWAITING_STOP = 3 # landed, the rollout is asking to be waited for
uint8 STATE_EVIDENCE_FAULT = 4      # landed or flying, and the rollout status cannot be accounted for
uint8 STATE_STOP_READY = 5          # the rollout has approved a stop; the disarm may act
uint8 STATE_CLEARED = 6             # the session ended, for `clear_reason`
uint8 state
char[24] state_token # [-] the stable snake_case name of `state`; never empty

uint8 CLEAR_NONE = 0                # no session has ended
uint8 CLEAR_DISARM = 1              # Commander disarmed the flight
uint8 CLEAR_REARM = 2               # the flight was rearmed; a new armed generation
uint8 CLEAR_REBOOT = 3              # a reboot ends the record by ending the process that holds it
uint8 CLEAR_SESSION_MISMATCH = 4    # a status naming another flight is held on, not acted on
uint8 CLEAR_LEFT_PHASE5 = 5         # a status naming this flight says its rollout session has ended
uint8 CLEAR_SESSION_ENDED = 6       # the landing session closed while the flight was still on ground
uint8 clear_reason
char[24] clear_reason_token # [-] the stable snake_case name of `clear_reason`; never empty

bool accepted                # a Phase 5 session is admitted for this flight
bool suppress_landing_disarm # the landing auto-disarm is held off this cycle
bool disarm_authorized       # the approval this cycle: a fresh, bound, in-session `disarm_ready`
bool alarm                   # Commander's own alarm: a live session the rollout cannot be accounted for
bool approval_bound          # the approval named the transaction and arm cycle this side installed
bool stop_evidence_valid     # the stop was re-validated here, not taken from the publisher's summary
bool transaction_refused     # an admissible request named a release this side has not installed

# --- the binding the hold is held under ---------------------------------------------------------
#
# Every field is Commander's own: the identity is the one it paired with the record it accepted (or,
# before it accepted anything, the flight an independent topic names), and the transaction and
# generation are the ones it admitted. Nothing here is read back off the message that is being
# judged, so holding the two against each other proves something.

uint64 px4_boot_nonce   # boot identity the accepted session belongs to; 0 when nothing is admitted
uint64 armed_session_id # armed-session identity the accepted session belongs to; 0 when nothing is
uint64 transaction_id   # the release transaction this side admitted; 0 when none is installed
uint32 transaction_attempt # which attempt the installed transaction is, so a later one is orderable
uint64 armed_generation # Commander's own arm-cycle count at the moment it accepted
uint64 accepted_us      # [us] when the session was admitted; 0 when it never was

# --- what actually happened ---------------------------------------------------------------------
#
# Written at the call site that performs the disarm, and only there. `disarm_executed` is latched for
# the session rather than being a one-cycle pulse, because the disarm ends the session that would
# otherwise report it: a reader that arrived a cycle late would find the topic already reporting
# `STATE_CLEARED`/`CLEAR_DISARM` and no way to tell a Phase 5 stop-verified disarm from any other.

bool disarm_executed           # a Phase 5-authorized landing disarm was actually performed
uint64 disarm_timestamp        # [us] the cycle the disarm was performed on; 0 when it was not
uint8 ARM_DISARM_REASON_STICK_GESTURE = 1
uint8 ARM_DISARM_REASON_RC_SWITCH = 2
uint8 ARM_DISARM_REASON_COMMAND_INTERNAL = 3
uint8 ARM_DISARM_REASON_COMMAND_EXTERNAL = 4
uint8 ARM_DISARM_REASON_MISSION_START = 5
uint8 ARM_DISARM_REASON_LANDING = 6
uint8 ARM_DISARM_REASON_PREFLIGHT_INACTION = 7
uint8 ARM_DISARM_REASON_KILL_SWITCH = 8
uint8 ARM_DISARM_REASON_RC_BUTTON = 13
uint8 ARM_DISARM_REASON_FAILSAFE = 14
uint8 disarm_reason            # mirrors `vehicle_status`'s ARM_DISARM_REASON_*; 0 when none
char[40] disarm_reason_token # [-] [@invalid empty when disarm_reason == 0]
uint8 TRANSITION_NONE = 0      # no disarm has been performed in this session
uint8 TRANSITION_PHASE5_STOP = 1 # a Phase 5 stop-verified disarm: the approval above was acted on
uint8 TRANSITION_NATIVE = 2    # a disarm that did not come from the Phase 5 approval
uint8 disarm_transition        # which path performed it, so the two are never conflated
