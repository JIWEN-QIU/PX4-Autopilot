# Phase 5 landing-fault status: what the vehicle did when the landing geometry it was released on
# stopped being the geometry it can fly.
#
# `phase5_landing_target` reports the derivation -- what the operator's declaration turned the
# uploaded LOITER_TO_ALT -> LAND pair into, or why it was refused. This topic reports the response,
# and the two are deliberately separate surfaces: a refusal on the ground with nothing moving is not
# the same event as a refusal at 40 m on final, and collapsing them would hide which one happened.
#
# Published by the navigator from the same cycle in which it evaluates the fault policy, so what this
# topic reports and what the vehicle was commanded come from one decision. It carries no setpoint and
# commands nothing: it reports a request and, separately, whether the request was observed to take
# effect.
#
# The distinction the whole topic exists for is `issue_command` versus `transition`. A command was
# *asked for* on the cycle where `issue_command` is true; `transition` says whether it was
# *observed* to work. `transition_confirmed` is the only value that means the vehicle actually
# performed the abort. `transition_rejected`, `transition_expired` and -- with `watchdog_unresolved` --
# a request that is still `transition_awaiting` all mean the same thing to an operator: this policy
# did not prevent the descent, and the request must not be read as if it had.
#
# Validity: `fault` is the latch. It is true from the first cycle in which an accepted landing
# geometry was lost until the flight it belongs to ends, whatever the response does afterwards, and
# false for a mission that never carried Phase 5 geometry at all -- that case belongs to the
# navigator's own refusal path and is not a fault here.
#
# `phase` and `action` are frozen at the first fault. A vehicle that has already been sent around
# does not receive a different instruction when its phase later advances, so the action that was
# taken is the action this topic keeps reporting.
#
# `P5G_ABRT_WDOG` is the bounded wait in seconds and is reported as `watchdog_bound_s`. `0` means
# unresolved: no developmental SITL evidence has measured PX4's landing-abort transition latency on
# this airframe, so no bound is asserted and an unobserved transition is reported as unobserved
# rather than aged into an assumed one. `watchdog_unresolved` says so directly.

uint64 timestamp # [us] PX4 hrt publication time

uint8 PROTOCOL_VERSION = 1
uint8 protocol_version

uint8 REASON_NONE = 0
uint8 REASON_SESSION_INVALID = 1
uint8 REASON_SESSION_MISMATCH = 2
uint8 REASON_TARGET_INVALID = 3
uint8 REASON_GEOMETRY_NOT_ACCEPTED = 4
uint8 REASON_UNRESOLVED_WATCHDOG = 5
uint8 REASON_TRANSITION_TIMEOUT = 6
uint8 REASON_TRANSITION_REJECTED = 7
uint8 REASON_MITIGATION_CONFIRMED = 8
uint8 REASON_POINT_OF_NO_RETURN = 9

uint8 PHASE_NONE = 0
uint8 PHASE_ON_GROUND = 1
uint8 PHASE_AIRBORNE = 2
uint8 PHASE_LAND_ACTIVE = 3
uint8 PHASE_FLARING = 4

uint8 ACTION_NONE = 0
uint8 ACTION_INHIBIT_RELEASE = 1
uint8 ACTION_REQUEST_HOLD = 2
uint8 ACTION_REQUEST_GO_AROUND = 3
uint8 ACTION_KEEP_NATIVE_LANDING = 4

uint8 SEVERITY_NONE = 0
uint8 SEVERITY_WARNING = 1
uint8 SEVERITY_CRITICAL = 2

uint8 TRANSITION_IDLE = 0
uint8 TRANSITION_AWAITING = 1
uint8 TRANSITION_CONFIRMED = 2
uint8 TRANSITION_EXPIRED = 3
uint8 TRANSITION_REJECTED = 4

# The accepted landing geometry was lost for this flight. Latched; see the header.
bool fault

# The operator opted in (`P5G_EN`) and the mission carries a LOITER_TO_ALT -> LAND pair. With either
# false there is nothing to fault and every field below is at its neutral value.
bool enabled
bool pattern_present

# An accepted, locked plan exists or existed for this flight. `accepted_ever` true with `fault` true
# is the degradation this policy answers; `accepted_ever` false on the ground is a geometry that has
# not been validated yet, which is a state to pass through rather than a fault.
bool accepted_ever
bool usable_now

uint8 phase
char[16] phase_token # [-] [@invalid empty when phase == 0]
uint8 action
char[24] action_token # [-] [@invalid empty when action == 0]
uint8 severity
char[12] severity_token # [-] [@invalid empty when severity == 0]

# `cause` is why the geometry stopped being usable and never changes for a latched fault. `reason` is
# the current operator-facing state and does change, because "we asked" and "we asked and it timed
# out" are different things to tell an operator.
uint8 cause
char[32] cause_token # [-] [@invalid empty when cause == 0]
uint8 reason
char[32] reason_token # [-] [@invalid empty when reason == 0]

# The response is not protecting the flight and the operator is the remaining layer. True for every
# critical severity, which is every state in which the transition was not observed.
bool operator_required

# Past the flare: the landing is committed and this policy commands nothing further. Note what the
# suppression is and is not -- PX4 refuses every *automatic* abort criterion once `flaring` is set,
# but it exempts `ABORTED_BY_OPERATOR`, which is the criterion `VEHICLE_CMD_DO_GO_AROUND` maps to, so
# a go-around from the operator is still honoured and would reach the same native abort path. That
# exemption is a live option for the person flying; it is not used by this policy, because the
# approved post-flare behaviour is to keep the native landing. Recorded rather than worked around.
bool point_of_no_return

# A command is to be published this cycle for `action`. It says a request is being made, not that it
# works; read it together with `transition`.
bool issue_command
bool retry # ...and it is the one bounded retry rather than the first attempt

uint8 transition
char[16] transition_token # [-] [@invalid empty when transition == 0]
uint8 attempts # commands issued for this fault, 0..2
uint64 elapsed_us # [us] since the current attempt was issued; 0 before the first one

# The bound the wait is under, in seconds, and whether it is resolved at all. `0` with
# `watchdog_unresolved` true means no measured PX4 transition latency is available, so a wait that
# has not been observed to end cannot be assumed to have ended.
float32 watchdog_bound_s
bool watchdog_unresolved

# The clearance above the LAND altitude the hold targets, and the altitudes it was computed from.
# `MIS_LND_ABRT_ALT` for the clearance -- the same native parameter `MissionBase::do_abort_landing()`
# uses -- never a value invented here. NaN when the action does not command a hold.
float32 abort_clearance_m
float32 hold_altitude_m # [m] AMSL the hold was commanded at
float32 land_altitude_m # [m] AMSL the LAND datum the clearance was measured from
bool hold_altitude_datum_available # false when the LAND altitude could not be read; the hold is then
                                   # at or above the vehicle's own altitude and no clearance is claimed

# Commands this policy has published for this fault, across retries. A count, so a consumer can see
# that the bounded retry happened without having to infer it from the transition history.
uint8 command_count

# The flight this verdict belongs to. Carried so a consumer can tell a fault about the flight in
# front of it from one left over from the flight before.
uint64 armed_session_id
uint64 px4_boot_nonce
uint32 mission_id
