# PX4-owned Phase 5 landing-session record.
#
# Captures the actual PX4-estimated vehicle position observed while disarmed and freezes it at
# the Arm transition, then extends the same record with the accepted Phase 3 completed-handoff
# position and yaw. The topic exists so that a later Phase 5 geometry consumer never has to
# substitute PX4 Home, the QGC planned home position, or a position sampled after Arm.
#
# Lifetime: the record is owned by fw_mode_manager and is deliberately NOT coupled to
# GroundAlignment's takeoff-only reset. It survives the normal Phase 3 handoff, takeoff and the
# landing mission, and is invalidated by rearm, reboot, manual abort, disarm and any exit from
# the approved Phase 3-to-mission navigation chain (AUTO_TAKEOFF -> AUTO_MISSION).
#
# The captured points are write-once. A later estimator local-origin refresh is reported only as
# a reprojection of the locked WGS84 captures under the new origin; it never replaces a captured
# point. This topic carries no target, setpoint or command of any kind, so a refresh can never
# become new geometry.

uint64 timestamp # [us] PX4 hrt publication time of this record

uint8 PROTOCOL_VERSION = 1
uint8 protocol_version

uint8 STATE_IDLE = 0
uint8 STATE_ARMED = 1
uint8 STATE_HANDOFF_LATCHED = 2
uint8 STATE_INVALID = 3
uint8 state

uint8 REASON_NONE = 0
uint8 REASON_DISARMED = 1
uint8 REASON_REARM = 2
uint8 REASON_REBOOT = 3
uint8 REASON_MANUAL_ABORT = 4
uint8 REASON_CHAIN_EXIT = 5
uint8 REASON_PRE_ARM_CAPTURE_MISSING = 6
uint8 REASON_NON_FINITE = 7
uint8 REASON_STALE_POSITION = 8
uint8 REASON_BOOT_MISMATCH = 9
uint8 REASON_SESSION_MISMATCH = 10
uint8 REASON_ORIGIN_MISMATCH = 11
uint8 REASON_BOOT_IDENTITY_UNAVAILABLE = 12
uint8 REASON_NO_VALID_POSITION = 13
# Why the record is not valid, or why the previous session was closed. STATE_INVALID makes `reason`
# terminal for the armed session it invalidated. STATE_IDLE reports the reason the session closed.
# STATE_ARMED carries REASON_REARM when this is a second or later armed session, so a rearm is
# distinguishable from a first arm without having to compare armed_session_id.
uint8 reason

bool valid # true only while state == STATE_HANDOFF_LATCHED

uint64 px4_boot_nonce # PX4 boot identity the captures were accepted under
uint64 armed_session_id # increments on every disarmed -> armed transition
uint64 arm_timestamp # [us] start of the currently recorded armed session

# Frozen pre-Arm capture: the newest actual estimate the record observed *while disarmed*, never
# Home or planned home, and never the estimate current on the Arm cycle itself — the arm command
# and the estimator publish interleave, so that sample cannot be shown to predate the arming edge.
bool pre_arm_valid
uint64 pre_arm_timestamp # [us] estimator sample time of the frozen capture
float64 pre_arm_latitude_deg
float64 pre_arm_longitude_deg
float32 pre_arm_local_x_m # in the capture origin frame below
float32 pre_arm_local_y_m

# Accepted Phase 3 completed-handoff capture. The position is the estimate of the cycle that
# *accepted* the handoff, not of the later cycle that observes the acceptance, so it describes where
# the vehicle was when the accepted yaw was taken.
bool handoff_valid
uint64 handoff_timestamp # [us] the cycle GroundAlignment latched the completed handoff on
uint64 handoff_px4_boot_nonce
uint64 handoff_sender_session_id
uint64 handoff_sequence
float32 handoff_heading_rad_ned
float64 handoff_latitude_deg
float64 handoff_longitude_deg
float32 handoff_local_x_m # in the capture origin frame below
float32 handoff_local_y_m

# Estimator local-origin identity shared by both captures. An origin change *between* the two
# captures is rejected (REASON_ORIGIN_MISMATCH) rather than silently mixing two local frames.
bool origin_valid
float64 origin_latitude_deg
float64 origin_longitude_deg
uint64 origin_timestamp
uint32 origin_xy_reset_counter

# Post-capture local-origin refresh: reprojection only. The captures above are never rewritten.
uint32 origin_refresh_count
bool refreshed_valid
float64 refreshed_origin_latitude_deg
float64 refreshed_origin_longitude_deg
uint64 refreshed_origin_timestamp
uint32 refreshed_xy_reset_counter
float32 pre_arm_refreshed_local_x_m
float32 pre_arm_refreshed_local_y_m
float32 handoff_refreshed_local_x_m
float32 handoff_refreshed_local_y_m
