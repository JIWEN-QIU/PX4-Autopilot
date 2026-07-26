# Phase 3 status emitted by the PX4-owned Ground Alignment state machine.
# It is the handshake source for px4_boot_nonce and PX4-relative heading age.

uint64 timestamp # [us] PX4 hrt publication time
uint64 px4_boot_nonce # Per-boot nonce; changes after every PX4 reboot
uint64 accepted_sender_session_id
uint64 accepted_sequence
uint64 vehicle_heading_timestamp # [us] PX4 hrt timestamp of vehicle_heading_rad_ned

float32 vehicle_heading_rad_ned # [rad] PX4 NED heading used by the Semantic Adapter handshake

uint8 PROTOCOL_VERSION = 1
uint8 protocol_version

uint8 ACK_NONE = 0
uint8 ACK_ACCEPTED = 1
uint8 ACK_REJECTED = 2
uint8 acknowledgment

uint8 STATE_DISABLED = 0
uint8 STATE_WAIT = 1
uint8 STATE_ACTIVE = 2
uint8 STATE_ABORTED = 3
uint8 STATE_THROTTLE_RAMP = 4
uint8 state

uint8 REASON_NONE = 0
uint8 REASON_GATE_DISABLED = 1
uint8 REASON_NOT_ON_GROUND = 2
uint8 REASON_HEALTH_LOST = 3
uint8 REASON_GROUND_SPEED_LIMIT = 4
uint8 REASON_REQUEST_INVALID = 5
uint8 REASON_REQUEST_EXPIRED = 6
uint8 REASON_HANDOFF_COMPLETE = 7
uint8 reason

bool handoff_eligible
