uint64 timestamp # time since system start (microseconds)
uint64 px4_boot_nonce
uint64 accepted_sender_session_id
uint64 accepted_sequence
uint64 vehicle_heading_timestamp
float32 vehicle_heading_rad_ned
uint8 protocol_version
uint8 acknowledgment
uint8 state
uint8 reason
bool handoff_eligible

uint8 PROTOCOL_VERSION = 1
uint8 ACK_NONE = 0
uint8 ACK_ACCEPTED = 1
uint8 ACK_REJECTED = 2
uint8 STATE_DISABLED = 0
uint8 STATE_WAIT = 1
uint8 STATE_ACTIVE = 2
uint8 STATE_ABORTED = 3
uint8 STATE_THROTTLE_RAMP = 4
uint8 REASON_NONE = 0
uint8 REASON_GATE_DISABLED = 1
uint8 REASON_NOT_ON_GROUND = 2
uint8 REASON_HEALTH_LOST = 3
uint8 REASON_GROUND_SPEED_LIMIT = 4
uint8 REASON_REQUEST_INVALID = 5
uint8 REASON_REQUEST_EXPIRED = 6
uint8 REASON_HANDOFF_COMPLETE = 7
