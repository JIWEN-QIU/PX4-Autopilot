# Phase 3 semantic request received from the MAVLink Ground Alignment bridge.
# This topic intentionally carries only a PX4-NED ground-heading target.
# Raw image-relative angle fields are not part of this PX4 boundary.

uint64 timestamp # [us] PX4 hrt when the MAVLink receiver accepted this packet
uint64 px4_boot_nonce # Current PX4 boot nonce echoed by the sender
uint64 sender_session_id # Bridge session registered by the PX4-owned state machine
uint64 sequence # Strictly increasing within sender_session_id
uint64 vehicle_heading_timestamp # [us] PX4 hrt timestamp of the heading used by the adapter

float32 target_ground_heading_rad_ned # [rad] target vehicle ground heading in PX4 NED, normalized to (-pi, pi]

uint32 relative_ttl_us # [us] Lifetime measured from timestamp by PX4, never by sender time

uint8 PROTOCOL_VERSION = 1
uint8 protocol_version

uint8 SEMANTIC_REFERENCE_PX4_NED_GROUND_HEADING = 1
uint8 semantic_reference

uint8 SIGN_DECLARATION_CALIBRATED = 1
uint8 sign_declaration

uint8 LATERAL_EDGE_RISK_NONE = 0
uint8 LATERAL_EDGE_RISK_CAUTION = 1
uint8 LATERAL_EDGE_RISK_HIGH = 2
uint8 LATERAL_EDGE_RISK_UNKNOWN = 3
uint8 lateral_edge_risk

bool edge_recovery_authorized # High-risk request may execute only when this semantic authorization is true
bool requested_authorization # Sender intent only; PX4 local authorization remains authoritative
bool visual_aligned_candidate # Candidate only; PX4 owns alignment acceptance and handoff

uint8 source_system # MAVLink source system observed by PX4
uint8 source_component # MAVLink source component observed by PX4
uint8 diagnostic_reason # Bridge diagnostic enum; never an actuator command
