uint64 timestamp # time since system start (microseconds)
uint64 px4_boot_nonce
uint64 sender_session_id
uint64 sequence
uint64 vehicle_heading_timestamp
float32 target_ground_heading_rad_ned
uint32 relative_ttl_us
uint8 protocol_version
uint8 semantic_reference
uint8 sign_declaration
uint8 lateral_edge_risk
bool edge_recovery_authorized
bool requested_authorization
bool visual_aligned_candidate
uint8 source_system
uint8 source_component
uint8 diagnostic_reason

uint8 PROTOCOL_VERSION = 1
uint8 SEMANTIC_REFERENCE_PX4_NED_GROUND_HEADING = 1
uint8 SIGN_DECLARATION_CALIBRATED = 1
uint8 LATERAL_EDGE_RISK_NONE = 0
uint8 LATERAL_EDGE_RISK_CAUTION = 1
uint8 LATERAL_EDGE_RISK_HIGH = 2
uint8 LATERAL_EDGE_RISK_UNKNOWN = 3
