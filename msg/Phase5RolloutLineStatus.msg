# Diagnostics for the PX4-only locked rollout line; never a control input.
uint64 timestamp
uint64 armed_session_id
uint64 px4_boot_nonce
uint8 PROTOCOL_VERSION = 1
uint8 protocol_version
bool enabled
bool valid
bool stopped
uint8 reason # 0 not ready, 1 tracking, 2 stopped, 3 stale, 4 invalid
float32 cross_track_m
float32 cross_speed_m_s
float32 heading_rad_ned
float32 lookahead_m
