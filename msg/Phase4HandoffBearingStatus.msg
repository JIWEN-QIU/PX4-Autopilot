# PX4-only, log-only record of the P4 completed-handoff bearing selector.
# This topic is emitted after RunwayTakeoff::update() and has no subscriber in
# the control path.

uint64 timestamp # [us] PX4 hrt publication time

uint8 PROTOCOL_VERSION = 1
uint8 protocol_version

uint8 SOURCE_STOCK = 0
uint8 SOURCE_COMPLETED_HANDOFF = 1
uint8 source

uint8 post_update_runway_takeoff_state
float32 selected_bearing_rad_ned # [rad]

bool completed_handoff_valid
uint64 completed_handoff_timestamp # [us]
uint64 px4_boot_nonce
uint64 accepted_sender_session_id
uint64 accepted_sequence
float32 completed_handoff_heading_rad_ned # [rad]
