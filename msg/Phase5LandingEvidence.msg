# Phase 5 post-landed rollout evidence, as received from the vision bridge.
#
# This is the Phase 5 counterpart of `GroundAlignmentRequest`, and it is deliberately a separate
# topic rather than a reuse of it. The two carry the same *kind* of thing -- a calibrated PX4 NED
# ground heading with a declared lease -- but they are bound to different things and are read by
# different consumers:
#
#   * `GroundAlignmentRequest` is bound to a PX4 boot nonce and is consumed by the takeoff
#     `GroundAlignment` state machine, which owns the wheel from the alignment gate through the
#     takeoff handoff.
#   * This topic is bound to an *armed flight session* (`flight_session_id`) and is consumed by the
#     post-landed rollout arbitration in `fw_mode_manager`. Nothing in the ground-alignment state
#     machine reads it, and nothing here can reach the takeoff request queue: the two arrive on
#     different MAVLink messages, land on different uORB topics, and are validated against
#     different contracts.
#
# Separating them is what makes the Phase 5 path auditable. A shared topic would mean a Phase 5
# evidence message could be drained by the takeoff state machine, and a takeoff-alignment request
# could be read as post-landed rollout evidence; both are authority transfers the goal's Phase 3
# isolation constraint forbids.
#
# The message carries no image-relative visual angle and no actuator command. The receiver stamps
# `timestamp` with its own hrt receive time; the lease is measured by PX4 from that instant, never
# from a time the sender chose.

uint64 timestamp # [us] PX4 hrt receive time, stamped by the MAVLink receiver

uint8 PROTOCOL_VERSION = 1
uint8 protocol_version

uint64 px4_boot_nonce # PX4 boot identity the evidence was formed under
uint64 flight_session_id # armed-session identity the evidence claims to belong to

# Sender identity and replay protection. `sequence` is strictly increasing within
# `sender_session_id`; a repeat, a reorder or a third value after a session change is refused.
uint64 sender_session_id
uint64 sequence

# The PX4 heading sample the target was derived from, and the target itself. Both are PX4-owned
# quantities: the timestamp is the one PX4 published, and the heading is what the bridge computed
# from it plus its own visual correction.
uint64 vehicle_heading_timestamp
float32 target_ground_heading_rad_ned

# The lease the sender declared, in PX4 microseconds, measured from the receive time above.
uint32 relative_ttl_us

# MAVLink frame identity, for operator-facing diagnostics. Not part of the trust decision: the
# receiver already checked the addressed system/component before publishing.
uint8 source_system
uint8 source_component
