# PX4-owned Phase 5 landing handshake and evidence-admission status.
#
# This topic exists so the vision bridge can speak about *the flight in front of it* rather than
# about a boot. It reports two things that no other topic carries:
#
#   * `landing_eligible` -- PX4's own answer to "may post-landed evidence be formed at all for this
#     flight". It is true only while the vehicle is armed under a live flight session, has actually
#     been airborne since that session began, and PX4 currently reports landed. Requiring the
#     airborne phase is what separates the real landing from the takeoff ground roll: the land
#     detector forces `landed` true through the early takeoff phase, so `landed` alone would offer
#     the whole takeoff roll as a rollout window. Requiring the session is what separates it from a
#     boot: an evidence message that is merely fresh is not evidence about this flight.
#
#   * the admission result -- which sender session PX4 accepted, up to which sequence, and why the
#     last arriving message was refused. Reported rather than inferred, so an operator can tell a
#     bridge that is sending and being refused from one that has gone quiet.
#
# The topic carries no setpoint, target or command. `state` and `acknowledgment` describe PX4's own
# gate, never a heading.

uint64 timestamp # [us] PX4 hrt publication time

uint8 PROTOCOL_VERSION = 1
uint8 protocol_version

uint8 ACK_NONE = 0
uint8 ACK_ACCEPTED = 1
uint8 ACK_REFUSED = 2
uint8 acknowledgment

uint8 STATE_DISABLED = 0   # P5R_EN off: the Phase 5 admission gate is not running
uint8 STATE_WAIT = 1       # enabled, but no flight is eligible for post-landed evidence
uint8 STATE_ACTIVE = 2     # this flight has taken off and is down again
uint8 state

# These codes mirror `runwaytakeoff::Phase5Evidence::Reason` value for value; a drift between the
# two would make PX4 report a refusal an operator decodes as a different one. Every code here is
# reachable -- a code nothing can produce is a condition the operator is told to look for and can
# never see. There is deliberately no "wrong boot" code: the record's boot identity is the
# arbiter's `session_matches` and the message's is `REASON_BOOT_NONCE`.
uint8 REASON_NONE = 0
uint8 REASON_DISABLED = 1
uint8 REASON_NOT_ARMED = 2
uint8 REASON_SESSION_INVALID = 3
uint8 REASON_NOT_AIRBORNE_YET = 4   # armed, but this flight has not been airborne
uint8 REASON_NOT_LANDED = 5
uint8 REASON_PROTOCOL_VERSION = 6
uint8 REASON_BOOT_NONCE = 7
uint8 REASON_FLIGHT_SESSION = 8
uint8 REASON_SENDER_SESSION = 9
uint8 REASON_SEQUENCE = 10
uint8 REASON_HEADING_TIMESTAMP = 11
uint8 REASON_HEADING_RANGE = 12
uint8 REASON_TTL_RANGE = 13
uint8 REASON_LANDED_STALE = 14 # PX4 reports landed, but the estimate is no longer being produced
uint8 REASON_PRE_ELIGIBILITY = 15 # received before this flight's rollout window opened; names this
                                  # flight, this boot and this sender, and is still not this window's
                                  # message. The window is the flight's, so a bounce does not move it.
uint8 reason

# The PX4 heading sample the bridge is to compute its target from, and the timestamp of the
# attitude sample it was taken from. Both are the quantities the takeoff path steers on -- the same
# `vehicle_attitude` quaternion the Phase 3 handshake reports -- so the two paths cannot disagree
# about which way the aircraft is pointing. A bridge that has no fresh heading timestamp has no
# basis for a target and must withhold evidence rather than send one.
uint64 vehicle_heading_timestamp
float32 vehicle_heading_rad_ned

# PX4's own eligibility answer. See the header comment; this is the field the bridge gates on.
bool landing_eligible

# The accepted sender session and the highest sequence accepted within it. Zero means nothing has
# been accepted yet. A change of `accepted_sender_session_id` restarts `accepted_sequence`.
uint64 accepted_sender_session_id
uint64 accepted_sequence

# The flight this status belongs to, so a consumer can drop a status left over from the flight
# before. `armed_session_id` is zero while disarmed.
uint64 armed_session_id
uint64 px4_boot_nonce
