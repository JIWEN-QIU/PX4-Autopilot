# Phase 5 effective landing target and its provenance.
#
# The operator-visible record of the one thing Phase 5 changes about a mission: which effective
# loiter centre, tangent exit and nominal LAND target the uploaded LOITER_TO_ALT -> LAND pair was
# turned into, and -- when it was refused -- why.
#
# Published by the navigator from the same `Phase5LandingPlan::build()` call whose overlay rewrites
# the mission items the position setpoints are made from, so what this topic reports and what the
# vehicle flies cannot come from two different derivations.
#
# Validity: `valid` is true when the derivation accepted *and* the overlay applied. On any refusal it
# is false, `reason` names the first failed check, and every effective target below is NaN. A
# consumer must treat `valid == false` as "no effective target exists", never as "unchanged".
#
# `valid` says nothing about permission. With the feature disabled the plan is still derived and
# published -- `valid` can be true with a fully populated geometry, so the flight can be inspected on
# the ground -- and nothing derived here reaches a mission item, because both consumers require
# `enabled` as well. Read the two together: `enabled` and `valid` true means the effective targets are
# the ones being flown; `enabled` false means the upload is.
#
# `reason` is meaningful only when `enabled` is true. It names why an opted-in derivation refused;
# with the feature off nothing was refused and it reads REASON_NONE.
#
# Provenance: the original uploaded targets are reported alongside the effective ones so an operator
# can see whether the geometry moved them, and `loiter_moved` / `land_moved` say so directly. The
# uploaded radius, orbit direction, altitudes, mission indices and every unrelated mission item are
# preserved -- this topic carries the values that were preserved so that can be checked, not changed.
#
# Two consumers act on this topic, one on the ground and one in the air, and both read `enabled` and
# `valid` together:
#
#   * the ground-release gate in fw_mode_manager, which holds the takeoff roll while an opted-in
#     mission has no validated geometry yet;
#   * the navigator's own mission-item boundary, which flies the uploaded landing pattern only when
#     the feature is off or no pattern was uploaded, and otherwise holds rather than fly a refused
#     one.
#
# Neither of them computes a target. This topic commands nothing: it carries no setpoint and no
# throttle, and no consumer may turn anything on it back into a landing target of its own.

uint64 timestamp # [us] PX4 hrt publication time

# 2 since the local pair below stopped being unconditionally the derivation's own frame: it now
# carries the frame it is in, and a reader of version 1 would take a reprojected pair for a derived
# one. The effective WGS84 targets are unchanged in meaning, and a version 1 consumer that only reads
# those reads the same values.
uint8 PROTOCOL_VERSION = 2
uint8 protocol_version

uint8 REASON_NONE = 0
# 1..33 are LandingGeometry::Reason, 64..70 are Phase5MissionOverlay::Reason and 96..98 are
# Phase5LandingPlan::Reason. `reason_token` is the same refusal as its stable snake_case name, so a
# consumer that only logs strings does not need the enum table to read it.
uint8 reason
char[40] reason_token # [-] [@invalid empty when reason == 0] the stable snake_case name of `reason`

# The feature is on for this vehicle (`P5G_EN`). When false the plan is still derived and published
# so the geometry can be inspected on the ground, but nothing is inhibited and nothing is written:
# off means the uploaded mission is flown exactly as it was uploaded.
bool enabled

# The uploaded mission carries a LOITER_TO_ALT immediately followed by a LAND item. False means
# there is no Phase 5 landing pattern at all, which is reported rather than treated as a fault.
bool pattern_present

# The derivation accepted and the overlay applied, so a coherent effective target was derived below.
# This is a fact about the inputs, not a permission: a target reaches a mission item only when
# `enabled` is also true, and `enabled` false with `valid` true is the normal state of a vehicle that
# has not opted in -- inspectable, and flying its upload unchanged. Read `enabled` and `valid`
# together, and read `reason` only when `enabled` is true: a refusal there, an absence of an opt-in
# here.
bool valid

# True once this plan has been frozen for the current armed session. A locked plan is not
# re-derived, so a capture that ages out of its input TTL after release cannot turn a released
# geometry into a refusal in flight.
bool locked

# The flight this verdict was derived for, carried on refusals as well as acceptances so a consumer
# can tell a verdict about the flight in front of it from one left over from the flight before. All
# three, plus `mission_id`, have to match before a cached verdict may be used again.
uint64 armed_session_id # identity of the armed session this plan was derived for
uint64 px4_boot_nonce # PX4 boot identity the session record carried
uint64 handoff_timestamp # [us] the accepted Phase 3 handoff cycle the captures belong to
uint32 mission_id # uploaded mission this plan was derived for; a re-upload changes it in-session

int32 loiter_index # uploaded LOITER_TO_ALT mission index, -1 when unavailable
int32 land_index # uploaded LAND mission index, -1 when unavailable

# The uploaded targets, as the operator sent them (WGS84).
float64 uploaded_loiter_latitude_deg
float64 uploaded_loiter_longitude_deg
float64 uploaded_land_latitude_deg
float64 uploaded_land_longitude_deg

# The effective targets the mission items were rewritten to (WGS84). NaN when `valid` is false.
float64 effective_loiter_latitude_deg # C, the effective loiter centre
float64 effective_loiter_longitude_deg
float64 effective_tangent_latitude_deg # T, the approach entrance / loiter tangent exit
float64 effective_tangent_longitude_deg
float64 effective_land_latitude_deg # F, the nominal LAND target
float64 effective_land_longitude_deg

# The same three points, metres North / East, in whichever estimation frame `local_frame` names at
# the bottom of this block.
#
# The accepted targets are held in WGS84 above, which is frame-independent, and the plan is not
# re-derived once it is locked. A later estimator local-origin refresh therefore cannot move them --
# but it does move their *local* expression, and a pair carried over from the derivation's frame
# would name a point the vehicle is no longer flying to. So a refresh reprojects these three from the
# accepted WGS84 targets under the refreshed origin, and `local_frame` is what says which of the two
# a consumer is holding. It is the only safe assumption about these six numbers:
#
#   * LOCAL_FRAME_CAPTURED -- the session record reports no refresh. These are the pairs the
#     derivation produced, in the frame the captures were taken in.
#   * LOCAL_FRAME_REFRESHED -- the record reports a refresh and its origin was usable. These are the
#     accepted WGS84 targets projected into that later frame: the same physical points as the
#     derivation's pairs, and different numbers because the frame moved.
#   * LOCAL_FRAME_UNAVAILABLE -- the record reports a refresh whose origin could not be projected
#     with, so the target did not move but this topic cannot say where it is locally. All six values
#     are NaN. It does not mean "no refresh", and a consumer must not fall back to a pair from
#     another frame on it.
#
# `origin_refresh_count` is the record's own counter for the refresh these pairs belong to, so one
# refreshed frame is distinguishable from the next.
uint8 LOCAL_FRAME_CAPTURED = 0
uint8 LOCAL_FRAME_REFRESHED = 1
uint8 LOCAL_FRAME_UNAVAILABLE = 2
uint8 local_frame
uint32 origin_refresh_count

float32 tangent_north_m
float32 tangent_east_m
float32 loiter_center_north_m
float32 loiter_center_east_m
float32 land_north_m
float32 land_east_m

bool loiter_moved # the effective loiter centre differs from the uploaded one
bool land_moved # the effective LAND target differs from the uploaded one

# Preserved uploads, carried through unchanged so this topic can be checked against the mission.
float32 loiter_radius_m # signed: positive clockwise, negative counter-clockwise
bool loiter_counter_clockwise
float32 loiter_altitude_m # [m] AMSL, as derived after the home-relative conversion
float32 land_altitude_m # [m] AMSL
bool loiter_exit_xtrack
bool force_heading

# Derived quantities, for inspection. NaN when `valid` is false.
float32 approach_length_m # L, loiter tangent exit to the nominal LAND target
float32 approach_height_m # H, loiter altitude above the LAND altitude
float32 glideslope_ratio # H / L, the slope PX4 will actually fly
float32 approach_bearing_deg # the final approach course, true degrees
float32 course_error_deg # the WGS84 round trip's course error, convergence removed
float32 runway_heading_error_deg # handoff heading less the runway length axis, wrapped
float32 rollout_available_m # runway remaining beyond the nominal LAND target
