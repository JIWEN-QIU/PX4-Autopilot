/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
#pragma once

// Phase 5 landing-geometry derivation.
//
// This type answers one question: *given where the vehicle actually was before Arm (A), where and
// pointing which way it was at the accepted Phase 3 handoff (P, psi), and the landing pattern the
// operator uploaded, what effective native PX4 loiter / tangent-exit / approach / LAND sequence
// reproduces the handoff runway heading?*
//
// The construction is fixed by the approved Ralplan plan, step 3, in one local North-East frame:
//
//     d = (d_N, d_E) = (cos psi, sin psi)   unit approach direction
//     t = (P - A) . d                       along-track distance of A behind P
//     F = P - t * d                         nominal LAND target: perpendicular projection of A
//     T = F - L * d                         approach entrance = the loiter tangent exit
//     n = (-d_E, d_N)                       d rotated +90 deg in bearing, right of the approach
//     C = T + s * R * n                     loiter centre, s = +1 clockwise / -1 counter-clockwise
//
// The frame is (North, East) metres, matching PX4's local x = north / y = east, so a compass
// bearing is `atan2(East, North)`. The plan writes `d = (cos psi, sin psi)` and `n = (-d_E, d_N)`,
// which is self-consistent only under that ordering; read as (East, North) every sign below flips.
//
// `C = T + s R n` is not a convention chosen here: it is the only pairing that reproduces the
// tangent point PX4 computes in `MissionBlock::is_mission_item_reached_or_completed()`
// (`navigator/mission_block.cpp`), which places the exit at `bearing(C -> F) + acos(R / |C-F|)` for
// a counter-clockwise orbit and minus that angle for a clockwise one, at distance R from C. Both
// forms were checked to agree over cardinal, oblique and wrapped headings, both orbit directions
// and a range of radii and approach lengths; `nativeTangentPoint()` below is the native formula
// itself, re-run as a self-check on every successful derivation.
//
// Two uploaded fields must be set or the derived tangent is not what PX4 flies, and both are
// rejections rather than silent repairs:
//
//   * `loiter_exit_xtrack` (MAVLink param4 > 0). This is the branch guard around the whole tangent
//     rewrite. Without it `curr_sp` keeps the orbit centre as the setpoint preceding LAND, so T is
//     never used and the vehicle flies an approach from the wrong place.
//   * `force_heading` (MAVLink param1 > 0). `enforce_exit_course` in the same function requires
//     `_mission_item.force_heading || nav_cmd == NAV_CMD_WAYPOINT`; a LOITER_TO_ALT is not a
//     WAYPOINT, so without force_heading the vehicle leaves the orbit the moment the altitude is
//     reached, at whatever phase of the circle it happens to be at, and only then turns toward T.
//     The exit is then phase-arbitrary and the derived tangent no longer describes the flown path.
//
// `L` is derived from the *uploaded* altitudes and PX4's own glide-slope bound, never chosen
// freely: PX4's fixed-wing landing path is the line from `pos_sp_triplet.previous` (= T) to the
// LAND point (= F), so the flown glide slope is H / L with H = loiter altitude - LAND altitude.
// `FixedWingModeManager::initializeAutoLanding()` silently *shortens* the approach when
// H / L exceeds `tan(FW_LND_ANG)`, which would drag the approach entrance away from T and break the
// tangent alignment, so L is computed to sit inside that bound by a documented margin rather than
// exactly on it. The navigator's upload-time gate (`MissionFeasibility/FeasibilityChecker.cpp`)
// allows the looser `tan(FW_LND_ANG + 0.1 deg)` and computes exactly `L = sqrt(|C-F|^2 - R^2)`,
// which this mirrors; the tighter mode-manager bound is used because it is the one that clamps at
// runtime. `FW_LND_ANG` is a parameter, not a default: the caller supplies the live value and it is
// validated against the parameter's own documented range before use.
//
// Everything is fail-closed. A rejected derivation leaves every geometric output NaN and every
// mission index -1, so a caller that ignores `valid` still cannot inject a target. `reason` is the
// *first* failed check, because a later symptom must not overwrite the cause an operator needs to
// see. `reasonToken()` is the stable snake_case token an operator-facing status surface carries;
// `reasonText()` is the sentence that goes with it.
//
// Deliberately free of PX4 headers, like `LandingSession`: no uORB, no hrt, no geo.h. `geo.h`
// transitively includes `px4_platform_common/defines.h`, which includes the *generated*
// `px4_boardconfig.h`, so a type that included it could not be compiled on the host. The two WGS84
// helpers below therefore mirror `MapProjection::reproject()`, `get_bearing_to_next_waypoint()` and
// `get_distance_to_next_waypoint()` from `lib/geo/geo.cpp` rather than calling them, exactly as
// `LandingSession::projectToLocal()` mirrors `MapProjection::project()`. Those functions are
// azimuthal equidistant and haversine respectively, not equirectangular, whatever an earlier
// comment in `LandingSession.h` may say -- the code is authoritative and this mirrors the code.
//
// Scope: this type derives and validates geometry. It owns no rollout, disarm, throttle, centerline
// or visual control behaviour, and it never commands anything. The rollout quantity below is a
// runway *length* check, not rollout control.

#include <cmath>
#include <cstdint>

#include "LandingSession.h"

namespace runwaytakeoff
{

class LandingGeometry
{
public:
	// Bounded along-heading estimator jitter; never substitutes a positive separation.
	static constexpr double kProjectionNegativeToleranceM = 0.10;

	enum Reason : uint8_t {
		REASON_NONE = 0,

		// --- Session, input and frame validity -------------------------------------------------
		REASON_SESSION_INVALID = 1,              // the landing-session record is not usable
		REASON_PRE_ARM_CAPTURE_INVALID = 2,      // no usable pre-Arm estimate was captured
		REASON_HANDOFF_CAPTURE_INVALID = 3,      // no usable handoff estimate was captured
		REASON_ORIGIN_MISMATCH = 4,              // the captures are not in one consistent frame
		REASON_NON_FINITE_INPUT = 5,             // a required input is not finite
		REASON_HEADING_INVALID = 6,              // the handoff heading is not finite
		REASON_INPUT_STALE = 7,                  // the handoff capture has aged past the input TTL

		// --- Projection of A onto the reverse handoff heading ----------------------------------
		REASON_PROJECTION_NOT_BACKWARD = 8,      // t < -0.10 m: beyond the allowed near-zero jitter
		REASON_PROJECTION_TOO_SHORT = 9,         // t below the configured minimum separation

		// --- Uploaded landing pattern ----------------------------------------------------------
		REASON_PATTERN_ABSENT = 10,              // no usable uploaded loiter -> LAND pair
		REASON_MISSION_INDEX_INVALID = 11,       // LAND does not immediately follow the loiter item
		REASON_PREDECESSOR_UNSUPPORTED = 12,     // LAND's predecessor is not a LOITER_TO_ALT
		REASON_LOITER_EXIT_XTRACK_DISABLED = 13, // param4 <= 0: PX4 would keep the orbit centre as T
		REASON_FORCE_HEADING_DISABLED = 14,      // param1 <= 0: PX4 would exit the orbit at an arbitrary phase
		REASON_LOITER_RADIUS_INVALID = 15,       // the uploaded radius is not finite and non-zero
		REASON_APPROACH_ALTITUDE_INVALID = 16,   // the loiter item is not finite above the LAND item
		REASON_GLIDE_SLOPE_INVALID = 17,         // the glide-slope bound is unusable
		REASON_APPROACH_DISTANCE_UNAVAILABLE = 18, // the derived approach length exceeds what is available
		REASON_TANGENT_DEGENERATE = 19,          // the tangent point is not finite
		REASON_EXIT_COURSE_UNREACHABLE = 20,     // |C-F| <= 1.05 R: PX4 cannot enforce the exit course

		// --- Runway rectangle and rollout length -----------------------------------------------
		REASON_RUNWAY_GEOMETRY_ABSENT = 21,      // no rectangular-runway geometry was supplied
		REASON_RUNWAY_GEOMETRY_INVALID = 22,     // the supplied rectangle is not finite and well formed
		REASON_RUNWAY_MARGIN_INVALID = 23,       // the supplied margins or rollout need are unusable
		REASON_RUNWAY_HEADING_INCOMPATIBLE = 24, // the handoff heading is not parallel to the runway
		REASON_PRE_ARM_OUTSIDE_RUNWAY = 25,      // the pre-Arm position is outside the runway rectangle
		REASON_HANDOFF_OUTSIDE_RUNWAY = 26,      // the handoff position is outside the runway rectangle
		REASON_LAND_TARGET_OUTSIDE_RUNWAY = 27,  // the nominal LAND target is outside the runway rectangle
		REASON_INSUFFICIENT_ROLLOUT_DISTANCE = 28, // too little runway remains beyond F

		// --- Terrain and obstacle clearance ----------------------------------------------------
		REASON_CLEARANCE_ABSENT = 29,            // no terrain/obstacle clearance declaration was supplied
		REASON_CLEARANCE_INVALID = 30,           // the declaration is not finite and well formed
		REASON_CLEARANCE_VIOLATED = 31,          // the glide path does not clear the declared high point

		// --- Self-checks -----------------------------------------------------------------------
		REASON_COURSE_MISMATCH = 32,             // the approach course disagrees with the handoff yaw
		REASON_TANGENT_INCONSISTENT = 33,        // the native tangent mirror does not reproduce T
	};

	// One point in the local North-East frame, metres. North is +x and East is +y, matching PX4's
	// local position convention, so a compass bearing is atan2(East, North).
	struct Vec2 {
		double north_m{NAN};
		double east_m{NAN};
	};

	// The two PX4-estimated captures this derivation consumes. `pre_arm` is A, `handoff` is P, and
	// `handoff_heading_rad` is psi in radians clockwise from North (NED yaw), as the accepted
	// Phase 3 handoff reported it. Each capture carries its own estimator frame, so the mapping
	// from a `LandingSession::Record` is deliberately explicit rather than implicit: whoever
	// adapts the record picks the captured or the refreshed local pair and the origin that goes
	// with it, and this type checks that the two choices are consistent.
	struct Session {
		bool valid{false};
		uint64_t px4_boot_nonce{0};    // PX4 boot identity; 0 means the session is not attestable
		uint64_t armed_session_id{0};  // armed-session identity; 0 means the session is not attestable
		LandingSession::Sample pre_arm{};
		LandingSession::Sample handoff{};
		double handoff_heading_rad{NAN};
	};

	// The uploaded landing pattern, as the operator sent it. Radius, altitudes, indices and both
	// flags are carried through to the result unchanged; nothing here is adjusted to make a
	// solution exist.
	struct UploadedPattern {
		bool valid{false};
		int loiter_index{-1};
		int land_index{-1};
		bool predecessor_is_loiter_to_alt{false};
		// Signed MAVLink LOITER_TO_ALT radius (param2): positive is clockwise, negative is
		// counter-clockwise. PX4 reads the direction from this sign, not from a separate field
		// (`mission_block.cpp` sets `loiter_direction_counter_clockwise = item.loiter_radius < 0`).
		double loiter_radius_m{NAN};
		// MAVLink param4 > 0, the branch guard around the tangent rewrite.
		bool loiter_exit_xtrack{false};
		// MAVLink param1 > 0, required for `enforce_exit_course` on a LOITER_TO_ALT.
		bool force_heading{false};
		// Both altitudes on the same datum. The LAND item must be strictly below the loiter item,
		// which is the navigator's own upload-time condition ("the approach waypoint must be above
		// the landing point") and is checked here in the same form.
		double loiter_altitude_m{NAN};
		double land_altitude_m{NAN};
	};

	// The runway as a rectangle: centre anchor, the true heading of its +length direction, and its
	// size. This is a *declared scenario input*. Nothing in this repository is a machine-readable
	// runway rectangle -- the Gazebo world's runway is visual-only geometry with no collision and no
	// georeference -- so the derivation never substitutes one: an absent or partial rectangle is a
	// rejection, never a default.
	struct Runway {
		bool valid{false};
		double anchor_latitude_deg{NAN};   // centre of the rectangle
		double anchor_longitude_deg{NAN};
		double heading_deg{NAN};           // true heading of the +length direction
		double length_m{NAN};
		double width_m{NAN};
		double lateral_margin_m{NAN};      // kept clear on each side
		double longitudinal_margin_m{NAN}; // kept clear at each end, and again beyond F for rollout
		double required_rollout_m{NAN};    // runway length the rollout needs beyond F
	};

	// Declared terrain and obstacle clearance under the approach corridor. A single high point is
	// declared rather than a terrain model, because the repository holds no terrain data and
	// inventing a profile would be fabrication; an obstacle is simply a high point under the
	// corridor and is covered by the same number. `touchdown_zone_m` is excluded from the high point
	// because the ground at the landing target is at runway elevation by definition, so a corridor
	// high point measured all the way to F could never clear. It is measured back from F along the
	// approach course.
	struct Clearance {
		bool valid{false};
		double max_corridor_elevation_m{NAN}; // AMSL, highest terrain or obstacle under the corridor
		double touchdown_zone_m{NAN};         // corridor length excluded, back from F
		double required_clearance_m{NAN};     // height the glide path must keep above the high point
	};

	// Engineering tolerances and margins. Every value here is a documented choice, exercised by
	// `test/phase5_landing_geometry_snapshot_test.py`; none of them is an uploaded value, and none
	// of them is ever used to relax a bound PX4 itself enforces.
	struct Limits {
		// t must be at least this, so F is a real projection rather than a coincidence at P. The
		// reviewed precedent for a release-to-projection separation of this order is the Phase 4
		// fixture manifest's minimum_horizontal_separation_m.
		double minimum_separation_m{1.0};
		// Slack when comparing the derived approach course against the handoff yaw after a WGS84
		// round trip. That comparison removes the frame's own meridian convergence first (see
		// `Result::meridian_convergence_rad`), because convergence is a property of the projection
		// rather than a geometry error. What is left is the distortion of the azimuthal-equidistant
		// frame plus float32 quantisation of the captured local pair. Measured with
		// `outputs/phase5_g003_evidence/course_residual_scaling_probe.cpp` over a 24-heading sweep at
		// mid-latitude, both near the typical operating point and near the accepted maximum:
		//   L = 1270.6 m  ->  1.72e-8 rad
		//   L = 9910.8 m  ->  6.56e-7 rad
		// ~1.8th power of L, i.e. steeply superlinear, so the bound has to be sized at the far end.
		// 1e-5 rad, about 0.0006 deg, is that with an order of headroom at the maximum and three
		// orders at a typical approach, and is ~1/3500 of the 2 deg acquire/enter band the vision
		// controller steers to. The test module asserts the measured residual against this bound
		// rather than restating it.
		double course_tolerance_rad{1.0e-5};
		// Slack when checking that a capture's local pair and its WGS84 pair describe the same point
		// under the capture's own declared origin. A mismatched frame shows up as metres, so this is
		// generous on purpose: it is a frame check, not a precision check.
		double frame_consistency_tolerance_m{1.0e-2};
		// `FW_LND_ANG` is backed off by this much before L is derived, so the derived slope sits
		// inside the bound rather than exactly on it, where float rounding could tip PX4's own
		// strict `>` comparison and trigger its silent approach shortening. The navigator's
		// upload-time gate carries an equivalent +0.1 deg buffer for the same reason.
		double glide_slope_margin_deg{0.5};
		// PX4 enforces the loiter exit course only while |C-F| exceeds this multiple of the radius
		// (`navigator/mission_block.cpp`); at or below it the check is skipped and the exit becomes
		// phase-arbitrary.
		double exit_course_radius_factor{1.05};
		// Five degrees. The operator's stated assumption is that the handoff heading is
		// approximately parallel to the runway's length axis; this is how approximately, and it is
		// validated at runtime rather than assumed.
		double runway_heading_tolerance_rad{0.08726646259971647};
		// Longest approach the declared scenario can host. T further back than this has nowhere to
		// go, which is how "insufficient approach distance" is decided.
		double maximum_approach_length_m{10000.0};
		// Live value of the `FW_LND_ANG` parameter. No default: the caller must supply the value the
		// vehicle is actually flying, or the glide-slope bound would silently disagree with the
		// airframe. Validated against the parameter's own documented range, 1.0 to 45.0 deg.
		double fw_lnd_ang_deg{NAN};
		// The handoff capture must be no older than this when the derivation runs.
		uint64_t input_ttl_us{1'000'000};
	};

	// The derivation result. On rejection `valid` is false, `reason` names the first failed check,
	// and every geometric output is NaN with every index -1, so a caller that ignores `valid`
	// cannot inject a target.
	struct Result {
		bool valid{false};
		uint8_t reason{REASON_NONE};

		// Derived geometry, local North-East metres.
		double along_track_m{NAN};          // t
		double perpendicular_offset_m{NAN}; // (A - F) . d, an invariant, expected to be ~0
		Vec2 land_local{};                  // F, the nominal LAND target
		Vec2 tangent_local{};               // T, the approach entrance / loiter tangent exit
		Vec2 loiter_center_local{};         // C

		// Derived scalars.
		double approach_length_m{NAN};      // L
		double approach_height_m{NAN};      // H, preserved loiter altitude above the LAND altitude
		double loiter_range_m{NAN};         // |C - F|
		double glide_slope{NAN};            // H / L, the slope PX4 will actually fly
		double approach_bearing_rad{NAN};   // psi, the final approach course
		// The local frame used here is azimuthal equidistant about the estimator origin, so its
		// grid north is true north only on the origin meridian. Away from it the grid is rotated by
		// the meridian convergence, about delta-longitude * sin(latitude) -- a real rotation of the
		// frame, not an error in the construction. A course that is exactly psi in the grid is
		// therefore off psi in true heading by this much, and it is removed before the course is
		// compared against the handoff yaw. Bounded by the runway half width, so at tens of metres
		// of lateral offset it is a few 1e-7 rad.
		double meridian_convergence_rad{NAN};
		double course_error_rad{NAN};       // bearing(T -> F) after a WGS84 round trip, less psi and convergence
		double runway_heading_error_rad{NAN}; // wrapped psi minus the runway length axis, nearest of the two
		double loiter_radius_m{NAN};        // R, preserved magnitude of the uploaded radius
		bool loiter_counter_clockwise{false};
		double rollout_available_m{NAN};    // runway remaining from F along d, to the rectangle edge

		// Effective WGS84 targets, for the mission-item boundary that injects them.
		double land_latitude_deg{NAN};
		double land_longitude_deg{NAN};
		double tangent_latitude_deg{NAN};
		double tangent_longitude_deg{NAN};
		double loiter_center_latitude_deg{NAN};
		double loiter_center_longitude_deg{NAN};

		// Preserved uploaded values, carried through untouched.
		int loiter_index{-1};
		int land_index{-1};
		double preserved_loiter_radius_m{NAN};
		double preserved_loiter_altitude_m{NAN};
		double preserved_land_altitude_m{NAN};
		bool loiter_exit_xtrack{false};
		bool force_heading{false};
	};

	// Derive and validate the effective landing geometry. `now_us` is the current PX4 clock, used
	// only to age the handoff capture against `limits.input_ttl_us`.
	static Result derive(const Session &session, const UploadedPattern &pattern, const Runway &runway,
			     const Clearance &clearance, const Limits &limits, uint64_t now_us);

	// The stable snake_case token an operator-facing status surface carries for `reason`.
	static const char *reasonToken(uint8_t reason);

	// The operator-readable sentence for `reason`. Never empty, and distinct per reason.
	static const char *reasonText(uint8_t reason);

	// Inverse of `LandingSession::projectToLocal()`, mirroring `MapProjection::reproject()`:
	// azimuthal equidistant about the origin. Used both to produce the injectable WGS84 targets and
	// to check that a capture's local and WGS84 pairs describe the same point.
	static void reprojectToGlobal(const LandingSession::Origin &origin, double north_m, double east_m,
				      double &latitude_deg, double &longitude_deg);

	// PX4's own tangent point for a validated orbit, computed exactly as
	// `MissionBlock::is_mission_item_reached_or_completed()` does: bearing from the orbit centre to
	// the LAND point, advanced by `acos(R / range)` for a counter-clockwise orbit and retarded by
	// that angle for a clockwise one, then a point at distance R along that bearing. Exposed so the
	// derivation can check its closed form against the native formula rather than assert it.
	static Vec2 nativeTangentPoint(const Vec2 &loiter_center, const Vec2 &land_point, double radius_m,
				       bool counter_clockwise);

	// Great-circle initial bearing, mirroring `get_bearing_to_next_waypoint()`. Radians, clockwise
	// from North.
	static double bearingRad(double from_latitude_deg, double from_longitude_deg, double to_latitude_deg,
				 double to_longitude_deg);

	// Great-circle distance, mirroring `get_distance_to_next_waypoint()`. Metres.
	static double distanceM(double from_latitude_deg, double from_longitude_deg, double to_latitude_deg,
				double to_longitude_deg);

	static constexpr double kRadiusOfEarth = 6371000.0;

private:
	static bool originEquals(const LandingSession::Origin &a, const LandingSession::Origin &b);
	static bool finite(double value);
	static double wrapPi(double angle);
	static double rayExitDistance(const Vec2 &from, const Vec2 &direction, const Vec2 &anchor, double heading_deg,
				      double length_m, double width_m);
	static bool insideRunway(const Vec2 &point, const Vec2 &anchor, double heading_deg, double length_m, double width_m,
				 double lateral_margin_m, double longitudinal_margin_m);
};

} // namespace runwaytakeoff
