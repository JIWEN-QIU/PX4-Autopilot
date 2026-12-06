/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

#include "LandingGeometry.h"

#include <cmath>
#include <cstring>

namespace runwaytakeoff
{
namespace
{
// Local copies of PX4's angle helpers. `math::radians`/`math::degrees` live behind PX4 headers this
// type must not include, so they are mirrored here, exactly as `LandingSession.cpp` does.
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

double radians(double degrees_value) { return degrees_value * (kPi / 180.0); }
double degrees(double radians_value) { return radians_value * (180.0 / kPi); }

// The bit pattern of a double, as an integer. `LandingSession.cpp` uses the same helper for the same
// equality test; see `originEquals` below for why the comparison is exact.
uint64_t bits(double value)
{
	uint64_t pattern{};
	std::memcpy(&pattern, &value, sizeof(pattern));
	return pattern;
}
} // namespace

bool LandingGeometry::originEquals(const LandingSession::Origin &a, const LandingSession::Origin &b)
{
	// Exact comparison, like `LandingSession::originEquals`: these values are stored verbatim from
	// `vehicle_local_position` and never computed, so equality is meaningful. Expressed through
	// `bits()` rather than `==` because the firmware builds with `-Wfloat-equal`, which rejects the
	// direct form; the comparison itself is unchanged.
	return a.valid == b.valid
	       && bits(a.latitude_deg) == bits(b.latitude_deg)
	       && bits(a.longitude_deg) == bits(b.longitude_deg)
	       && a.timestamp == b.timestamp
	       && a.xy_reset_counter == b.xy_reset_counter;
}

bool LandingGeometry::finite(double value)
{
	return std::isfinite(value);
}

double LandingGeometry::wrapPi(double angle)
{
	// [0, 2pi) -> (-pi, pi]. `remainder` is exact for the multiples of pi that the cardinal cases
	// land on, which a `x - 2pi * floor(...)` form is not.
	return std::remainder(angle, kTwoPi);
}

double LandingGeometry::bearingRad(double from_latitude_deg, double from_longitude_deg, double to_latitude_deg,
				   double to_longitude_deg)
{
	// Mirrors `get_bearing_to_next_waypoint()` in `lib/geo/geo.cpp`, kept in double rather than
	// PX4's float: this is a self-check, and being more precise than PX4 in a check whose tolerance
	// already covers PX4's own float rounding is the right direction to err.
	const double from_lat_rad = radians(from_latitude_deg);
	const double to_lat_rad = radians(to_latitude_deg);
	const double cos_to_lat = std::cos(to_lat_rad);
	const double d_lon = radians(to_longitude_deg - from_longitude_deg);

	const double y = std::sin(d_lon) * cos_to_lat;
	const double x = std::cos(from_lat_rad) * std::sin(to_lat_rad)
			 - std::sin(from_lat_rad) * cos_to_lat * std::cos(d_lon);

	return std::atan2(y, x);
}

double LandingGeometry::distanceM(double from_latitude_deg, double from_longitude_deg, double to_latitude_deg,
				  double to_longitude_deg)
{
	// Mirrors `get_distance_to_next_waypoint()` in `lib/geo/geo.cpp` (haversine).
	const double from_lat_rad = radians(from_latitude_deg);
	const double to_lat_rad = radians(to_latitude_deg);
	const double d_lat = to_lat_rad - from_lat_rad;
	const double d_lon = radians(to_longitude_deg - from_longitude_deg);

	const double sin_half_lat = std::sin(d_lat / 2.0);
	const double sin_half_lon = std::sin(d_lon / 2.0);
	const double h = sin_half_lat * sin_half_lat
			 + std::cos(from_lat_rad) * std::cos(to_lat_rad) * sin_half_lon * sin_half_lon;
	const double clamped = std::fmin(1.0, std::fmax(0.0, h));

	return kRadiusOfEarth * 2.0 * std::atan2(std::sqrt(clamped), std::sqrt(1.0 - clamped));
}

void LandingGeometry::reprojectToGlobal(const LandingSession::Origin &origin, double north_m, double east_m,
					double &latitude_deg, double &longitude_deg)
{
	latitude_deg = NAN;
	longitude_deg = NAN;

	if (!origin.valid || !finite(origin.latitude_deg) || !finite(origin.longitude_deg)
	    || !finite(north_m) || !finite(east_m)) {
		return;
	}

	const double ref_lat = radians(origin.latitude_deg);
	const double ref_lon = radians(origin.longitude_deg);
	const double ref_sin_lat = std::sin(ref_lat);
	const double ref_cos_lat = std::cos(ref_lat);

	const double x_rad = north_m / kRadiusOfEarth;
	const double y_rad = east_m / kRadiusOfEarth;
	const double c = std::sqrt(x_rad * x_rad + y_rad * y_rad);

	if (std::fabs(c) > 0.0) {
		const double sin_c = std::sin(c);
		const double cos_c = std::cos(c);
		// `MapProjection::reproject()` does not clamp this argument; clamping only changes the
		// antipodal case, where an unclamped rounding above 1 would produce NaN instead of a point.
		const double arg = std::fmin(1.0, std::fmax(-1.0, cos_c * ref_sin_lat + (x_rad * sin_c * ref_cos_lat) / c));
		const double lat_rad = std::asin(arg);
		const double lon_rad = ref_lon + std::atan2(y_rad * sin_c,
				       c * ref_cos_lat * cos_c - x_rad * ref_sin_lat * sin_c);
		latitude_deg = degrees(lat_rad);
		longitude_deg = degrees(lon_rad);

	} else {
		latitude_deg = degrees(ref_lat);
		longitude_deg = degrees(ref_lon);
	}
}

LandingGeometry::Vec2 LandingGeometry::nativeTangentPoint(const Vec2 &loiter_center, const Vec2 &land_point,
		double radius_m, bool counter_clockwise)
{
	Vec2 tangent{};

	const double dn = land_point.north_m - loiter_center.north_m;
	const double de = land_point.east_m - loiter_center.east_m;
	const double range = std::hypot(dn, de);

	if (!finite(range) || !(range > 0.0) || !finite(radius_m) || !(radius_m > 0.0)) {
		return tangent;
	}

	// `MissionBlock::is_mission_item_reached_or_completed()`: bearing from the orbit centre to the
	// next waypoint, then `+acos(min(R / range, 1))` for a counter-clockwise orbit and minus that
	// angle for a clockwise one, then a point one radius along the resulting bearing.
	double bearing = std::atan2(de, dn);
	const double ratio = std::fmin(std::fabs(radius_m / range), 1.0);
	const double inner_angle = std::acos(ratio);
	bearing += counter_clockwise ? inner_angle : -inner_angle;

	tangent.north_m = loiter_center.north_m + std::fabs(radius_m) * std::cos(bearing);
	tangent.east_m = loiter_center.east_m + std::fabs(radius_m) * std::sin(bearing);

	return tangent;
}

bool LandingGeometry::insideRunway(const Vec2 &point, const Vec2 &anchor, double heading_deg, double length_m,
				   double width_m, double lateral_margin_m, double longitudinal_margin_m)
{
	const double heading_rad = radians(heading_deg);
	const double u_n = std::cos(heading_rad);
	const double u_e = std::sin(heading_rad);
	const double v_n = -u_e;
	const double v_e = u_n;

	const double dn = point.north_m - anchor.north_m;
	const double de = point.east_m - anchor.east_m;
	const double along = dn * u_n + de * u_e;
	const double lateral = dn * v_n + de * v_e;

	// Both half extents are strictly positive: the caller has already rejected margins that would
	// swallow the rectangle.
	const double half_length = length_m / 2.0 - longitudinal_margin_m;
	const double half_width = width_m / 2.0 - lateral_margin_m;

	return std::fabs(along) <= half_length && std::fabs(lateral) <= half_width;
}

double LandingGeometry::rayExitDistance(const Vec2 &from, const Vec2 &direction, const Vec2 &anchor, double heading_deg,
					double length_m, double width_m)
{
	const double heading_rad = radians(heading_deg);
	const double u_n = std::cos(heading_rad);
	const double u_e = std::sin(heading_rad);
	const double v_n = -u_e;
	const double v_e = u_n;

	const double dn = from.north_m - anchor.north_m;
	const double de = from.east_m - anchor.east_m;
	const double along = dn * u_n + de * u_e;
	const double lateral = dn * v_n + de * v_e;

	const double direction_along = direction.north_m * u_n + direction.east_m * u_e;
	const double direction_lateral = direction.north_m * v_n + direction.east_m * v_e;

	const double half_length = length_m / 2.0;
	const double half_width = width_m / 2.0;

	// Slab exit. `from` has already been shown to be inside the rectangle, so exactly one root per
	// axis is positive, and the nearer of the two is where the ray leaves the rectangle. A unit
	// direction cannot be parallel to both axes, so at least one branch is always taken.
	double exit_distance = INFINITY;

	if (direction_along > 0.0) {
		exit_distance = std::fmin(exit_distance, (half_length - along) / direction_along);

	} else if (direction_along < 0.0) {
		exit_distance = std::fmin(exit_distance, (-half_length - along) / direction_along);
	}

	if (direction_lateral > 0.0) {
		exit_distance = std::fmin(exit_distance, (half_width - lateral) / direction_lateral);

	} else if (direction_lateral < 0.0) {
		exit_distance = std::fmin(exit_distance, (-half_width - lateral) / direction_lateral);
	}

	return exit_distance;
}

LandingGeometry::Result LandingGeometry::derive(const Session &session, const UploadedPattern &pattern,
		const Runway &runway, const Clearance &clearance, const Limits &limits, uint64_t now_us)
{
	Result result{};

	// --- Session, captures and frame identity --------------------------------------------------
	if (!session.valid || session.px4_boot_nonce == 0 || session.armed_session_id == 0) {
		result.reason = REASON_SESSION_INVALID;
		return result;
	}

	const LandingSession::Sample &pre_arm = session.pre_arm;
	const LandingSession::Sample &handoff = session.handoff;

	if (!pre_arm.valid || pre_arm.timestamp == 0) {
		result.reason = REASON_PRE_ARM_CAPTURE_INVALID;
		return result;
	}

	if (!handoff.valid || handoff.timestamp == 0) {
		result.reason = REASON_HANDOFF_CAPTURE_INVALID;
		return result;
	}

	if (!pre_arm.origin.valid || !handoff.origin.valid || !originEquals(pre_arm.origin, handoff.origin)) {
		result.reason = REASON_ORIGIN_MISMATCH;
		return result;
	}

	if (!finite(pre_arm.local_x_m) || !finite(pre_arm.local_y_m)
	    || !finite(pre_arm.latitude_deg) || !finite(pre_arm.longitude_deg)
	    || !finite(handoff.local_x_m) || !finite(handoff.local_y_m)
	    || !finite(handoff.latitude_deg) || !finite(handoff.longitude_deg)
	    || !finite(limits.minimum_separation_m) || !finite(limits.course_tolerance_rad)
	    || !finite(limits.frame_consistency_tolerance_m) || !finite(limits.glide_slope_margin_deg)
	    || !finite(limits.exit_course_radius_factor) || !finite(limits.runway_heading_tolerance_rad)
	    || !finite(limits.maximum_approach_length_m)) {
		result.reason = REASON_NON_FINITE_INPUT;
		return result;
	}

	// Each capture must agree with itself: reprojecting its own local pair under the frame it
	// claims must reproduce the WGS84 pair it carries. A local pair lifted from one estimator frame
	// and a WGS84 pair from another is exactly the mixing this refuses, and it is the only way the
	// `(A - F) . d == 0` invariant below can fail.
	const LandingSession::Sample *captures[2] = {&pre_arm, &handoff};

	for (const LandingSession::Sample *capture : captures) {
		double capture_latitude_deg = NAN;
		double capture_longitude_deg = NAN;
		reprojectToGlobal(capture->origin, capture->local_x_m, capture->local_y_m, capture_latitude_deg,
				  capture_longitude_deg);

		if (!finite(capture_latitude_deg) || !finite(capture_longitude_deg)
		    || distanceM(capture_latitude_deg, capture_longitude_deg, capture->latitude_deg,
				 capture->longitude_deg) > limits.frame_consistency_tolerance_m) {
			result.reason = REASON_ORIGIN_MISMATCH;
			return result;
		}
	}

	if (!finite(session.handoff_heading_rad)) {
		result.reason = REASON_HEADING_INVALID;
		return result;
	}

	// A capture stamped in the future cannot be aged, and on a monotonic clock it cannot happen;
	// refusing rather than trusting the subtraction keeps a clock anomaly from reading as fresh.
	if (now_us < handoff.timestamp || now_us - handoff.timestamp > limits.input_ttl_us) {
		result.reason = REASON_INPUT_STALE;
		return result;
	}

	// --- Projection of A onto the reverse handoff heading ---------------------------------------
	const double heading = wrapPi(session.handoff_heading_rad);
	// (North, East) throughout, matching PX4's local x = north / y = east.
	const Vec2 direction{std::cos(heading), std::sin(heading)};
	const Vec2 right{-direction.east_m, direction.north_m};

	const Vec2 pre_arm_local{static_cast<double>(pre_arm.local_x_m), static_cast<double>(pre_arm.local_y_m)};
	const Vec2 handoff_local{static_cast<double>(handoff.local_x_m), static_cast<double>(handoff.local_y_m)};

	const double along_track_m = (handoff_local.north_m - pre_arm_local.north_m) * direction.north_m
				     + (handoff_local.east_m - pre_arm_local.east_m) * direction.east_m;

	if (!finite(along_track_m)) {
		result.reason = REASON_NON_FINITE_INPUT;
		return result;
	}

	// An already-aligned vehicle may hand off without moving. Accept a bounded
	// negative estimate, but preserve its signed projection and exact target.
	if (along_track_m < -kProjectionNegativeToleranceM) {
		result.reason = REASON_PROJECTION_NOT_BACKWARD;
		return result;
	}

	// Only the explicitly zero-minimum case accepts near-zero negative jitter.
	// Any positive required separation is still enforced against the actual value.
	if (limits.minimum_separation_m > 0.0 && along_track_m < limits.minimum_separation_m) {
		result.reason = REASON_PROJECTION_TOO_SHORT;
		return result;
	}

	const Vec2 land_local{handoff_local.north_m - along_track_m * direction.north_m,
			      handoff_local.east_m - along_track_m * direction.east_m};

	// --- Uploaded landing pattern ---------------------------------------------------------------
	if (!pattern.valid) {
		result.reason = REASON_PATTERN_ABSENT;
		return result;
	}

	if (pattern.loiter_index < 0 || pattern.land_index < 0
	    || pattern.land_index != pattern.loiter_index + 1) {
		result.reason = REASON_MISSION_INDEX_INVALID;
		return result;
	}

	if (!pattern.predecessor_is_loiter_to_alt) {
		result.reason = REASON_PREDECESSOR_UNSUPPORTED;
		return result;
	}

	if (!pattern.loiter_exit_xtrack) {
		result.reason = REASON_LOITER_EXIT_XTRACK_DISABLED;
		return result;
	}

	if (!pattern.force_heading) {
		result.reason = REASON_FORCE_HEADING_DISABLED;
		return result;
	}

	if (!finite(pattern.loiter_radius_m) || !finite(pattern.loiter_altitude_m)
	    || !finite(pattern.land_altitude_m)) {
		result.reason = REASON_NON_FINITE_INPUT;
		return result;
	}

	// Written as negated comparisons so a NaN cannot slip through: `!(x > 0)` is true for NaN,
	// `x <= 0` is not.
	const double radius_m = std::fabs(pattern.loiter_radius_m);

	if (!(radius_m > 0.0)) {
		result.reason = REASON_LOITER_RADIUS_INVALID;
		return result;
	}

	// PX4 takes the orbit direction from the sign of the uploaded radius, not from a separate field.
	const bool counter_clockwise = pattern.loiter_radius_m < 0.0;

	const double approach_height_m = pattern.loiter_altitude_m - pattern.land_altitude_m;

	if (!(approach_height_m > 0.0)) {
		result.reason = REASON_APPROACH_ALTITUDE_INVALID;
		return result;
	}

	// --- Glide slope and approach length --------------------------------------------------------
	// The live `FW_LND_ANG`, validated against the parameter's own documented range.
	if (!finite(limits.fw_lnd_ang_deg) || limits.fw_lnd_ang_deg < 1.0 || limits.fw_lnd_ang_deg > 45.0) {
		result.reason = REASON_GLIDE_SLOPE_INVALID;
		return result;
	}

	// A negative margin would make the derived slope *steeper* than the bound PX4 clamps to, which
	// is the one direction that breaks the tangent alignment; it is not a caller's knob.
	if (!finite(limits.glide_slope_margin_deg) || limits.glide_slope_margin_deg < 0.0) {
		result.reason = REASON_GLIDE_SLOPE_INVALID;
		return result;
	}

	const double slope_bound_deg = limits.fw_lnd_ang_deg - limits.glide_slope_margin_deg;

	if (!(slope_bound_deg > 0.0) || slope_bound_deg > limits.fw_lnd_ang_deg) {
		result.reason = REASON_GLIDE_SLOPE_INVALID;
		return result;
	}

	const double approach_length_m = approach_height_m / std::tan(radians(slope_bound_deg));

	if (!finite(approach_length_m) || !(approach_length_m > 0.0)) {
		result.reason = REASON_GLIDE_SLOPE_INVALID;
		return result;
	}

	if (approach_length_m > limits.maximum_approach_length_m) {
		result.reason = REASON_APPROACH_DISTANCE_UNAVAILABLE;
		return result;
	}

	// --- Tangent exit and loiter centre ---------------------------------------------------------
	const Vec2 tangent_local{land_local.north_m - approach_length_m * direction.north_m,
				 land_local.east_m - approach_length_m * direction.east_m};

	if (!finite(tangent_local.north_m) || !finite(tangent_local.east_m)) {
		result.reason = REASON_TANGENT_DEGENERATE;
		return result;
	}

	// s = +1 clockwise (uploaded radius positive), -1 counter-clockwise, so that the native orbit
	// leaves the circle at T heading toward F.
	const double side = counter_clockwise ? -1.0 : 1.0;
	const Vec2 loiter_center_local{tangent_local.north_m + side * radius_m * right.north_m,
				       tangent_local.east_m + side * radius_m * right.east_m};

	if (!finite(loiter_center_local.north_m) || !finite(loiter_center_local.east_m)) {
		result.reason = REASON_TANGENT_DEGENERATE;
		return result;
	}

	const double loiter_range_m = std::hypot(land_local.north_m - loiter_center_local.north_m,
				      land_local.east_m - loiter_center_local.east_m);

	// `MissionBlock` only enforces the exit course while `|C-F| > 1.05 R`; at or below that the
	// check is skipped and the exit becomes phase-arbitrary, so the tangent is unreachable in
	// practice even though it is arithmetically defined.
	if (!finite(loiter_range_m) || !(loiter_range_m > limits.exit_course_radius_factor * radius_m)) {
		result.reason = REASON_EXIT_COURSE_UNREACHABLE;
		return result;
	}

	// Self-check the closed form against PX4's own tangent construction.
	const Vec2 native_tangent_local = nativeTangentPoint(loiter_center_local, land_local, radius_m, counter_clockwise);
	const double tangent_tolerance_m = 1.0e-6 * std::fmax(1.0, radius_m);

	if (!finite(native_tangent_local.north_m) || !finite(native_tangent_local.east_m)
	    || std::hypot(native_tangent_local.north_m - tangent_local.north_m,
			  native_tangent_local.east_m - tangent_local.east_m) > tangent_tolerance_m) {
		result.reason = REASON_TANGENT_INCONSISTENT;
		return result;
	}

	// --- Runway rectangle -----------------------------------------------------------------------
	if (!runway.valid) {
		result.reason = REASON_RUNWAY_GEOMETRY_ABSENT;
		return result;
	}

	if (!finite(runway.anchor_latitude_deg) || !finite(runway.anchor_longitude_deg)
	    || !finite(runway.heading_deg) || !finite(runway.length_m) || !finite(runway.width_m)
	    || runway.anchor_latitude_deg < -90.0 || runway.anchor_latitude_deg > 90.0
	    || runway.anchor_longitude_deg < -180.0 || runway.anchor_longitude_deg > 180.0
	    || !(runway.length_m > 0.0) || !(runway.width_m > 0.0)) {
		result.reason = REASON_RUNWAY_GEOMETRY_INVALID;
		return result;
	}

	if (!finite(runway.lateral_margin_m) || !finite(runway.longitudinal_margin_m)
	    || !finite(runway.required_rollout_m)
	    || runway.lateral_margin_m < 0.0 || runway.longitudinal_margin_m < 0.0
	    || runway.required_rollout_m < 0.0
	    || !(2.0 * runway.lateral_margin_m < runway.width_m)
	    || !(2.0 * runway.longitudinal_margin_m < runway.length_m)) {
		result.reason = REASON_RUNWAY_MARGIN_INVALID;
		return result;
	}

	// The runway is a strip, not a vector: arriving from either end is legal, so the handoff heading
	// is compared against the nearer of the two axis directions.
	double runway_heading_error_rad = wrapPi(heading - radians(runway.heading_deg));

	if (runway_heading_error_rad > kPi / 2.0) {
		runway_heading_error_rad -= kPi;

	} else if (runway_heading_error_rad < -kPi / 2.0) {
		runway_heading_error_rad += kPi;
	}

	if (std::fabs(runway_heading_error_rad) > limits.runway_heading_tolerance_rad) {
		result.reason = REASON_RUNWAY_HEADING_INCOMPATIBLE;
		return result;
	}

	// The runway anchor arrives in WGS84, like every other operator input; the frame it needs to be
	// in is the captures' one. `LandingSession::projectToLocal` is the tested mirror of
	// `MapProjection::project`, so this reuses it rather than growing a second copy.
	float anchor_local_x_m = NAN;
	float anchor_local_y_m = NAN;
	LandingSession::projectToLocal(pre_arm.origin, runway.anchor_latitude_deg, runway.anchor_longitude_deg,
				       anchor_local_x_m, anchor_local_y_m);

	if (!finite(anchor_local_x_m) || !finite(anchor_local_y_m)) {
		result.reason = REASON_RUNWAY_GEOMETRY_INVALID;
		return result;
	}

	const Vec2 runway_anchor{static_cast<double>(anchor_local_x_m), static_cast<double>(anchor_local_y_m)};

	if (!insideRunway(pre_arm_local, runway_anchor, runway.heading_deg, runway.length_m, runway.width_m,
			  runway.lateral_margin_m, runway.longitudinal_margin_m)) {
		result.reason = REASON_PRE_ARM_OUTSIDE_RUNWAY;
		return result;
	}

	if (!insideRunway(handoff_local, runway_anchor, runway.heading_deg, runway.length_m, runway.width_m,
			  runway.lateral_margin_m, runway.longitudinal_margin_m)) {
		result.reason = REASON_HANDOFF_OUTSIDE_RUNWAY;
		return result;
	}

	if (!insideRunway(land_local, runway_anchor, runway.heading_deg, runway.length_m, runway.width_m,
			  runway.lateral_margin_m, runway.longitudinal_margin_m)) {
		result.reason = REASON_LAND_TARGET_OUTSIDE_RUNWAY;
		return result;
	}

	const double rollout_available_m = rayExitDistance(land_local, direction, runway_anchor, runway.heading_deg,
					  runway.length_m, runway.width_m);

	if (!finite(rollout_available_m)
	    || rollout_available_m - runway.longitudinal_margin_m < runway.required_rollout_m) {
		result.reason = REASON_INSUFFICIENT_ROLLOUT_DISTANCE;
		return result;
	}

	// --- Terrain and obstacle clearance ---------------------------------------------------------
	if (!clearance.valid) {
		result.reason = REASON_CLEARANCE_ABSENT;
		return result;
	}

	if (!finite(clearance.max_corridor_elevation_m) || !finite(clearance.touchdown_zone_m)
	    || !finite(clearance.required_clearance_m) || clearance.touchdown_zone_m < 0.0
	    || clearance.required_clearance_m < 0.0 || !(clearance.touchdown_zone_m < approach_length_m)) {
		result.reason = REASON_CLEARANCE_INVALID;
		return result;
	}

	// The glide path runs from T down to F, so within the corridor it is lowest at the near edge of
	// the touchdown zone. That edge is therefore the binding point for a single declared high point.
	const double corridor_edge_altitude_m = pattern.land_altitude_m
						+ (clearance.touchdown_zone_m / approach_length_m) * approach_height_m;

	if (corridor_edge_altitude_m - clearance.max_corridor_elevation_m < clearance.required_clearance_m) {
		result.reason = REASON_CLEARANCE_VIOLATED;
		return result;
	}

	// --- Effective WGS84 targets and the course self-check ---------------------------------------
	double land_latitude_deg = NAN;
	double land_longitude_deg = NAN;
	double tangent_latitude_deg = NAN;
	double tangent_longitude_deg = NAN;
	double loiter_center_latitude_deg = NAN;
	double loiter_center_longitude_deg = NAN;

	reprojectToGlobal(pre_arm.origin, land_local.north_m, land_local.east_m, land_latitude_deg, land_longitude_deg);
	reprojectToGlobal(pre_arm.origin, tangent_local.north_m, tangent_local.east_m, tangent_latitude_deg,
			  tangent_longitude_deg);
	reprojectToGlobal(pre_arm.origin, loiter_center_local.north_m, loiter_center_local.east_m,
			  loiter_center_latitude_deg, loiter_center_longitude_deg);

	if (!finite(land_latitude_deg) || !finite(land_longitude_deg)
	    || !finite(tangent_latitude_deg) || !finite(tangent_longitude_deg)
	    || !finite(loiter_center_latitude_deg) || !finite(loiter_center_longitude_deg)) {
		result.reason = REASON_NON_FINITE_INPUT;
		return result;
	}

	// The local frame is azimuthal equidistant about the estimator origin, so its grid north is true
	// north only on the origin meridian; everywhere else the grid is rotated by the meridian
	// convergence, `delta-longitude * sin(latitude)`. A course that is exactly psi in the grid is
	// therefore off psi in true heading by that rotation, which is a property of the projection
	// rather than an error in the geometry, so it is removed before the comparison.
	//
	// It is the convergence at the *tangent point* that applies, because that is where this bearing
	// is measured -- convergence is a rotation local to the point a direction is taken from. Taking
	// it at the landing target instead leaves the difference of the two convergences across the
	// approach, which for an east-west approach is a few 1e-4 rad. Measured over a 24-heading sweep
	// at L = 1271 m, mid-latitude: residual 1.3e-8 rad maximum with the tangent-point convergence,
	// against 2.4e-4 with the landing-target convergence.
	const double meridian_convergence_rad = wrapPi(radians(tangent_longitude_deg - pre_arm.origin.longitude_deg))
						* std::sin(radians(tangent_latitude_deg));

	// The whole point of the construction: the course the vehicle will fly from T to F, computed
	// back from the WGS84 targets it will actually be given, must be the handoff heading.
	const double course_error_rad = wrapPi(bearingRad(tangent_latitude_deg, tangent_longitude_deg,
					 land_latitude_deg, land_longitude_deg) - (heading + meridian_convergence_rad));

	if (!finite(course_error_rad) || !finite(meridian_convergence_rad)
	    || std::fabs(course_error_rad) > limits.course_tolerance_rad) {
		result.reason = REASON_COURSE_MISMATCH;
		return result;
	}

	// --- Accept ---------------------------------------------------------------------------------
	result.along_track_m = along_track_m;
	result.perpendicular_offset_m = (pre_arm_local.north_m - land_local.north_m) * direction.north_m
					+ (pre_arm_local.east_m - land_local.east_m) * direction.east_m;
	result.land_local = land_local;
	result.tangent_local = tangent_local;
	result.loiter_center_local = loiter_center_local;

	result.approach_length_m = approach_length_m;
	result.approach_height_m = approach_height_m;
	result.loiter_range_m = loiter_range_m;
	result.glide_slope = approach_height_m / approach_length_m;
	result.approach_bearing_rad = heading;
	result.meridian_convergence_rad = meridian_convergence_rad;
	result.course_error_rad = course_error_rad;
	result.runway_heading_error_rad = runway_heading_error_rad;
	result.loiter_radius_m = radius_m;
	result.loiter_counter_clockwise = counter_clockwise;
	result.rollout_available_m = rollout_available_m;

	result.land_latitude_deg = land_latitude_deg;
	result.land_longitude_deg = land_longitude_deg;
	result.tangent_latitude_deg = tangent_latitude_deg;
	result.tangent_longitude_deg = tangent_longitude_deg;
	result.loiter_center_latitude_deg = loiter_center_latitude_deg;
	result.loiter_center_longitude_deg = loiter_center_longitude_deg;

	result.loiter_index = pattern.loiter_index;
	result.land_index = pattern.land_index;
	result.preserved_loiter_radius_m = pattern.loiter_radius_m;
	result.preserved_loiter_altitude_m = pattern.loiter_altitude_m;
	result.preserved_land_altitude_m = pattern.land_altitude_m;
	result.loiter_exit_xtrack = pattern.loiter_exit_xtrack;
	result.force_heading = pattern.force_heading;

	result.reason = REASON_NONE;

	// Final sweep. Every check above is a rejection, so nothing here should ever fire; it exists so
	// that `valid` can never be true while a consumer's target is a NaN.
	const bool complete = finite(result.along_track_m) && finite(result.perpendicular_offset_m)
			      && finite(result.land_local.north_m) && finite(result.land_local.east_m)
			      && finite(result.tangent_local.north_m) && finite(result.tangent_local.east_m)
			      && finite(result.loiter_center_local.north_m) && finite(result.loiter_center_local.east_m)
			      && finite(result.approach_length_m) && finite(result.approach_height_m)
			      && finite(result.loiter_range_m) && finite(result.glide_slope)
			      && finite(result.approach_bearing_rad) && finite(result.course_error_rad)
			      && finite(result.runway_heading_error_rad) && finite(result.loiter_radius_m)
			      && finite(result.rollout_available_m) && finite(result.land_latitude_deg)
			      && finite(result.land_longitude_deg) && finite(result.tangent_latitude_deg)
			      && finite(result.tangent_longitude_deg) && finite(result.loiter_center_latitude_deg)
			      && finite(result.loiter_center_longitude_deg);

	if (!complete) {
		Result rejected{};
		rejected.reason = REASON_NON_FINITE_INPUT;
		return rejected;
	}

	result.valid = true;
	return result;
}

const char *LandingGeometry::reasonToken(uint8_t reason)
{
	switch (reason) {
	case REASON_NONE:
		return "none";

	case REASON_SESSION_INVALID:
		return "session_invalid";

	case REASON_PRE_ARM_CAPTURE_INVALID:
		return "pre_arm_capture_invalid";

	case REASON_HANDOFF_CAPTURE_INVALID:
		return "handoff_capture_invalid";

	case REASON_ORIGIN_MISMATCH:
		return "origin_mismatch";

	case REASON_NON_FINITE_INPUT:
		return "non_finite_input";

	case REASON_HEADING_INVALID:
		return "heading_invalid";

	case REASON_INPUT_STALE:
		return "input_stale";

	case REASON_PROJECTION_NOT_BACKWARD:
		return "projection_not_backward";

	case REASON_PROJECTION_TOO_SHORT:
		return "projection_too_short";

	case REASON_PATTERN_ABSENT:
		return "pattern_absent";

	case REASON_MISSION_INDEX_INVALID:
		return "mission_index_invalid";

	case REASON_PREDECESSOR_UNSUPPORTED:
		return "predecessor_unsupported";

	case REASON_LOITER_EXIT_XTRACK_DISABLED:
		return "loiter_exit_xtrack_disabled";

	case REASON_FORCE_HEADING_DISABLED:
		return "force_heading_disabled";

	case REASON_LOITER_RADIUS_INVALID:
		return "loiter_radius_invalid";

	case REASON_APPROACH_ALTITUDE_INVALID:
		return "approach_altitude_invalid";

	case REASON_GLIDE_SLOPE_INVALID:
		return "glide_slope_invalid";

	case REASON_APPROACH_DISTANCE_UNAVAILABLE:
		return "approach_distance_unavailable";

	case REASON_TANGENT_DEGENERATE:
		return "tangent_degenerate";

	case REASON_EXIT_COURSE_UNREACHABLE:
		return "exit_course_unreachable";

	case REASON_RUNWAY_GEOMETRY_ABSENT:
		return "runway_geometry_absent";

	case REASON_RUNWAY_GEOMETRY_INVALID:
		return "runway_geometry_invalid";

	case REASON_RUNWAY_MARGIN_INVALID:
		return "runway_margin_invalid";

	case REASON_RUNWAY_HEADING_INCOMPATIBLE:
		return "runway_heading_incompatible";

	case REASON_PRE_ARM_OUTSIDE_RUNWAY:
		return "pre_arm_outside_runway";

	case REASON_HANDOFF_OUTSIDE_RUNWAY:
		return "handoff_outside_runway";

	case REASON_LAND_TARGET_OUTSIDE_RUNWAY:
		return "land_target_outside_runway";

	case REASON_INSUFFICIENT_ROLLOUT_DISTANCE:
		return "insufficient_rollout_distance";

	case REASON_CLEARANCE_ABSENT:
		return "clearance_absent";

	case REASON_CLEARANCE_INVALID:
		return "clearance_invalid";

	case REASON_CLEARANCE_VIOLATED:
		return "clearance_violated";

	case REASON_COURSE_MISMATCH:
		return "course_mismatch";

	case REASON_TANGENT_INCONSISTENT:
		return "tangent_inconsistent";
	}

	return "unknown";
}

const char *LandingGeometry::reasonText(uint8_t reason)
{
	switch (reason) {
	case REASON_NONE:
		return "The landing geometry is coherent and no reason is recorded.";

	case REASON_SESSION_INVALID:
		return "The landing session is not valid or carries no PX4 boot and armed-session identity, so its captures cannot be attributed to this flight.";

	case REASON_PRE_ARM_CAPTURE_INVALID:
		return "No usable pre-Arm position estimate was captured, so there is no point A to project from.";

	case REASON_HANDOFF_CAPTURE_INVALID:
		return "No usable Phase 3 handoff position estimate was captured, so there is no point P to project onto.";

	case REASON_ORIGIN_MISMATCH:
		return "The pre-Arm and handoff estimates are not in one consistent estimator frame; a local pair and a WGS84 pair from different origins cannot be combined.";

	case REASON_NON_FINITE_INPUT:
		return "A required input or a derived quantity is not finite.";

	case REASON_HEADING_INVALID:
		return "The accepted Phase 3 handoff heading is not finite.";

	case REASON_INPUT_STALE:
		return "The Phase 3 handoff capture is older than the permitted input age, or is stamped in the future, so it no longer describes where the vehicle is.";

	case REASON_PROJECTION_NOT_BACKWARD:
		return "The signed forward displacement at handoff is below -0.10 m, beyond the bounded near-zero projection tolerance.";

	case REASON_PROJECTION_TOO_SHORT:
		return "The pre-Arm position is behind the handoff position by less than the minimum separation, so the landing target would sit almost at the handoff point.";

	case REASON_PATTERN_ABSENT:
		return "No uploaded landing pattern with a LOITER_TO_ALT item immediately preceding the LAND item was found.";

	case REASON_MISSION_INDEX_INVALID:
		return "The uploaded LAND item does not immediately follow the loiter item, so the native tangent exit would not feed the landing approach.";

	case REASON_PREDECESSOR_UNSUPPORTED:
		return "The item before the uploaded LAND is not a LOITER_TO_ALT, which is the only predecessor PX4 accepts for a fixed-wing landing approach.";

	case REASON_LOITER_EXIT_XTRACK_DISABLED:
		return "The uploaded loiter item does not request a tangent exit, so PX4 would keep the orbit centre as the setpoint preceding LAND and the derived tangent point would never be flown.";

	case REASON_FORCE_HEADING_DISABLED:
		return "The uploaded loiter item does not force the exit heading, so PX4 would leave the orbit as soon as the altitude is reached and the exit phase, and therefore the approach entrance, would be arbitrary.";

	case REASON_LOITER_RADIUS_INVALID:
		return "The uploaded loiter radius is not a finite non-zero value, so neither the orbit size nor its direction can be taken from it.";

	case REASON_APPROACH_ALTITUDE_INVALID:
		return "The uploaded loiter altitude is not finite and strictly above the uploaded LAND altitude, so there is no descent to fly.";

	case REASON_GLIDE_SLOPE_INVALID:
		return "The glide-slope bound is unusable: FW_LND_ANG must be the live value within 1 to 45 degrees, and the configured margin must be zero or positive and smaller than it.";

	case REASON_APPROACH_DISTANCE_UNAVAILABLE:
		return "The approach length implied by the uploaded altitudes and glide-slope bound is longer than the declared available approach distance.";

	case REASON_TANGENT_DEGENERATE:
		return "The tangent exit point or loiter centre is not finite.";

	case REASON_EXIT_COURSE_UNREACHABLE:
		return "The landing target is not far enough outside the loiter radius for PX4 to enforce the orbit exit course, so the tangent exit would not be reached at the intended phase.";

	case REASON_RUNWAY_GEOMETRY_ABSENT:
		return "No rectangular runway geometry was supplied, so containment and rollout cannot be checked.";

	case REASON_RUNWAY_GEOMETRY_INVALID:
		return "The supplied runway rectangle is not usable: its anchor, heading, length and width must all be finite, with a positive length and width and a plausible latitude and longitude.";

	case REASON_RUNWAY_MARGIN_INVALID:
		return "The supplied runway margins or required rollout are not usable: they must be finite and non-negative, and the margins must leave a rectangle of positive size.";

	case REASON_RUNWAY_HEADING_INCOMPATIBLE:
		return "The accepted handoff heading is not approximately parallel to the runway length axis, so the approach would not run down the runway.";

	case REASON_PRE_ARM_OUTSIDE_RUNWAY:
		return "The pre-Arm position is outside the runway rectangle, inside its safety margins.";

	case REASON_HANDOFF_OUTSIDE_RUNWAY:
		return "The Phase 3 handoff position is outside the runway rectangle, inside its safety margins.";

	case REASON_LAND_TARGET_OUTSIDE_RUNWAY:
		return "The projected landing target is outside the runway rectangle, inside its safety margins.";

	case REASON_INSUFFICIENT_ROLLOUT_DISTANCE:
		return "Too little runway remains beyond the landing target along the approach course to meet the required rollout distance.";

	case REASON_CLEARANCE_ABSENT:
		return "No terrain and obstacle clearance declaration was supplied for the approach corridor.";

	case REASON_CLEARANCE_INVALID:
		return "The terrain and obstacle clearance declaration is not usable: its elevations, touchdown zone and required clearance must be finite and non-negative, and the touchdown zone must be shorter than the approach.";

	case REASON_CLEARANCE_VIOLATED:
		return "The glide path does not clear the declared high point under the approach corridor by the required margin.";

	case REASON_COURSE_MISMATCH:
		return "The approach course recomputed from the derived WGS84 targets does not match the accepted handoff heading within tolerance.";

	case REASON_TANGENT_INCONSISTENT:
		return "The derived tangent exit does not reproduce the exit point PX4 computes natively for this orbit, so the construction is not self-consistent.";
	}

	return "An unrecognised landing-geometry rejection reason was recorded.";
}

} // namespace runwaytakeoff
