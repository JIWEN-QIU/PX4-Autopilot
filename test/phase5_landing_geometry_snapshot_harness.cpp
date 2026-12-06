/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
//
// Host harness for `runwaytakeoff::LandingGeometry`. Builds coherent landing scenarios in memory,
// derives the effective landing geometry and reports one `CHECK <name> PASS|FAIL` line per
// observation, followed by a `SUMMARY checks=N failures=M` line.
//
// The scenarios are laid out in *runway-aligned* coordinates -- a station along the runway heading
// from its anchor, and a lateral offset to the right of it -- and then rotated into the local
// North-East frame. That matters: it means the expected values below (t is the station difference,
// F sits at a known station and lateral offset) are known independently of the dot-product formula
// the production code uses, so the checks test the formula rather than restate it.
//
// Driven by `phase5_landing_geometry_snapshot_test.py`, which compiles this file together with
// `LandingGeometry.cpp` and `LandingSession.cpp`, runs it, and asserts the exact set of check names
// emitted here.

#include "LandingGeometry.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

using namespace runwaytakeoff;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

double degreesToRadians(double degrees) { return degrees * (kPi / 180.0); }

double wrapPi(double angle) { return std::remainder(angle, kTwoPi); }

// Sandbox origin: the PX4 SITL Zurich location, mid-latitude, so meridian convergence is real but
// modest and the azimuthal-equidistant frame behaves as it does in the recorded sessions.
constexpr double kOriginLatitudeDeg = 47.397742;
constexpr double kOriginLongitudeDeg = 8.545594;

constexpr double kLoiterAltitudeM = 100.0;
constexpr double kLandAltitudeM = 0.0;
constexpr double kFwLndAngDeg = 5.0;
constexpr double kGlideSlopeMarginDeg = 0.5;
constexpr double kLoiterRadiusM = 75.0;

constexpr double kRunwayLengthM = 900.0;
constexpr double kRunwayWidthM = 40.0;
constexpr double kRunwayLateralMarginM = 2.0;
constexpr double kRunwayLongitudinalMarginM = 5.0;
constexpr double kRequiredRolloutM = 100.0;

constexpr double kPreArmStationM = -150.0;
constexpr double kPreArmLateralM = 6.0;
constexpr double kHandoffStationM = -120.0;
constexpr double kHandoffLateralM = 2.0;

// Expected derived values, known from the placement rather than from the production formulas.
constexpr double kExpectedAlongTrackM = kHandoffStationM - kPreArmStationM; // 30 m
constexpr double kExpectedLandStationM = kPreArmStationM;                   // foot of the perpendicular
constexpr double kExpectedLandLateralM = kHandoffLateralM;

// The approach length the preserved altitudes imply. Used only to size rejection scenarios, so it is
// computed the same way the production code does rather than hard-coded.
double glideSlopeApproachLengthM()
{
	return kLoiterAltitudeM / std::tan(degreesToRadians(kFwLndAngDeg - kGlideSlopeMarginDeg));
}

// Placement tolerance: the captured local pairs are float32, so at a few hundred metres of frame
// extent the quantisation is tens of micrometres.
constexpr double kPlacementToleranceM = 1.0e-3;
constexpr double kGeometryToleranceM = 1.0e-6;

int g_checks = 0;
int g_failures = 0;
int g_rejections_examined = 0;
int g_rejections_that_leaked_a_target = 0;

void report(const char *name, bool passed, const char *detail)
{
	g_checks++;

	if (passed) {
		std::printf("CHECK %s PASS\n", name);

	} else {
		g_failures++;
		std::printf("CHECK %s FAIL %s\n", name, detail != nullptr ? detail : "");
	}

	std::fflush(stdout);
}

void expectTrue(const char *name, bool passed, const char *detail = "condition was false")
{
	report(name, passed, detail);
}

void expectNear(const char *name, double actual, double expected, double tolerance)
{
	if (std::isfinite(actual) && std::fabs(actual - expected) <= tolerance) {
		report(name, true, nullptr);
		return;
	}

	char detail[192];
	std::snprintf(detail, sizeof(detail), "actual=%.12g expected=%.12g tolerance=%.3g", actual, expected, tolerance);
	report(name, false, detail);
}

// --- scenario construction ----------------------------------------------------------------------

LandingSession::Origin makeOrigin()
{
	LandingSession::Origin origin{};
	origin.valid = true;
	origin.latitude_deg = kOriginLatitudeDeg;
	origin.longitude_deg = kOriginLongitudeDeg;
	origin.timestamp = 1'000'000;
	origin.xy_reset_counter = 0;
	return origin;
}

LandingSession::Sample makeSample(const LandingSession::Origin &origin, const LandingGeometry::Vec2 &local,
				  uint64_t timestamp)
{
	LandingSession::Sample sample{};
	sample.valid = true;
	sample.timestamp = timestamp;
	LandingGeometry::reprojectToGlobal(origin, local.north_m, local.east_m, sample.latitude_deg, sample.longitude_deg);
	sample.local_x_m = static_cast<float>(local.north_m);
	sample.local_y_m = static_cast<float>(local.east_m);
	sample.origin = origin;
	return sample;
}

// A point at `station` along the runway heading from `anchor`, `lateral` to the right of it.
LandingGeometry::Vec2 placeOnRunway(double heading_rad, double station_m, double lateral_m,
				    const LandingGeometry::Vec2 &anchor)
{
	const double u_north = std::cos(heading_rad);
	const double u_east = std::sin(heading_rad);
	const double v_north = -u_east;
	const double v_east = u_north;

	return LandingGeometry::Vec2{anchor.north_m + station_m * u_north + lateral_m * v_north,
				     anchor.east_m + station_m * u_east + lateral_m * v_east};
}

struct Rig {
	LandingSession::Origin origin{};
	LandingGeometry::Session session{};
	LandingGeometry::UploadedPattern pattern{};
	LandingGeometry::Runway runway{};
	LandingGeometry::Clearance clearance{};
	LandingGeometry::Limits limits{};
	uint64_t now_us{2'000'000};

	// The runway anchor is the local frame origin, so a station is a local-frame distance along the
	// runway heading.
	LandingGeometry::Vec2 anchor{0.0, 0.0};
	double heading_rad{0.0};

	LandingGeometry::Vec2 expectedLandLocal{};
};

Rig makeRig(double heading_deg, double loiter_radius_m = kLoiterRadiusM, double pre_arm_station_m = kPreArmStationM,
	    double pre_arm_lateral_m = kPreArmLateralM, double handoff_station_m = kHandoffStationM,
	    double handoff_lateral_m = kHandoffLateralM)
{
	Rig rig{};
	rig.heading_rad = degreesToRadians(heading_deg);
	rig.origin = makeOrigin();

	const LandingGeometry::Vec2 pre_arm_local = placeOnRunway(rig.heading_rad, pre_arm_station_m, pre_arm_lateral_m,
			rig.anchor);
	const LandingGeometry::Vec2 handoff_local = placeOnRunway(rig.heading_rad, handoff_station_m, handoff_lateral_m,
			rig.anchor);

	rig.session.valid = true;
	rig.session.px4_boot_nonce = 0x5f3a1c2d4e6b7089ULL;
	rig.session.armed_session_id = 0x1122334455667788ULL;
	rig.session.pre_arm = makeSample(rig.origin, pre_arm_local, 1'900'000);
	rig.session.handoff = makeSample(rig.origin, handoff_local, 1'950'000);
	rig.session.handoff_heading_rad = rig.heading_rad;

	rig.pattern.valid = true;
	rig.pattern.loiter_index = 3;
	rig.pattern.land_index = 4;
	rig.pattern.predecessor_is_loiter_to_alt = true;
	rig.pattern.loiter_exit_xtrack = true;
	rig.pattern.force_heading = true;
	rig.pattern.loiter_radius_m = loiter_radius_m;
	rig.pattern.loiter_altitude_m = kLoiterAltitudeM;
	rig.pattern.land_altitude_m = kLandAltitudeM;

	double anchor_latitude_deg = NAN;
	double anchor_longitude_deg = NAN;
	LandingGeometry::reprojectToGlobal(rig.origin, rig.anchor.north_m, rig.anchor.east_m, anchor_latitude_deg,
					   anchor_longitude_deg);

	rig.runway.valid = true;
	rig.runway.anchor_latitude_deg = anchor_latitude_deg;
	rig.runway.anchor_longitude_deg = anchor_longitude_deg;
	rig.runway.heading_deg = heading_deg;
	rig.runway.length_m = kRunwayLengthM;
	rig.runway.width_m = kRunwayWidthM;
	rig.runway.lateral_margin_m = kRunwayLateralMarginM;
	rig.runway.longitudinal_margin_m = kRunwayLongitudinalMarginM;
	rig.runway.required_rollout_m = kRequiredRolloutM;

	rig.clearance.valid = true;
	rig.clearance.max_corridor_elevation_m = -20.0;
	rig.clearance.touchdown_zone_m = 50.0;
	rig.clearance.required_clearance_m = 5.0;

	rig.limits.fw_lnd_ang_deg = kFwLndAngDeg;

	rig.expectedLandLocal = placeOnRunway(rig.heading_rad, kExpectedLandStationM, kExpectedLandLateralM, rig.anchor);

	return rig;
}

LandingGeometry::Result run(const Rig &rig)
{
	return LandingGeometry::derive(rig.session, rig.pattern, rig.runway, rig.clearance, rig.limits, rig.now_us);
}

// Rejections must name the first failed check *and* publish nothing a consumer could inject.
void expectReject(const char *name, const LandingGeometry::Result &result, uint8_t expected_reason)
{
	g_rejections_examined++;

	if (result.valid) {
		report(name, false, "derivation was accepted but should have been rejected");
		return;
	}

	if (result.reason != expected_reason) {
		char detail[224];
		std::snprintf(detail, sizeof(detail), "reason=%s expected=%s", LandingGeometry::reasonToken(result.reason),
			      LandingGeometry::reasonToken(expected_reason));
		report(name, false, detail);
		return;
	}

	const bool leaked = std::isfinite(result.land_local.north_m) || std::isfinite(result.land_local.east_m)
			    || std::isfinite(result.tangent_local.north_m) || std::isfinite(result.tangent_local.east_m)
			    || std::isfinite(result.loiter_center_local.north_m) || std::isfinite(result.loiter_center_local.east_m)
			    || std::isfinite(result.land_latitude_deg) || std::isfinite(result.tangent_latitude_deg)
			    || std::isfinite(result.loiter_center_latitude_deg) || result.loiter_index != -1
			    || result.land_index != -1;

	if (leaked) {
		g_rejections_that_leaked_a_target++;
	}

	report(name, true, nullptr);
}

// --- checks -------------------------------------------------------------------------------------

void checkCriterionOneBaseline()
{
	// Oblique heading, so the frame rotation and the off-axis lateral offset both matter.
	const Rig rig = makeRig(37.0);
	const LandingGeometry::Result result = run(rig);

	if (!result.valid) {
		char detail[160];
		std::snprintf(detail, sizeof(detail), "reason=%s", LandingGeometry::reasonToken(result.reason));
		report("baseline_scenario_derives_valid", false, detail);
		return;
	}

	report("baseline_scenario_derives_valid", true, nullptr);

	// t is the station difference between the two placements: known independently of the dot
	// product the production code uses.
	expectNear("criterion1_along_track_is_projection", result.along_track_m, kExpectedAlongTrackM,
		   kPlacementToleranceM);

	// F is the foot of the perpendicular from A onto the line through P along the approach course,
	// which in runway-aligned coordinates is the pre-Arm station at the handoff lateral offset.
	const double land_error = std::hypot(result.land_local.north_m - rig.expectedLandLocal.north_m,
					     result.land_local.east_m - rig.expectedLandLocal.east_m);
	expectNear("criterion1_land_target_is_perpendicular_projection", land_error, 0.0, kPlacementToleranceM);

	// P is ahead of F by exactly t, along the approach course.
	const double along_p_to_f = (rig.session.handoff.local_x_m - result.land_local.north_m) * std::cos(rig.heading_rad)
				    + (rig.session.handoff.local_y_m - result.land_local.east_m) * std::sin(rig.heading_rad);
	const double cross_p_to_f = (rig.session.handoff.local_x_m - result.land_local.north_m) * std::sin(rig.heading_rad)
				    - (rig.session.handoff.local_y_m - result.land_local.east_m) * std::cos(rig.heading_rad);
	expectTrue("criterion1_land_target_is_behind_handoff",
		   std::fabs(along_p_to_f - kExpectedAlongTrackM) <= kPlacementToleranceM
		   && std::fabs(cross_p_to_f) <= kPlacementToleranceM && result.along_track_m > 0.0,
		   "P is not ahead of F by t along the approach course");

	// The invariant the projection guarantees identically.
	expectNear("criterion1_perpendicular_offset_is_zero", result.perpendicular_offset_m, 0.0, 1.0e-9);

	expectTrue("criterion1_course_matches_handoff_yaw",
		   std::isfinite(result.course_error_rad)
		   && std::fabs(result.course_error_rad) <= rig.limits.course_tolerance_rad,
		   "the WGS84 course from T to F does not match the handoff yaw within tolerance");
}

void checkConvergenceModel()
{
	// Due-east approach at mid-latitude: this is the orientation where the frame's grid north is
	// most rotated relative to true north, so it is where the convergence correction has to do the
	// most work and where getting it wrong is visible.
	const Rig rig = makeRig(90.0);
	const LandingGeometry::Result result = run(rig);

	if (!result.valid) {
		report("criterion1_convergence_is_reported_and_explains_raw_course", false, "derivation was rejected");
		return;
	}

	const double raw = wrapPi(LandingGeometry::bearingRad(result.tangent_latitude_deg, result.tangent_longitude_deg,
				  result.land_latitude_deg, result.land_longitude_deg) - rig.heading_rad);

	const double convergence_at_tangent = wrapPi(degreesToRadians(result.tangent_longitude_deg - kOriginLongitudeDeg))
					      * std::sin(degreesToRadians(result.tangent_latitude_deg));
	const double convergence_at_land = wrapPi(degreesToRadians(result.land_longitude_deg - kOriginLongitudeDeg))
					   * std::sin(degreesToRadians(result.land_latitude_deg));

	const double residual_with_tangent = std::fabs(raw - convergence_at_tangent);
	const double residual_with_land = std::fabs(raw - convergence_at_land);

	// The correction reported must be the one the derivation applied, and it must be the tangent
	// point's, because that is where this bearing is measured. The landing point's convergence is
	// off by the convergence difference across the approach, which for an east-west approach is
	// four orders of magnitude larger.
	const bool ok = std::isfinite(result.meridian_convergence_rad)
			&& std::fabs(result.meridian_convergence_rad - convergence_at_tangent) <= 1.0e-12
			&& residual_with_tangent <= 1.0e-6
			&& residual_with_land > 100.0 * std::fmax(residual_with_tangent, 1.0e-12);

	expectTrue("criterion1_convergence_is_reported_and_explains_raw_course", ok,
		   "the reported convergence is not the tangent point's, or does not explain the raw course residual");
}

void checkHeadingsAndWrap()
{
	const double cardinal[] = {0.0, 90.0, 180.0, 270.0};
	bool cardinal_ok = true;
	double worst_course_error = 0.0;

	for (double heading_deg : cardinal) {
		const Rig rig = makeRig(heading_deg);
		const LandingGeometry::Result result = run(rig);

		if (!result.valid) {
			cardinal_ok = false;
			continue;
		}

		const double land_error = std::hypot(result.land_local.north_m - rig.expectedLandLocal.north_m,
						     result.land_local.east_m - rig.expectedLandLocal.east_m);

		if (land_error > kPlacementToleranceM
		    || std::fabs(result.along_track_m - kExpectedAlongTrackM) > kPlacementToleranceM) {
			cardinal_ok = false;
		}

		worst_course_error = std::fmax(worst_course_error, std::fabs(result.course_error_rad));
	}

	expectTrue("criterion2_cardinal_headings", cardinal_ok,
		   "a cardinal heading did not produce the expected projection");

	const double oblique[] = {30.0, 37.0, 135.0, 225.0, 315.0};
	bool oblique_ok = true;

	for (double heading_deg : oblique) {
		const Rig rig = makeRig(heading_deg);
		const LandingGeometry::Result result = run(rig);

		if (!result.valid) {
			oblique_ok = false;
			continue;
		}

		const double land_error = std::hypot(result.land_local.north_m - rig.expectedLandLocal.north_m,
						     result.land_local.east_m - rig.expectedLandLocal.east_m);

		if (land_error > kPlacementToleranceM
		    || std::fabs(result.along_track_m - kExpectedAlongTrackM) > kPlacementToleranceM) {
			oblique_ok = false;
		}

		worst_course_error = std::fmax(worst_course_error, std::fabs(result.course_error_rad));
	}

	expectTrue("criterion2_oblique_headings", oblique_ok,
		   "an oblique heading did not produce the expected projection");

	// The measured residual behind the documented `course_tolerance_rad`, asserted rather than
	// merely stated: over all nine headings above it stays three orders inside the bound.
	char detail[160];
	std::snprintf(detail, sizeof(detail), "worst_course_error_rad=%.6g", worst_course_error);
	expectTrue("criterion2_measured_course_residual_within_documented_bound", worst_course_error <= 1.0e-7,
		   detail);

	// A yaw reported a full turn away is the same yaw. Both directions.
	const Rig reference = makeRig(37.0);
	const LandingGeometry::Result reference_result = run(reference);

	Rig above = makeRig(37.0);
	above.session.handoff_heading_rad = reference.heading_rad + kTwoPi;
	const LandingGeometry::Result above_result = run(above);

	Rig below = makeRig(37.0);
	below.session.handoff_heading_rad = reference.heading_rad - kTwoPi;
	const LandingGeometry::Result below_result = run(below);

	const bool wrap_ok = reference_result.valid && above_result.valid && below_result.valid
			     && std::fabs(above_result.approach_bearing_rad - reference_result.approach_bearing_rad) <= 1.0e-12
			     && std::fabs(above_result.land_local.north_m - reference_result.land_local.north_m) <= kGeometryToleranceM
			     && std::fabs(above_result.land_local.east_m - reference_result.land_local.east_m) <= kGeometryToleranceM
			     && std::fabs(above_result.loiter_center_local.north_m - reference_result.loiter_center_local.north_m)
			     <= kGeometryToleranceM;

	expectTrue("criterion2_yaw_wrap_above_two_pi", wrap_ok,
		   "a yaw of psi + 2pi did not reproduce the psi geometry");

	const bool wrap_below_ok = reference_result.valid && below_result.valid
				   && std::fabs(below_result.approach_bearing_rad - reference_result.approach_bearing_rad) <= 1.0e-12
				   && std::fabs(below_result.land_local.north_m - reference_result.land_local.north_m) <= kGeometryToleranceM
				   && std::fabs(below_result.loiter_center_local.east_m - reference_result.loiter_center_local.east_m)
				   <= kGeometryToleranceM;

	expectTrue("criterion2_yaw_wrap_below_minus_two_pi", wrap_below_ok,
		   "a yaw of psi - 2pi did not reproduce the psi geometry");
}

void checkLoiterDirections()
{
	// Positive uploaded radius is clockwise, negative is counter-clockwise (PX4 takes the direction
	// from the sign).
	const Rig clockwise_rig = makeRig(37.0, +kLoiterRadiusM);
	const Rig counter_rig = makeRig(37.0, -kLoiterRadiusM);

	const LandingGeometry::Result clockwise = run(clockwise_rig);
	const LandingGeometry::Result counter = run(counter_rig);

	expectTrue("criterion2_both_loiter_directions_valid",
		   clockwise.valid && counter.valid
		   && !clockwise.loiter_counter_clockwise && counter.loiter_counter_clockwise,
		   "one of the two uploaded loiter directions was rejected or misread");

	if (!clockwise.valid || !counter.valid) {
		report("criterion2_loiter_direction_sign_mirrors_center", false, "a direction was rejected");
		report("criterion2_tangent_at_radius_from_center", false, "a direction was rejected");
		report("criterion2_exit_course_is_tangent_to_orbit", false, "a direction was rejected");
		report("criterion2_native_tangent_sign_matches_direction", false, "a direction was rejected");
		report("criterion2_wrong_direction_native_tangent_differs", false, "a direction was rejected");
		return;
	}

	// The two centres are mirror images across the approach line: equal and opposite offsets from
	// the tangent point, and the tangent point itself is identical.
	const double mirror_north = clockwise.loiter_center_local.north_m + counter.loiter_center_local.north_m
				    - 2.0 * clockwise.tangent_local.north_m;
	const double mirror_east = clockwise.loiter_center_local.east_m + counter.loiter_center_local.east_m
				   - 2.0 * clockwise.tangent_local.east_m;

	expectTrue("criterion2_loiter_direction_sign_mirrors_center",
		   std::fabs(mirror_north) <= kGeometryToleranceM && std::fabs(mirror_east) <= kGeometryToleranceM
		   && std::fabs(clockwise.tangent_local.north_m - counter.tangent_local.north_m) <= kGeometryToleranceM
		   && std::fabs(clockwise.tangent_local.east_m - counter.tangent_local.east_m) <= kGeometryToleranceM,
		   "the two loiter directions did not produce mirrored orbit centres about the same tangent point");

	bool radius_ok = true;
	bool tangent_ok = true;

	const LandingGeometry::Result *both[2] = {&clockwise, &counter};

	for (const LandingGeometry::Result *result : both) {
		const double center_to_tangent = std::hypot(result->tangent_local.north_m - result->loiter_center_local.north_m,
						 result->tangent_local.east_m - result->loiter_center_local.east_m);

		if (std::fabs(center_to_tangent - kLoiterRadiusM) > kGeometryToleranceM) {
			radius_ok = false;
		}

		// A tangential exit means the exit course is perpendicular to the radius at T: the straight
		// line from the tangent point to the landing target touches the orbit there and does not
		// cut it.
		const double radial_north = result->tangent_local.north_m - result->loiter_center_local.north_m;
		const double radial_east = result->tangent_local.east_m - result->loiter_center_local.east_m;
		const double course_north = result->land_local.north_m - result->tangent_local.north_m;
		const double course_east = result->land_local.east_m - result->tangent_local.east_m;
		const double dot = radial_north * course_north + radial_east * course_east;

		if (std::fabs(dot) > 1.0e-6 * kLoiterRadiusM * std::fmax(1.0, result->approach_length_m)) {
			tangent_ok = false;
		}
	}

	expectTrue("criterion2_tangent_at_radius_from_center", radius_ok,
		   "the tangent point is not one loiter radius from the derived orbit centre");
	expectTrue("criterion2_exit_course_is_tangent_to_orbit", tangent_ok,
		   "the exit course from the tangent point is not perpendicular to the orbit radius");

	// PX4's own tangent construction, run for the direction each result claims, must reproduce the
	// derived tangent point.
	const LandingGeometry::Vec2 native_clockwise = LandingGeometry::nativeTangentPoint(
				clockwise.loiter_center_local, clockwise.land_local, kLoiterRadiusM, false);
	const LandingGeometry::Vec2 native_counter = LandingGeometry::nativeTangentPoint(
				counter.loiter_center_local, counter.land_local, kLoiterRadiusM, true);

	const double native_error = std::fmax(
					    std::hypot(native_clockwise.north_m - clockwise.tangent_local.north_m,
						       native_clockwise.east_m - clockwise.tangent_local.east_m),
					    std::hypot(native_counter.north_m - counter.tangent_local.north_m,
						       native_counter.east_m - counter.tangent_local.east_m));

	expectNear("criterion2_native_tangent_sign_matches_direction", native_error, 0.0, 1.0e-9);

	// ... and the other direction must *not* reproduce it, which is what makes the sign
	// load-bearing rather than decorative. The two roots are the two points where the orbit meets a
	// tangent line from the landing target, separated from each other by `2 R sin(acos(R / |C-F|))`
	// -- not by a diameter, because the tangent line is not a diameter: at this approach length the
	// half-angle is 86.6 degrees, so the separation is 149.74 m rather than the 150 m a diameter
	// would give, and a sign error would put the exit almost 150 m from where it belongs.
	const LandingGeometry::Vec2 wrong_clockwise = LandingGeometry::nativeTangentPoint(
				clockwise.loiter_center_local, clockwise.land_local, kLoiterRadiusM, true);
	const double wrong_error = std::hypot(wrong_clockwise.north_m - clockwise.tangent_local.north_m,
					      wrong_clockwise.east_m - clockwise.tangent_local.east_m);

	const double half_angle = std::acos(kLoiterRadiusM / clockwise.loiter_range_m);
	const double expected_separation = 2.0 * kLoiterRadiusM * std::sin(half_angle);

	expectTrue("criterion2_wrong_direction_native_tangent_differs",
		   std::fabs(wrong_error - expected_separation) <= 1.0e-6 && wrong_error >= kLoiterRadiusM,
		   "the opposite loiter direction reproduced the same tangent point, so the sign is not load-bearing");
}

void checkPatternSemantics()
{
	const Rig rig = makeRig(37.0, -kLoiterRadiusM);
	const LandingGeometry::Result result = run(rig);

	if (!result.valid) {
		report("criterion2_preserved_radius_altitudes_and_indices", false, "derivation was rejected");
		report("criterion2_approach_length_satisfies_glide_slope", false, "derivation was rejected");
		report("criterion2_loiter_range_identity", false, "derivation was rejected");
		report("criterion2_native_exit_course_reachable", false, "derivation was rejected");
		report("glide_slope_bound_matches_native_semantics", false, "derivation was rejected");
		report("rollout_available_matches_rectangle_geometry", false, "derivation was rejected");
		return;
	}

	// Nothing uploaded is adjusted to make a solution exist: the signed radius, both altitudes, both
	// indices and both flags come back exactly as they went in.
	expectTrue("criterion2_preserved_radius_altitudes_and_indices",
		   result.preserved_loiter_radius_m == -kLoiterRadiusM
		   && result.preserved_loiter_altitude_m == kLoiterAltitudeM
		   && result.preserved_land_altitude_m == kLandAltitudeM
		   && result.loiter_index == rig.pattern.loiter_index
		   && result.land_index == rig.pattern.land_index
		   && result.loiter_exit_xtrack == rig.pattern.loiter_exit_xtrack
		   && result.force_heading == rig.pattern.force_heading
		   && result.loiter_radius_m == kLoiterRadiusM,
		   "an uploaded value did not survive the derivation unchanged");

	// L is the glide-slope length for the preserved altitude difference, backed off by the margin --
	// and the slope PX4 will fly is therefore inside the bound it clamps to, not on it.
	const double expected_length = kLoiterAltitudeM / std::tan(degreesToRadians(kFwLndAngDeg - kGlideSlopeMarginDeg));
	const double max_slope = std::tan(degreesToRadians(kFwLndAngDeg));

	expectTrue("criterion2_approach_length_satisfies_glide_slope",
		   std::fabs(result.approach_length_m - expected_length) <= 1.0e-6
		   && result.approach_height_m == kLoiterAltitudeM - kLandAltitudeM
		   && result.glide_slope <= max_slope
		   && std::fabs(result.glide_slope - result.approach_height_m / result.approach_length_m) <= 1.0e-12,
		   "the derived approach length is not the glide-slope length for the preserved altitudes");

	// The navigator's upload gate computes the approach length as sqrt(|C-F|^2 - R^2); the
	// construction has to be the same triangle.
	const double expected_range = std::hypot(result.approach_length_m, kLoiterRadiusM);
	const double recovered_length = std::sqrt(expected_range * expected_range - kLoiterRadiusM * kLoiterRadiusM);

	expectTrue("criterion2_loiter_range_identity",
		   std::fabs(result.loiter_range_m - expected_range) <= 1.0e-6
		   && std::fabs(recovered_length - result.approach_length_m) <= 1.0e-6,
		   "|C-F| is not sqrt(L^2 + R^2), so the navigator's approach-length identity does not hold");

	// PX4 only enforces the exit course above 1.05 R.
	expectTrue("criterion2_native_exit_course_reachable",
		   result.loiter_range_m > rig.limits.exit_course_radius_factor * kLoiterRadiusM,
		   "the landing target is not outside the radius PX4 needs for the exit-course check");

	// The bound is the mode manager's, not the navigator's looser +0.1 deg upload buffer: L*tan(ang)
	// must already cover H, so PX4 never shortens the approach at runtime.
	expectTrue("glide_slope_bound_matches_native_semantics",
		   result.approach_length_m * max_slope >= result.approach_height_m,
		   "the derived approach is steeper than FW_LND_ANG, so PX4 would shorten it and break the tangent alignment");

	// Rollout is a runway length, computed by walking the approach course to the rectangle edge.
	const double expected_rollout = kRunwayLengthM / 2.0 - kExpectedLandStationM;
	expectNear("rollout_available_matches_rectangle_geometry", result.rollout_available_m, expected_rollout,
		   kPlacementToleranceM);
}

void checkProjectionRejections()
{
	// A ahead of P along the approach course: nothing to project backwards onto.
	{
		const Rig rig = makeRig(37.0, kLoiterRadiusM, kHandoffStationM, kPreArmLateralM, kPreArmStationM,
					kHandoffLateralM);
		expectReject("criterion3_reject_projection_not_backward", run(rig),
			     LandingGeometry::REASON_PROJECTION_NOT_BACKWARD);
	}

	// Behind, but by less than the minimum separation.
	{
		const Rig rig = makeRig(37.0, kLoiterRadiusM, kPreArmStationM, kPreArmLateralM, kPreArmStationM + 0.5,
					kHandoffLateralM);
		expectReject("criterion3_reject_projection_too_short", run(rig),
			     LandingGeometry::REASON_PROJECTION_TOO_SHORT);
	}

	// Exactly at the minimum separation is the boundary and must be accepted.
	{
		const Rig rig = makeRig(37.0, kLoiterRadiusM, kPreArmStationM, kPreArmLateralM, kPreArmStationM + 1.0,
					kHandoffLateralM);
		const LandingGeometry::Result result = run(rig);

		expectTrue("criterion3_accept_projection_at_minimum_separation",
			   result.valid
			   && std::fabs(result.along_track_m - rig.limits.minimum_separation_m) <= kPlacementToleranceM,
			   "a projection exactly at the documented minimum separation was rejected");
	}
}

void checkSessionRejections()
{
	{
		Rig rig = makeRig(37.0);
		rig.session.valid = false;
		expectReject("criterion3_reject_session_invalid", run(rig), LandingGeometry::REASON_SESSION_INVALID);
	}

	{
		Rig rig = makeRig(37.0);
		rig.session.px4_boot_nonce = 0;
		expectReject("criterion3_reject_session_without_boot_identity", run(rig),
			     LandingGeometry::REASON_SESSION_INVALID);
	}

	{
		Rig rig = makeRig(37.0);
		rig.session.pre_arm.valid = false;
		expectReject("criterion3_reject_missing_pre_arm_capture", run(rig),
			     LandingGeometry::REASON_PRE_ARM_CAPTURE_INVALID);
	}

	{
		Rig rig = makeRig(37.0);
		rig.session.handoff.valid = false;
		expectReject("criterion3_reject_missing_handoff_capture", run(rig),
			     LandingGeometry::REASON_HANDOFF_CAPTURE_INVALID);
	}

	// Handoff older than the input TTL.
	{
		Rig rig = makeRig(37.0);
		rig.now_us = rig.session.handoff.timestamp + rig.limits.input_ttl_us + 1;
		expectReject("criterion3_reject_stale_handoff", run(rig), LandingGeometry::REASON_INPUT_STALE);
	}

	// A capture stamped in the future cannot be aged, and on a monotonic clock cannot happen.
	{
		Rig rig = makeRig(37.0);
		rig.now_us = rig.session.handoff.timestamp - 1;
		expectReject("criterion3_reject_future_stamped_handoff", run(rig), LandingGeometry::REASON_INPUT_STALE);
	}

	// Two captures from different estimator frames.
	{
		Rig rig = makeRig(37.0);
		rig.session.handoff.origin.xy_reset_counter = rig.origin.xy_reset_counter + 1;
		expectReject("criterion3_reject_mismatched_origins", run(rig), LandingGeometry::REASON_ORIGIN_MISMATCH);
	}

	// One capture whose local pair and WGS84 pair come from different places: the local pair is
	// shifted, so reprojecting it cannot reproduce the WGS84 pair it carries.
	{
		Rig rig = makeRig(37.0);
		rig.session.handoff.local_x_m += 250.0f;
		expectReject("criterion3_reject_capture_from_another_frame", run(rig),
			     LandingGeometry::REASON_ORIGIN_MISMATCH);
	}
}

void checkGlideAndDistanceRejections()
{
	// Exit-course unreachable: the target is not far enough outside the orbit for PX4 to enforce the
	// exit. L is ~1271 m, so the 1.05 R threshold is crossed at R ~ 3969 m.
	{
		const Rig rig = makeRig(37.0, 5000.0);
		expectReject("criterion3_reject_infeasible_tangent", run(rig),
			     LandingGeometry::REASON_EXIT_COURSE_UNREACHABLE);
	}

	// FW_LND_ANG is a live parameter with a documented 1 to 45 degree range.
	{
		Rig low = makeRig(37.0);
		low.limits.fw_lnd_ang_deg = 0.5;
		expectReject("criterion3_reject_glide_slope_bound_below_range", run(low),
			     LandingGeometry::REASON_GLIDE_SLOPE_INVALID);

		Rig high = makeRig(37.0);
		high.limits.fw_lnd_ang_deg = 50.0;
		expectReject("criterion3_reject_glide_slope_bound_above_range", run(high),
			     LandingGeometry::REASON_GLIDE_SLOPE_INVALID);

		// A NaN bound must not be read as "no bound".
		Rig missing = makeRig(37.0);
		missing.limits.fw_lnd_ang_deg = NAN;
		expectReject("criterion3_reject_glide_slope_bound_absent", run(missing),
			     LandingGeometry::REASON_GLIDE_SLOPE_INVALID);
	}

	// A margin that is negative, or that swallows the bound, would let the derived slope exceed what
	// PX4 clamps to.
	{
		Rig negative = makeRig(37.0);
		negative.limits.glide_slope_margin_deg = -0.5;
		expectReject("criterion3_reject_negative_glide_slope_margin", run(negative),
			     LandingGeometry::REASON_GLIDE_SLOPE_INVALID);

		Rig swallows = makeRig(37.0);
		swallows.limits.glide_slope_margin_deg = kFwLndAngDeg;
		expectReject("criterion3_reject_glide_slope_margin_swallowing_bound", run(swallows),
			     LandingGeometry::REASON_GLIDE_SLOPE_INVALID);
	}

	// The implied approach does not fit in the declared available approach distance.
	{
		Rig rig = makeRig(37.0);
		rig.limits.maximum_approach_length_m = glideSlopeApproachLengthM() - 1.0;
		expectReject("criterion3_reject_insufficient_approach_distance", run(rig),
			     LandingGeometry::REASON_APPROACH_DISTANCE_UNAVAILABLE);
	}

	// Rollout: 595 m is available beyond F, so 700 m required is infeasible.
	{
		Rig rig = makeRig(37.0);
		rig.runway.required_rollout_m = 700.0;
		expectReject("criterion3_reject_insufficient_rollout", run(rig),
			     LandingGeometry::REASON_INSUFFICIENT_ROLLOUT_DISTANCE);
	}

	// Non-finite inputs must be refused rather than propagated.
	{
		Rig rig = makeRig(37.0);
		rig.session.pre_arm.local_y_m = NAN;
		expectReject("criterion3_reject_non_finite_capture", run(rig), LandingGeometry::REASON_NON_FINITE_INPUT);
	}

	{
		Rig rig = makeRig(37.0);
		rig.session.handoff_heading_rad = NAN;
		expectReject("criterion3_reject_non_finite_heading", run(rig), LandingGeometry::REASON_HEADING_INVALID);
	}
}

void checkRunwayRejections()
{
	{
		Rig rig = makeRig(37.0);
		rig.runway.valid = false;
		expectReject("criterion4_reject_runway_absent", run(rig), LandingGeometry::REASON_RUNWAY_GEOMETRY_ABSENT);
	}

	{
		Rig zero_length = makeRig(37.0);
		zero_length.runway.length_m = 0.0;
		expectReject("criterion4_reject_runway_zero_length", run(zero_length),
			     LandingGeometry::REASON_RUNWAY_GEOMETRY_INVALID);

		Rig negative_width = makeRig(37.0);
		negative_width.runway.width_m = -40.0;
		expectReject("criterion4_reject_runway_negative_width", run(negative_width),
			     LandingGeometry::REASON_RUNWAY_GEOMETRY_INVALID);

		Rig bad_anchor = makeRig(37.0);
		bad_anchor.runway.anchor_latitude_deg = NAN;
		expectReject("criterion4_reject_runway_absent_anchor", run(bad_anchor),
			     LandingGeometry::REASON_RUNWAY_GEOMETRY_INVALID);

		Rig impossible_latitude = makeRig(37.0);
		impossible_latitude.runway.anchor_latitude_deg = 91.0;
		expectReject("criterion4_reject_runway_impossible_latitude", run(impossible_latitude),
			     LandingGeometry::REASON_RUNWAY_GEOMETRY_INVALID);
	}

	{
		Rig negative = makeRig(37.0);
		negative.runway.lateral_margin_m = -1.0;
		expectReject("criterion4_reject_negative_runway_margin", run(negative),
			     LandingGeometry::REASON_RUNWAY_MARGIN_INVALID);

		// Margins that swallow the rectangle leave nothing to be contained in.
		Rig swallows = makeRig(37.0);
		swallows.runway.lateral_margin_m = kRunwayWidthM / 2.0;
		expectReject("criterion4_reject_margin_swallowing_runway", run(swallows),
			     LandingGeometry::REASON_RUNWAY_MARGIN_INVALID);

		Rig no_rollout_declared = makeRig(37.0);
		no_rollout_declared.runway.required_rollout_m = NAN;
		expectReject("criterion4_reject_rollout_requirement_absent", run(no_rollout_declared),
			     LandingGeometry::REASON_RUNWAY_MARGIN_INVALID);
	}

	// Containment, one point at a time. The runway spans stations -450..450 and laterals -20..20.
	{
		Rig pre_arm_out = makeRig(37.0, kLoiterRadiusM, 600.0, 0.0, 700.0, 0.0);
		expectReject("criterion4_reject_pre_arm_outside_runway", run(pre_arm_out),
			     LandingGeometry::REASON_PRE_ARM_OUTSIDE_RUNWAY);

		Rig handoff_out = makeRig(37.0, kLoiterRadiusM, -150.0, 0.0, 600.0, 0.0);
		expectReject("criterion4_reject_handoff_outside_runway", run(handoff_out),
			     LandingGeometry::REASON_HANDOFF_OUTSIDE_RUNWAY);

		// A and P are inside, but the target is not. This case cannot be built by placing the
		// captures alone: the target sits at the pre-Arm station and the handoff lateral offset, so
		// it leaves the rectangle exactly when one of the captures would have. It takes a handoff
		// heading at the edge of the parallel tolerance to swing the back-projection out sideways,
		// which is the situation the containment check on the target exists for.
		{
			Rig land_out = makeRig(37.0, kLoiterRadiusM, -400.0, 15.0, 0.0, 15.0);
			land_out.session.handoff_heading_rad = degreesToRadians(37.0 + 4.99);
			expectReject("criterion4_reject_land_target_outside_runway", run(land_out),
				     LandingGeometry::REASON_LAND_TARGET_OUTSIDE_RUNWAY);
		}

		// Inside the rectangle but inside the lateral safety margin is still outside.
		Rig in_margin = makeRig(37.0, kLoiterRadiusM, -150.0, 19.5, -100.0, 19.5);
		expectReject("criterion4_reject_capture_inside_safety_margin", run(in_margin),
			     LandingGeometry::REASON_PRE_ARM_OUTSIDE_RUNWAY);
	}

	// The handoff heading must be approximately parallel to the runway length axis. A 45 degree
	// cross-runway handoff is not.
	{
		Rig rig = makeRig(37.0);
		rig.session.handoff_heading_rad = degreesToRadians(37.0 + 45.0);
		expectReject("criterion4_reject_heading_not_parallel_to_runway", run(rig),
			     LandingGeometry::REASON_RUNWAY_HEADING_INCOMPATIBLE);
	}

	// The opposite direction along the same strip is legal: the runway is a strip, not a vector. The
	// heading is anti-parallel to the runway heading, so the axis comparison must read as parallel
	// while the derived approach course stays the anti-parallel one it was given.
	{
		Rig rig = makeRig(37.0, kLoiterRadiusM, 150.0, 2.0, 120.0, 6.0);
		rig.session.handoff_heading_rad = degreesToRadians(37.0 + 180.0);
		const LandingGeometry::Result result = run(rig);

		const double course_error = std::fabs(wrapPi(result.approach_bearing_rad - rig.session.handoff_heading_rad));

		expectTrue("criterion4_accept_reciprocal_approach_direction",
			   result.valid && course_error <= 1.0e-12
			   && std::fabs(result.runway_heading_error_rad) <= rig.limits.runway_heading_tolerance_rad,
			   "approaching the runway from the opposite end was rejected or its course was not preserved");
	}
}

void checkClearanceRejections()
{
	{
		Rig rig = makeRig(37.0);
		rig.clearance.valid = false;
		expectReject("criterion4_reject_clearance_absent", run(rig), LandingGeometry::REASON_CLEARANCE_ABSENT);
	}

	{
		Rig unset = makeRig(37.0);
		unset.clearance.max_corridor_elevation_m = NAN;
		expectReject("criterion4_reject_clearance_elevation_absent", run(unset),
			     LandingGeometry::REASON_CLEARANCE_INVALID);

		Rig negative = makeRig(37.0);
		negative.clearance.required_clearance_m = -1.0;
		expectReject("criterion4_reject_negative_required_clearance", run(negative),
			     LandingGeometry::REASON_CLEARANCE_INVALID);

		// A touchdown zone at least as long as the approach leaves no corridor to check.
		Rig whole = makeRig(37.0);
		whole.clearance.touchdown_zone_m = glideSlopeApproachLengthM() + 1.0;
		expectReject("criterion4_reject_touchdown_zone_covering_approach", run(whole),
			     LandingGeometry::REASON_CLEARANCE_INVALID);
	}

	// A high point that reaches into the glide path: at the corridor edge the path is only
	// 50/1271 * 100 = 3.9 m above the landing elevation, so a 10 m high point with 5 m of required
	// clearance does not fit.
	{
		Rig rig = makeRig(37.0);
		rig.clearance.max_corridor_elevation_m = 10.0;
		expectReject("criterion4_reject_clearance_violated", run(rig), LandingGeometry::REASON_CLEARANCE_VIOLATED);
	}

	// ... and a high point that just fits is accepted, so the check is a bound and not a ban. The
	// permission threshold is taken from a first pass rather than from the formulas directly, so the
	// case lands next to the real boundary whatever the approach length works out to be.
	{
		Rig probe = makeRig(37.0);
		probe.clearance.max_corridor_elevation_m = -1.0e6; // accept anything, to read the approach length
		const LandingGeometry::Result probe_result = run(probe);

		if (!probe_result.valid) {
			report("criterion4_accept_clearance_at_margin", false, "the permissive probe scenario was rejected");

		} else {
			const double corridor_edge_altitude = kLandAltitudeM
							      + (probe.clearance.touchdown_zone_m / probe_result.approach_length_m) * kLoiterAltitudeM;

			Rig rig = makeRig(37.0);
			rig.clearance.max_corridor_elevation_m = corridor_edge_altitude - rig.clearance.required_clearance_m - 0.01;
			expectTrue("criterion4_accept_clearance_at_margin", run(rig).valid,
				   "a corridor high point just inside the required clearance was rejected");
		}
	}
}

void checkPatternRejections()
{
	{
		Rig rig = makeRig(37.0);
		rig.pattern.valid = false;
		expectReject("criterion4_reject_pattern_absent", run(rig), LandingGeometry::REASON_PATTERN_ABSENT);
	}

	{
		Rig rig = makeRig(37.0);
		rig.pattern.land_index = rig.pattern.loiter_index + 2;
		expectReject("criterion4_reject_mission_index_gap", run(rig),
			     LandingGeometry::REASON_MISSION_INDEX_INVALID);
	}

	{
		Rig rig = makeRig(37.0);
		rig.pattern.predecessor_is_loiter_to_alt = false;
		expectReject("criterion4_reject_predecessor_unsupported", run(rig),
			     LandingGeometry::REASON_PREDECESSOR_UNSUPPORTED);
	}

	// Without the tangent-exit request PX4 keeps the orbit centre as the setpoint preceding LAND,
	// so the derived tangent would never be flown.
	{
		Rig rig = makeRig(37.0);
		rig.pattern.loiter_exit_xtrack = false;
		expectReject("criterion4_reject_loiter_exit_xtrack_disabled", run(rig),
			     LandingGeometry::REASON_LOITER_EXIT_XTRACK_DISABLED);
	}

	// Without force_heading PX4 leaves the orbit as soon as the altitude is reached, at an arbitrary
	// phase, so the approach entrance is not the derived tangent point.
	{
		Rig rig = makeRig(37.0);
		rig.pattern.force_heading = false;
		expectReject("criterion4_reject_force_heading_disabled", run(rig),
			     LandingGeometry::REASON_FORCE_HEADING_DISABLED);
	}

	// A zero radius carries no direction and no orbit.
	{
		Rig rig = makeRig(37.0, 0.0);
		expectReject("criterion4_reject_zero_loiter_radius", run(rig),
			     LandingGeometry::REASON_LOITER_RADIUS_INVALID);

		Rig absent = makeRig(37.0);
		absent.pattern.loiter_radius_m = NAN;
		expectReject("criterion4_reject_absent_loiter_radius", run(absent),
			     LandingGeometry::REASON_NON_FINITE_INPUT);
	}

	// The LAND item must be strictly below the loiter item.
	{
		Rig level = makeRig(37.0);
		level.pattern.land_altitude_m = kLoiterAltitudeM;
		expectReject("criterion4_reject_level_altitudes", run(level),
			     LandingGeometry::REASON_APPROACH_ALTITUDE_INVALID);

		Rig inverted = makeRig(37.0);
		inverted.pattern.land_altitude_m = kLoiterAltitudeM + 10.0;
		expectReject("criterion4_reject_inverted_altitudes", run(inverted),
			     LandingGeometry::REASON_APPROACH_ALTITUDE_INVALID);
	}
}

void checkReasonSurface()
{
	// Every reason the enum defines must have a distinct, non-empty, snake_case token and a
	// non-empty sentence, because these are what an operator sees.
	const uint8_t highest_reason = LandingGeometry::REASON_TANGENT_INCONSISTENT;

	bool tokens_ok = true;
	bool text_ok = true;
	bool distinct_ok = true;

	for (uint8_t reason = LandingGeometry::REASON_NONE; reason <= highest_reason; reason++) {
		const char *token = LandingGeometry::reasonToken(reason);
		const char *text = LandingGeometry::reasonText(reason);

		if (token == nullptr || token[0] == '\0' || std::strcmp(token, "unknown") == 0) {
			tokens_ok = false;
		}

		if (text == nullptr || text[0] == '\0') {
			text_ok = false;
		}

		for (uint8_t other = LandingGeometry::REASON_NONE; other < reason; other++) {
			if (std::strcmp(token, LandingGeometry::reasonToken(other)) == 0) {
				distinct_ok = false;
			}

			if (std::strcmp(text, LandingGeometry::reasonText(other)) == 0) {
				distinct_ok = false;
			}
		}

		// Snake case, so the token can travel as a status field without a second spelling.
		for (const char *c = token; *c != '\0'; c++) {
			const bool legal = (*c >= 'a' && *c <= 'z') || (*c >= '0' && *c <= '9') || *c == '_';

			if (!legal) {
				tokens_ok = false;
			}
		}
	}

	expectTrue("reasons_have_operator_visible_tokens_and_text", tokens_ok && text_ok,
		   "a reason has no usable token or sentence");
	expectTrue("reason_tokens_and_text_are_distinct", distinct_ok,
		   "two reasons share a token or a sentence");

	// An out-of-range reason must degrade to something printable rather than to a null pointer.
	expectTrue("unknown_reason_has_fallback",
		   LandingGeometry::reasonToken(highest_reason + 1) != nullptr
		   && LandingGeometry::reasonToken(255) != nullptr
		   && LandingGeometry::reasonText(highest_reason + 1) != nullptr
		   && LandingGeometry::reasonText(255) != nullptr,
		   "an unrecognised reason produced a null or empty surface");
}

} // namespace

// The numbers the derivation produced for one oblique scenario, printed so the driving test module
// can rebuild the same chain from `A`, `P` and the yaw in a second, independent implementation and
// compare. The checks above validate the production code against expectations that were placed on
// the runway by construction; this block lets a *different language* redo the arithmetic, which is
// what catches a transcription error that is self-consistent inside the C++.
//
// Emitted as `%.17g` so the values round-trip exactly through the text and a comparison can be made
// at full double precision rather than at print precision.
void publishCrossCheckValues()
{
	const Rig rig = makeRig(37.0);
	const LandingGeometry::Result result = run(rig);

	struct Named {
		const char *name;
		double value;
	};

	const Named values[] = {
		{"heading_rad", rig.heading_rad},
		{"pre_arm_north_m", static_cast<double>(rig.session.pre_arm.local_x_m)},
		{"pre_arm_east_m", static_cast<double>(rig.session.pre_arm.local_y_m)},
		{"handoff_north_m", static_cast<double>(rig.session.handoff.local_x_m)},
		{"handoff_east_m", static_cast<double>(rig.session.handoff.local_y_m)},
		{"loiter_radius_m", result.loiter_radius_m},
		{"loiter_counter_clockwise", result.loiter_counter_clockwise ? 1.0 : 0.0},
		{"loiter_altitude_m", rig.pattern.loiter_altitude_m},
		{"land_altitude_m", rig.pattern.land_altitude_m},
		{"fw_lnd_ang_deg", rig.limits.fw_lnd_ang_deg},
		{"glide_slope_margin_deg", rig.limits.glide_slope_margin_deg},
		{"exit_course_radius_factor", rig.limits.exit_course_radius_factor},
		{"along_track_m", result.along_track_m},
		{"approach_length_m", result.approach_length_m},
		{"land_north_m", result.land_local.north_m},
		{"land_east_m", result.land_local.east_m},
		{"tangent_north_m", result.tangent_local.north_m},
		{"tangent_east_m", result.tangent_local.east_m},
		{"center_north_m", result.loiter_center_local.north_m},
		{"center_east_m", result.loiter_center_local.east_m},
		{"loiter_range_m", result.loiter_range_m},
		{"approach_bearing_rad", result.approach_bearing_rad},
		{"course_error_rad", result.course_error_rad},
		{"meridian_convergence_rad", result.meridian_convergence_rad},
		{"origin_latitude_deg", kOriginLatitudeDeg},
		{"origin_longitude_deg", kOriginLongitudeDeg},
		{"land_latitude_deg", result.land_latitude_deg},
		{"land_longitude_deg", result.land_longitude_deg},
		{"tangent_latitude_deg", result.tangent_latitude_deg},
		{"tangent_longitude_deg", result.tangent_longitude_deg},
	};

	std::printf("VALUES begin\n");

	for (const Named &entry : values) {
		std::printf("VALUE %s %.17g\n", entry.name, entry.value);
	}

	// The counter-clockwise mirror of the same scenario: its orbit centre is the reflection of the
	// clockwise one through the tangent point, which is a relation a reader can check without
	// re-deriving anything.
	Rig mirrored = makeRig(37.0, -kLoiterRadiusM);
	const LandingGeometry::Result mirrored_result = run(mirrored);

	if (mirrored_result.valid) {
		std::printf("VALUE ccw_center_north_m %.17g\n", mirrored_result.loiter_center_local.north_m);
		std::printf("VALUE ccw_center_east_m %.17g\n", mirrored_result.loiter_center_local.east_m);
		std::printf("VALUE ccw_tangent_north_m %.17g\n", mirrored_result.tangent_local.north_m);
		std::printf("VALUE ccw_tangent_east_m %.17g\n", mirrored_result.tangent_local.east_m);
	}

	std::printf("VALUES end\n");
	std::fflush(stdout);
}

int main()
{
	checkCriterionOneBaseline();
	checkConvergenceModel();
	checkHeadingsAndWrap();
	checkLoiterDirections();
	checkPatternSemantics();
	checkProjectionRejections();
	checkSessionRejections();
	checkGlideAndDistanceRejections();
	checkRunwayRejections();
	checkClearanceRejections();
	checkPatternRejections();
	checkReasonSurface();

	// Every rejection above must also have published nothing a consumer could inject; the check is
	// aggregated here so a leak in any one case fails a single, clearly named observation.
	char detail[160];
	std::snprintf(detail, sizeof(detail), "examined=%d leaked=%d", g_rejections_examined,
		      g_rejections_that_leaked_a_target);
	expectTrue("rejections_publish_no_target",
		   g_rejections_examined >= 35 && g_rejections_that_leaked_a_target == 0, detail);

	publishCrossCheckValues();

	std::printf("SUMMARY checks=%d failures=%d\n", g_checks, g_failures);
	std::fflush(stdout);

	return g_failures == 0 ? 0 : 1;
}
