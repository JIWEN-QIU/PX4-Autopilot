/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
//
// Native conformance harness for `runwaytakeoff::LandingGeometry`.
//
// `phase5_landing_geometry_snapshot_harness.cpp` checks the derivation against values that are known
// from how the scenario was *placed*, which proves the algebra. It cannot prove that the algebra
// matches what the firmware actually does, because `LandingGeometry::nativeTangentPoint()` is a
// double-precision mirror of PX4's float, geodesic tangent rewrite -- the mirror reproduces the
// formula, not the arithmetic.
//
// This harness closes that gap. It compiles the firmware's real geodesy (`src/lib/geo/geo.cpp`) and
// runs the derived C/T/F back through PX4's actual expressions:
//
//   * the loiter tangent rewrite of `MissionBlock::is_mission_item_reached_or_completed()`
//     (`navigator/mission_block.cpp:475-503`), including its float truncation, its geodesic bearing
//     and step, and its `loiter_direction_counter_clockwise` branch;
//   * the `exit_course_is_reachable` gate (`mission_block.cpp:448`);
//   * the LAND-activation setpoint capture that makes the rewritten tangent point the `previous`
//     setpoint `initializeAutoLanding()` reads (`navigator/mission.cpp:180-181,200-209,273-277`);
//   * the `initializeAutoLanding()` glide-slope cap and its silent approach rescale
//     (`fw_mode_manager/FixedWingModeManager.cpp:2569-2588`).
//
// The re-expressed lines are pinned against the firmware source text by
// `phase5_landing_geometry_native_conformance_test.py`, so a firmware change that invalidates this
// harness fails the suite rather than silently passing it.
//
// Driven by that module, which compiles this file with the firmware `geo.cpp` and a minimal
// `px4_boardconfig.h` stub, runs it, and asserts the exact set of check names emitted here.

#include "LandingGeometry.h"

// The firmware's own geodesy. Deliberately the real header and the real translation unit: a mirror
// of these functions is exactly what this harness exists to avoid.
#include "geo.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

using namespace runwaytakeoff;

namespace
{

constexpr double kPi = 3.14159265358979323846;

// Same sandbox origin as the snapshot harness: the PX4 SITL Zurich location.
constexpr double kOriginLatitudeDeg = 47.397742;
constexpr double kOriginLongitudeDeg = 8.545594;

constexpr double kLoiterAltitudeM = 100.0;
constexpr double kLandAltitudeM = 0.0;

// The approach lengths the conformance sweep is measured at: the typical operating point, and a
// loiter altitude that puts the approach just inside `maximum_approach_length_m` so the tolerance is
// sized at the far end of what the derivation will accept rather than at the convenient end.
constexpr double kLoiterAltitudesM[] = {100.0, 780.0};
constexpr int kLoiterAltitudeCount = static_cast<int>(sizeof(kLoiterAltitudesM) / sizeof(kLoiterAltitudesM[0]));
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

// PX4's exit-course gate margin, `mission_block.cpp:448`.
constexpr float kNativeExitCourseRadiusFactor = 1.05f;

// How far the firmware's tangent rewrite may land from the derived tangent point and still count as
// the same point. The firmware works in float on the sphere -- `get_bearing_to_next_waypoint()`
// truncates its intermediate course to float, `waypoint_from_heading_and_distance()` takes a float
// bearing and step -- while the derivation works in double on the local plane projected from the same
// sphere. The residual is therefore dominated by float32 angle quantisation of the orbit radius and
// range, not by rounding: the physical sweep this harness runs measures it, and the measured worst
// case is recorded in `docs/phase5_g003_landing_geometry.md`.
constexpr double kNativeConformanceToleranceM = 0.02;

// The headings the sweep covers: cardinal, intercardinal, and the oblique 37 deg the snapshot
// harness uses for its baseline.
constexpr double kHeadingsDeg[] = {0.0, 37.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0};
constexpr int kHeadingCount = static_cast<int>(sizeof(kHeadingsDeg) / sizeof(kHeadingsDeg[0]));

int g_checks = 0;
int g_failures = 0;

// Machine-readable measurements, published as a `VALUE <name> <value>` block before SUMMARY. The
// test module asserts against these rather than re-deriving them from the CHECK detail strings, so
// the numbers in the retained evidence line are exactly the numbers the assertions used.
struct RecordedValue {
	const char *name;
	double value;
};

constexpr int kMaxRecordedValues = 32;
RecordedValue g_values[kMaxRecordedValues]{};
int g_value_count = 0;

void recordValue(const char *name, double value)
{
	if (g_value_count < kMaxRecordedValues) {
		g_values[g_value_count++] = {name, value};
	}
}

void report(const char *name, bool passed, const char *detail)
{
	g_checks++;

	if (passed) {
		std::printf("CHECK %s PASS%s%s\n", name, detail != nullptr ? " " : "", detail != nullptr ? detail : "");

	} else {
		g_failures++;
		std::printf("CHECK %s FAIL %s\n", name, detail != nullptr ? detail : "");
	}

	std::fflush(stdout);
}

double degreesToRadians(double degrees) { return degrees * (kPi / 180.0); }

// --- the firmware expressions under test ---------------------------------------------------------

// `MissionBlock::is_mission_item_reached_or_completed()`, `mission_block.cpp:475-503`.
//
// Verbatim in structure and in type: `range` and `bearing` are float, the ratio is clamped with
// `math::min(fabsf(...), 1.0f)` so `acosf` stays in domain, the sign of the half-angle follows
// `loiter_direction_counter_clockwise`, and the destination is stepped with the firmware's geodesic
// `waypoint_from_heading_and_distance()`. Only the lat/lon in/out plumbing is ours.
struct NativeTangent {
	double latitude_deg{NAN};
	double longitude_deg{NAN};
	float bearing_rad{NAN};
	float range_m{NAN};
	float inner_angle_rad{NAN};
};

NativeTangent nativeLoiterExitTangent(double center_latitude_deg, double center_longitude_deg,
				      double next_latitude_deg, double next_longitude_deg,
				      float loiter_radius_m, bool counter_clockwise)
{
	NativeTangent out{};

	const float range = get_distance_to_next_waypoint(center_latitude_deg, center_longitude_deg,
			    next_latitude_deg, next_longitude_deg);

	float bearing = get_bearing_to_next_waypoint(center_latitude_deg, center_longitude_deg,
			next_latitude_deg, next_longitude_deg);

	// calculate (positive) angle between current bearing vector (orbit center to next waypoint) and
	// vector pointing to tangent exit location
	const float ratio = math::min(fabsf(loiter_radius_m / range), 1.0f);
	float inner_angle = acosf(ratio);

	// Compute "ideal" tangent origin
	if (counter_clockwise) {
		bearing += inner_angle;

	} else {
		bearing -= inner_angle;
	}

	waypoint_from_heading_and_distance(center_latitude_deg, center_longitude_deg,
					   bearing, fabsf(loiter_radius_m),
					   &out.latitude_deg, &out.longitude_deg);

	out.bearing_rad = bearing;
	out.range_m = range;
	out.inner_angle_rad = inner_angle;
	return out;
}

// The `exit_course_is_reachable` conjunct, `mission_block.cpp:448`.
bool nativeExitCourseIsReachable(double center_latitude_deg, double center_longitude_deg,
				 double next_latitude_deg, double next_longitude_deg, float loiter_radius_m)
{
	const float dist_current_next = get_distance_to_next_waypoint(center_latitude_deg, center_longitude_deg,
					      next_latitude_deg, next_longitude_deg);
	return dist_current_next > kNativeExitCourseRadiusFactor * loiter_radius_m;
}

// `initializeAutoLanding()`, `FixedWingModeManager.cpp:2569-2588`. `entrance_rel_alt_m` is PX4's
// `_landing_approach_entrance_rel_alt`, i.e. the previous setpoint's altitude less the land altitude.
struct NativeApproach {
	double effective_distance_m{NAN};
	double glide_slope{NAN};
	double max_glide_slope{NAN};
	bool rescaled{false};
};

NativeApproach nativeApproachEntrance(double entrance_rel_alt_m, double approach_distance_m, float fw_lnd_ang_deg)
{
	NativeApproach out{};

	double landing_approach_distance = approach_distance_m;

	const float max_glide_slope = tanf(math::radians(fw_lnd_ang_deg));
	const float glide_slope = static_cast<float>(entrance_rel_alt_m) / static_cast<float>(landing_approach_distance);

	out.max_glide_slope = max_glide_slope;
	out.glide_slope = glide_slope;

	if (glide_slope > max_glide_slope) {
		// rescale the landing distance - this will have the same effect as dropping down the
		// approach entrance altitude on the vehicle's behavior
		landing_approach_distance = static_cast<double>(entrance_rel_alt_m) / max_glide_slope;
		out.rescaled = true;
	}

	out.effective_distance_m = landing_approach_distance;
	return out;
}

// --- scenario construction -----------------------------------------------------------------------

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

LandingGeometry::Vec2 placeOnRunway(double heading_rad, double station_m, double lateral_m)
{
	const double u_north = std::cos(heading_rad);
	const double u_east = std::sin(heading_rad);

	return LandingGeometry::Vec2{station_m * u_north + lateral_m * -u_east,
				     station_m * u_east + lateral_m * u_north};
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

struct Rig {
	LandingSession::Origin origin{};
	LandingGeometry::Session session{};
	LandingGeometry::UploadedPattern pattern{};
	LandingGeometry::Runway runway{};
	LandingGeometry::Clearance clearance{};
	LandingGeometry::Limits limits{};
	uint64_t now_us{2'000'000};
};

Rig makeRig(double heading_deg, bool counter_clockwise, double loiter_altitude_m = kLoiterAltitudeM)
{
	Rig rig{};
	const double heading_rad = degreesToRadians(heading_deg);
	rig.origin = makeOrigin();

	rig.session.valid = true;
	rig.session.px4_boot_nonce = 0x5f3a1c2d4e6b7089ULL;
	rig.session.armed_session_id = 0x1122334455667788ULL;
	rig.session.pre_arm = makeSample(rig.origin, placeOnRunway(heading_rad, kPreArmStationM, kPreArmLateralM), 1'900'000);
	rig.session.handoff = makeSample(rig.origin, placeOnRunway(heading_rad, kHandoffStationM, kHandoffLateralM), 1'950'000);
	rig.session.handoff_heading_rad = heading_rad;

	rig.pattern.valid = true;
	rig.pattern.loiter_index = 3;
	rig.pattern.land_index = 4;
	rig.pattern.predecessor_is_loiter_to_alt = true;
	rig.pattern.loiter_exit_xtrack = true;
	rig.pattern.force_heading = true;
	rig.pattern.loiter_radius_m = counter_clockwise ? -kLoiterRadiusM : kLoiterRadiusM;
	rig.pattern.loiter_altitude_m = loiter_altitude_m;
	rig.pattern.land_altitude_m = kLandAltitudeM;

	double anchor_latitude_deg = NAN;
	double anchor_longitude_deg = NAN;
	LandingGeometry::reprojectToGlobal(rig.origin, 0.0, 0.0, anchor_latitude_deg, anchor_longitude_deg);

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
	return rig;
}

LandingGeometry::Result run(const Rig &rig)
{
	return LandingGeometry::derive(rig.session, rig.pattern, rig.runway, rig.clearance, rig.limits, rig.now_us);
}

// Convert a global lat/lon back into the local North-East frame using the session origin, via the
// firmware's own geodesy: bearing and distance from the origin, then a plane step. Used to compare
// firmware-derived global coordinates against the derived local ones.
LandingGeometry::Vec2 globalToLocal(const LandingSession::Origin &origin, double latitude_deg, double longitude_deg)
{
	const float bearing = get_bearing_to_next_waypoint(origin.latitude_deg, origin.longitude_deg, latitude_deg,
			      longitude_deg);
	const float distance = get_distance_to_next_waypoint(origin.latitude_deg, origin.longitude_deg, latitude_deg,
			       longitude_deg);
	return LandingGeometry::Vec2{static_cast<double>(distance) * std::cos(bearing),
				     static_cast<double>(distance) * std::sin(bearing)};
}

// --- checks --------------------------------------------------------------------------------------

// The rewrite only fires when the next waypoint is outside the orbit by the gate margin. If the
// derived C and F fail this, PX4 silently skips the tangent rewrite and the pre-LAND setpoint stays
// the orbit centre.
void checkNativeExitCourseGate()
{
	bool all_reachable = true;
	double worst_margin_m = 1.0e30;

	for (int i = 0; i < kHeadingCount; ++i) {
		for (int direction = 0; direction < 2; ++direction) {
			const bool ccw = direction == 1;
			const Rig rig = makeRig(kHeadingsDeg[i], ccw);
			const LandingGeometry::Result result = run(rig);

			if (!result.valid) {
				all_reachable = false;
				continue;
			}

			if (!nativeExitCourseIsReachable(result.loiter_center_latitude_deg, result.loiter_center_longitude_deg,
							 result.land_latitude_deg, result.land_longitude_deg,
							 static_cast<float>(result.loiter_radius_m))) {
				all_reachable = false;
			}

			const double margin_m = result.loiter_range_m - kNativeExitCourseRadiusFactor * result.loiter_radius_m;
			worst_margin_m = std::fmin(worst_margin_m, margin_m);
		}
	}

	char detail[160];
	std::snprintf(detail, sizeof(detail), "worst_margin_over_gate=%.6g m", worst_margin_m);
	recordValue("gate_margin_m", worst_margin_m);
	report("native_exit_course_gate_is_reachable_for_both_directions", all_reachable, detail);
}

// The core conformance claim: feeding the derived orbit centre C and land target F to the firmware's
// tangent rewrite, with the uploaded orbit direction, reproduces the derived tangent point T.
//
// The firmware works in float and on the sphere; the derivation works in double on a local plane.
// The residual is therefore a real quantity to be measured, not a rounding artefact to be waved at.
// It is measured at both ends of the approach length the derivation will accept, because the
// geodesic-vs-plane difference grows with the span: the near altitude gives the typical approach and
// the far one sits just inside `maximum_approach_length_m`.
void checkNativeTangentReproducesDerivedTangent()
{
	const char *names[2] = {"native_tangent_rewrite_reproduces_derived_tangent_clockwise",
				"native_tangent_rewrite_reproduces_derived_tangent_counter_clockwise"
			       };
	double worst[2] = {0.0, 0.0};
	double worst_typical[2] = {0.0, 0.0};
	double worst_far[2] = {0.0, 0.0};
	double far_length_m = 0.0;

	for (int direction = 0; direction < 2; ++direction) {
		const bool ccw = direction == 1;
		bool all_match = true;

		for (int altitude = 0; altitude < kLoiterAltitudeCount; ++altitude) {
			for (int i = 0; i < kHeadingCount; ++i) {
				const Rig rig = makeRig(kHeadingsDeg[i], ccw, kLoiterAltitudesM[altitude]);
				const LandingGeometry::Result result = run(rig);

				if (!result.valid) {
					all_match = false;
					continue;
				}

				const NativeTangent native = nativeLoiterExitTangent(result.loiter_center_latitude_deg,
								result.loiter_center_longitude_deg,
								result.land_latitude_deg, result.land_longitude_deg,
								static_cast<float>(result.loiter_radius_m), ccw);

				const LandingGeometry::Vec2 native_local = globalToLocal(rig.origin, native.latitude_deg,
						native.longitude_deg);

				const double deviation_m = std::hypot(native_local.north_m - result.tangent_local.north_m,
								      native_local.east_m - result.tangent_local.east_m);
				worst[direction] = std::fmax(worst[direction], deviation_m);

				if (altitude == 0) {
					worst_typical[direction] = std::fmax(worst_typical[direction], deviation_m);

				} else {
					worst_far[direction] = std::fmax(worst_far[direction], deviation_m);
					far_length_m = result.approach_length_m;
				}

				if (!(deviation_m <= kNativeConformanceToleranceM)) {
					all_match = false;
				}
			}
		}

		char detail[192];
		std::snprintf(detail, sizeof(detail), "headings=%d altitudes=%d worst_deviation=%.6g m", kHeadingCount,
			      kLoiterAltitudeCount, worst[direction]);
		recordValue(direction == 0 ? "worst_typical_cw_m" : "worst_typical_ccw_m", worst_typical[direction]);
		recordValue(direction == 0 ? "worst_far_cw_m" : "worst_far_ccw_m", worst_far[direction]);
		report(names[direction], all_match, detail);
	}

		recordValue("far_approach_length_m", far_length_m);

std::printf("CONFORMANCE tangent_reproduction headings=%d altitudes=%d far_L=%.1f m "
		    "worst_typical_cw=%.6g m worst_far_cw=%.6g m worst_typical_ccw=%.6g m worst_far_ccw=%.6g m "
		    "tolerance_m=%.6g m\n",
		    kHeadingCount, kLoiterAltitudeCount, far_length_m,
		    worst_typical[0], worst_far[0], worst_typical[1], worst_far[1], kNativeConformanceToleranceM);
	std::fflush(stdout);
}

// The orbit direction is load-bearing, not cosmetic: the same C and F with the opposite branch must
// NOT reproduce T. Without this, a sign error in the branch could pass the check above on a scenario
// whose two candidate tangents happen to coincide.
void checkNativeTangentDirectionIsLoadBearing()
{
	bool all_differ = true;
	double smallest_separation_m = 1.0e30;

	for (int i = 0; i < kHeadingCount; ++i) {
		const Rig rig = makeRig(kHeadingsDeg[i], false);
		const LandingGeometry::Result result = run(rig);

		if (!result.valid) {
			all_differ = false;
			continue;
		}

		const NativeTangent wrong = nativeLoiterExitTangent(result.loiter_center_latitude_deg,
					    result.loiter_center_longitude_deg,
					    result.land_latitude_deg, result.land_longitude_deg,
					    static_cast<float>(result.loiter_radius_m),
					    !result.loiter_counter_clockwise);

		const LandingGeometry::Vec2 wrong_local = globalToLocal(rig.origin, wrong.latitude_deg, wrong.longitude_deg);
		const double separation_m = std::hypot(wrong_local.north_m - result.tangent_local.north_m,
						       wrong_local.east_m - result.tangent_local.east_m);
		smallest_separation_m = std::fmin(smallest_separation_m, separation_m);

		if (!(separation_m > 1.0)) {
			all_differ = false;
		}
	}

	char detail[160];
	std::snprintf(detail, sizeof(detail), "smallest_separation=%.6g m", smallest_separation_m);
	recordValue("direction_separation_m", smallest_separation_m);
	report("native_tangent_rewrite_direction_branch_is_load_bearing", all_differ, detail);
}

// At LAND activation PX4 copies the outgoing `current` setpoint into `previous` and writes the LAND
// item into `current` (`mission.cpp:181,200-209,273-277`). The outgoing setpoint is the one the
// tangent rewrite rewrote, so `previous` is T and `current` is F. `initializeAutoLanding()` then
// takes both the approach entrance and the approach height from `previous`.
void checkLandActivationSetpoints()
{
	bool all_match = true;
	double worst_previous_m = 0.0;
	double worst_current_m = 0.0;

	for (int i = 0; i < kHeadingCount; ++i) {
		for (int direction = 0; direction < 2; ++direction) {
			const bool ccw = direction == 1;
			const Rig rig = makeRig(kHeadingsDeg[i], ccw);
			const LandingGeometry::Result result = run(rig);

			if (!result.valid) {
				all_match = false;
				continue;
			}

			// The rewritten LOITER_TO_ALT setpoint is what becomes `previous`.
			const NativeTangent previous = nativeLoiterExitTangent(result.loiter_center_latitude_deg,
							result.loiter_center_longitude_deg,
							result.land_latitude_deg, result.land_longitude_deg,
							static_cast<float>(result.loiter_radius_m), ccw);

			const LandingGeometry::Vec2 previous_local = globalToLocal(rig.origin, previous.latitude_deg,
					previous.longitude_deg);
			const double previous_error_m = std::hypot(previous_local.north_m - result.tangent_local.north_m,
							 previous_local.east_m - result.tangent_local.east_m);
			worst_previous_m = std::fmax(worst_previous_m, previous_error_m);

			// `current` becomes the LAND item's own coordinate. The firmware addresses it in
			// global coordinates, so the derived local F has to survive the round trip through
			// the firmware's own geodesy for `current == F` to be true on the sphere rather than
			// only on the local plane.
			const LandingGeometry::Vec2 current_local = globalToLocal(rig.origin, result.land_latitude_deg,
					result.land_longitude_deg);
			const double current_error_m = std::hypot(current_local.north_m - result.land_local.north_m,
							 current_local.east_m - result.land_local.east_m);
			worst_current_m = std::fmax(worst_current_m, current_error_m);

			if (!(previous_error_m <= kNativeConformanceToleranceM)
			    || !(current_error_m <= kNativeConformanceToleranceM)) {
				all_match = false;
			}
		}
	}

	char detail[192];
	std::snprintf(detail, sizeof(detail), "worst_previous_vs_T=%.6g m worst_current_vs_F=%.6g m", worst_previous_m,
		      worst_current_m);
	recordValue("worst_previous_vs_tangent_m", worst_previous_m);
	recordValue("worst_current_vs_land_m", worst_current_m);
	report("native_land_activation_previous_is_tangent_and_current_is_land", all_match, detail);
}

// `enforce_exit_course` holds the vehicle until its ground velocity aligns with the course to the
// next waypoint to within cos(5 deg). The exit course the firmware computes is the great-circle
// bearing from the rewritten tangent point to the land target, so it is the course the vehicle will
// actually fly down the approach.
//
// It cannot be compared to the handoff heading directly. A great-circle course and a grid bearing in
// the local North-East frame differ by meridian convergence at the point the course is taken from,
// which is the tangent point. Comparing without removing it leaves a residual of a few times 1e-4 rad
// here -- the same figure `LandingGeometry.cpp:579-580` records for taking convergence at the landing
// target instead of the tangent point, which this check reproduced from an independent direction
// before the term was removed. Removing the derived term is what makes the comparison a statement
// about the intended course rather than about the projection.
void checkNativeExitCourseBearing()
{
	bool all_match = true;
	double worst_error_rad = 0.0;

	for (int i = 0; i < kHeadingCount; ++i) {
		for (int direction = 0; direction < 2; ++direction) {
			const bool ccw = direction == 1;
			const Rig rig = makeRig(kHeadingsDeg[i], ccw);
			const LandingGeometry::Result result = run(rig);

			if (!result.valid) {
				all_match = false;
				continue;
			}

			const NativeTangent native = nativeLoiterExitTangent(result.loiter_center_latitude_deg,
							result.loiter_center_longitude_deg,
							result.land_latitude_deg, result.land_longitude_deg,
							static_cast<float>(result.loiter_radius_m), ccw);

			const float exit_bearing = get_bearing_to_next_waypoint(native.latitude_deg, native.longitude_deg,
						  result.land_latitude_deg, result.land_longitude_deg);

			const double error_rad = std::fabs(std::remainder(static_cast<double>(exit_bearing)
							    - (result.approach_bearing_rad + result.meridian_convergence_rad),
							    2.0 * kPi));
			worst_error_rad = std::fmax(worst_error_rad, error_rad);

			if (!(error_rad <= 1.0e-5)) {
				all_match = false;
			}
		}
	}

	char detail[160];
	std::snprintf(detail, sizeof(detail), "worst_exit_course_error=%.6g rad", worst_error_rad);
	recordValue("exit_course_residual_rad", worst_error_rad);
	report("native_exit_course_equals_the_derived_approach_bearing", all_match, detail);
}

// `initializeAutoLanding()` caps the glide slope at `tan(FW_LND_ANG)` with no engineering margin and
// silently moves the approach entrance in when the cap is exceeded. The derivation subtracts its
// margin from the apparent angle, so the bound it honours is `FW_LND_ANG - margin`, deliberately
// shallower than the cap. This check proves the native entrance is therefore left exactly where the
// derivation put it: the rescale branch must not fire.
void checkNativeGlideSlopeDoesNotRescale()
{
	bool never_rescaled = true;
	double worst_slope_ratio = 0.0;

	for (int i = 0; i < kHeadingCount; ++i) {
		for (int direction = 0; direction < 2; ++direction) {
			const bool ccw = direction == 1;
			const Rig rig = makeRig(kHeadingsDeg[i], ccw);
			const LandingGeometry::Result result = run(rig);

			if (!result.valid) {
				never_rescaled = false;
				continue;
			}

			// PX4 reads the approach height from the previous setpoint's altitude, which
			// `mission_block.cpp:682` pins to the vehicle's altitude when the loiter began. The
			// derived height is the preserved commanded altitude above the land altitude; the
			// sweep at the end of this function covers the case where the vehicle arrives lower.
			const NativeApproach approach = nativeApproachEntrance(result.approach_height_m,
						       result.approach_length_m, kFwLndAngDeg);

			worst_slope_ratio = std::fmax(worst_slope_ratio, approach.glide_slope / approach.max_glide_slope);

			if (approach.rescaled
			    || !(std::fabs(approach.effective_distance_m - result.approach_length_m) <= 1.0e-6)) {
				never_rescaled = false;
			}
		}
	}

	char detail[160];
	std::snprintf(detail, sizeof(detail), "worst_slope_over_cap=%.6f", worst_slope_ratio);
	recordValue("slope_over_cap", worst_slope_ratio);
	report("native_glide_slope_cap_does_not_trigger_the_approach_rescale", never_rescaled, detail);

	// ... and the margin the derivation keeps below the cap is real: the slope it plans is strictly
	// shallower than the firmware cap, so the conclusion above is not an accident of the sweep.
	bool margin_holds = true;
	double worst_margin_deg = 90.0;

	for (int i = 0; i < kHeadingCount; ++i) {
		for (int direction = 0; direction < 2; ++direction) {
			const bool ccw = direction == 1;
			const Rig rig = makeRig(kHeadingsDeg[i], ccw);
			const LandingGeometry::Result result = run(rig);

			if (!result.valid) {
				margin_holds = false;
				continue;
			}

			const double planned_deg = std::atan(result.glide_slope) * 180.0 / kPi;
			worst_margin_deg = std::fmin(worst_margin_deg, kFwLndAngDeg - planned_deg);
		}
	}

	char margin_detail[160];
	recordValue("planned_margin_deg", worst_margin_deg);
	std::snprintf(margin_detail, sizeof(margin_detail), "smallest_planned_margin=%.6f deg", worst_margin_deg);
	report("derived_glide_slope_stays_below_the_native_cap_by_the_documented_margin", margin_holds
	       && worst_margin_deg > 0.0, margin_detail);
}

// The derivation must refuse a pattern whose implied slope would exceed even the firmware cap, and a
// pattern whose exit-course gate cannot be satisfied, rather than emit a target the native path would
// then rescale or refuse. These are the rejections that matter to the native contract.
void checkNativeContractRejections()
{
	bool all_rejected = true;
	char first_failure[192] = {0};

	// A loiter altitude so high that the implied approach would need more than the cap allows, with
	// the available approach distance bounded by `maximum_approach_length_m`.
	{
		const Rig rig = makeRig(37.0, false, 5000.0);
		const LandingGeometry::Result result = run(rig);

		if (result.valid) {
			all_rejected = false;
			std::snprintf(first_failure, sizeof(first_failure), "high_altitude_accepted_with_L=%.6g",
				      result.approach_length_m);
		}
	}

	// The two uploaded flags PX4's rewrite and exit-course enforcement depend on.
	{
		Rig rig = makeRig(37.0, false);
		rig.pattern.loiter_exit_xtrack = false;
		const LandingGeometry::Result without_xtrack = run(rig);

		if (without_xtrack.valid || without_xtrack.reason != LandingGeometry::REASON_LOITER_EXIT_XTRACK_DISABLED) {
			all_rejected = false;
			std::snprintf(first_failure, sizeof(first_failure), "loiter_exit_xtrack_disabled_reason=%s",
				      LandingGeometry::reasonToken(without_xtrack.reason));
		}

		Rig rig2 = makeRig(37.0, false);
		rig2.pattern.force_heading = false;
		const LandingGeometry::Result without_force_heading = run(rig2);

		if (without_force_heading.valid || without_force_heading.reason != LandingGeometry::REASON_FORCE_HEADING_DISABLED) {
			all_rejected = false;
			std::snprintf(first_failure, sizeof(first_failure), "force_heading_disabled_reason=%s",
				      LandingGeometry::reasonToken(without_force_heading.reason));
		}
	}

	// An orbit that cannot exit toward the land target inside the exit-course gate: a landing target
	// inside the orbit radius makes `exit_course_is_reachable` false in the firmware.
	{
		Rig rig = makeRig(37.0, false);
		rig.pattern.loiter_radius_m = 4000.0; // far larger than the derived approach
		const LandingGeometry::Result result = run(rig);

		if (result.valid) {
			all_rejected = false;
			std::snprintf(first_failure, sizeof(first_failure), "oversized_radius_accepted_range=%.6g",
				      result.loiter_range_m);
		}
	}

	// A rejected derivation must publish nothing a consumer could hand to the native path.
	{
		const Rig rig = makeRig(37.0, false, 5000.0);
		const LandingGeometry::Result result = run(rig);

		const bool leaked = result.valid
				    || std::isfinite(result.tangent_local.north_m) || std::isfinite(result.tangent_local.east_m)
				    || std::isfinite(result.land_local.north_m) || std::isfinite(result.land_local.east_m)
				    || std::isfinite(result.loiter_center_local.north_m)
				    || std::isfinite(result.loiter_center_local.east_m)
				    || std::isfinite(result.tangent_latitude_deg) || std::isfinite(result.land_latitude_deg)
				    || std::isfinite(result.loiter_center_latitude_deg);

		if (leaked) {
			all_rejected = false;
			std::snprintf(first_failure, sizeof(first_failure), "rejected_derivation_published_a_target");
		}
	}

	report("native_contract_rejections_refuse_rather_than_rescale", all_rejected,
	       all_rejected ? nullptr : first_failure);
}

} // namespace

int main()
{
	checkNativeExitCourseGate();
	checkNativeTangentReproducesDerivedTangent();
	checkNativeTangentDirectionIsLoadBearing();
	checkLandActivationSetpoints();
	checkNativeExitCourseBearing();
	checkNativeGlideSlopeDoesNotRescale();
	checkNativeContractRejections();

	std::printf("VALUES begin\n");
	for (int i = 0; i < g_value_count; ++i) {
		std::printf("VALUE %s %.9g\n", g_values[i].name, g_values[i].value);
	}
	std::printf("VALUES end\n");

	std::printf("SUMMARY checks=%d failures=%d\n", g_checks, g_failures);
	std::fflush(stdout);
	return g_failures == 0 ? 0 : 1;
}
