/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
//
// Snapshot harness for `runwaytakeoff::Phase5MissionOverlay`, the mission-item boundary that turns a
// validated `LandingGeometry::Result` into the two effective mission items the navigator flies.
//
// The harness compiles the production `LandingGeometry` and `LandingSession` alongside the overlay,
// derives real geometry from real capture inputs, and then asks the overlay what it would write.
// Checking the overlay against hand-built `Result` structs would only prove it copies fields; running
// it against the real derivation proves it agrees with the values the derivation actually produces,
// which is where a sign or magnitude confusion (signed upload versus unsigned radius, most of all)
// would surface.
//
// Two properties are load-bearing and are checked as properties rather than as examples:
//
//   * **Preservation.** Whatever the overlay writes, it may not change the radius, its sign, either
//     altitude, or either `nav_cmd`. This is checked over the full heading and altitude sweep for
//     both orbit directions, so a counter-clockwise pattern is covered by construction -- an overlay
//     that compares the signed upload to the unsigned radius passes for clockwise and fails here.
//   * **Refusal is total.** On every refusal path the items handed back are byte-identical to the
//     items handed in, so a caller that ignores `applied` cannot fly a target from a rejected
//     derivation.

#include "Phase5MissionOverlay.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

using namespace runwaytakeoff;

namespace
{

constexpr double kPi = 3.14159265358979323846;

constexpr double kOriginLatitudeDeg = 47.397742;
constexpr double kOriginLongitudeDeg = 8.545594;
constexpr double kFwLndAngDeg = 5.0;

constexpr double kHeadingsDeg[] = {0.0, 37.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0};
constexpr int kHeadingCount = static_cast<int>(sizeof(kHeadingsDeg) / sizeof(kHeadingsDeg[0]));

constexpr double kLoiterAltitudesM[] = {100.0, 780.0};
constexpr int kLoiterAltitudeCount = static_cast<int>(sizeof(kLoiterAltitudesM) / sizeof(kLoiterAltitudesM[0]));

constexpr double kLoiterRadiusM = 75.0;
constexpr double kRunwayHeadingDeg = 37.0;

int g_checks = 0;
int g_failures = 0;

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

// --- scenario construction -------------------------------------------------------------------

struct Rig {
	LandingGeometry::Session session{};
	LandingGeometry::UploadedPattern pattern{};
	LandingGeometry::Runway runway{};
	LandingGeometry::Clearance clearance{};
	LandingGeometry::Limits limits{};
	MissionItemView loiter{};
	MissionItemView land{};
};

// Places a pre-Arm capture and a handoff capture on the runway centreline for `heading_deg`, with
// the handoff strictly ahead of the pre-Arm point so the projection is backward and long enough.
Rig makeRig(double heading_deg, bool counter_clockwise, double loiter_altitude_m)
{
	Rig rig{};
	const double heading_rad = heading_deg * kPi / 180.0;

	rig.session.valid = true;
	rig.session.px4_boot_nonce = 4242;
	rig.session.armed_session_id = 7;
	rig.session.handoff_heading_rad = heading_rad;

	// Runway-relative station: pre-Arm at 150 m before the handoff, 6 m left of centreline.
	const double handoff_station_m = -120.0;
	const double handoff_lateral_m = 2.0;
	const double pre_arm_station_m = handoff_station_m - 30.0;
	const double pre_arm_lateral_m = 6.0;

	const double north_sign = std::cos(heading_rad);
	const double east_sign = std::sin(heading_rad);
	const double right_north = -east_sign;
	const double right_east = north_sign;

	const double origin_lat = kOriginLatitudeDeg;
	const double origin_lon = kOriginLongitudeDeg;
	LandingSession::Origin item_origin{};
	item_origin.valid = true;
	item_origin.latitude_deg = origin_lat;
	item_origin.longitude_deg = origin_lon;
	item_origin.timestamp = 1'000'000;
	item_origin.xy_reset_counter = 1;


	// The local pair and the WGS84 pair must describe the same point under the capture's own
	// declared origin, or the derivation rejects the frame (`REASON_ORIGIN_MISMATCH`). The geometry
	// projects with an azimuthal equidistant frame, so the WGS84 pair is produced with the geometry's
	// own inverse rather than with a local equirectangular approximation, which would disagree by
	// metres and look like a frame error.
	auto place = [&](double station_m, double lateral_m, LandingSession::Sample &sample) {
		const double north_m = station_m * north_sign + lateral_m * right_north;
		const double east_m = station_m * east_sign + lateral_m * right_east;
		sample.valid = true;
		sample.timestamp = 1'000'000;
		sample.local_x_m = static_cast<float>(north_m);
		sample.local_y_m = static_cast<float>(east_m);
		sample.origin.valid = true;
		sample.origin.latitude_deg = origin_lat;
		sample.origin.longitude_deg = origin_lon;
		sample.origin.timestamp = 1'000'000;
		sample.origin.xy_reset_counter = 1;
		LandingGeometry::reprojectToGlobal(sample.origin, north_m, east_m,
						   sample.latitude_deg, sample.longitude_deg);
	};

	place(pre_arm_station_m, pre_arm_lateral_m, rig.session.pre_arm);
	place(handoff_station_m, handoff_lateral_m, rig.session.handoff);

	// The uploaded pattern: a signed radius, so counter-clockwise is a negative upload rather than a
	// separate flag. This is the field the overlay must preserve bit for bit.
	rig.pattern.valid = true;
	rig.pattern.loiter_index = 4;
	rig.pattern.land_index = 5;
	rig.pattern.predecessor_is_loiter_to_alt = true;
	rig.pattern.loiter_radius_m = counter_clockwise ? -kLoiterRadiusM : kLoiterRadiusM;
	rig.pattern.loiter_exit_xtrack = true;
	rig.pattern.force_heading = true;
	rig.pattern.loiter_altitude_m = loiter_altitude_m;
	rig.pattern.land_altitude_m = 0.0;

	rig.runway.valid = true;
	LandingGeometry::reprojectToGlobal(item_origin, (handoff_station_m - 300.0) * north_sign,
					   (handoff_station_m - 300.0) * east_sign,
					   rig.runway.anchor_latitude_deg, rig.runway.anchor_longitude_deg);
	rig.runway.heading_deg = heading_deg;
	rig.runway.length_m = 900.0;
	rig.runway.width_m = 40.0;
	rig.runway.lateral_margin_m = 2.0;
	rig.runway.longitudinal_margin_m = 5.0;
	rig.runway.required_rollout_m = 100.0;

	// Flat runway at elevation 0, with the corridor's high point 50 m short of the LAND target. At a
	// 5 deg glide slope the path is about 4 m above that point, so a 1 m requirement is met with
	// room; requiring more would reject the scenario rather than test the overlay.
	rig.clearance.valid = true;
	rig.clearance.max_corridor_elevation_m = 0.0;
	rig.clearance.touchdown_zone_m = 50.0;
	rig.clearance.required_clearance_m = 1.0;

	rig.limits.fw_lnd_ang_deg = kFwLndAngDeg;
	rig.limits.input_ttl_us = 1'000'000;

	// The uploaded mission items, as the navigator holds them. The loiter item sits at the uploaded
	// orbit centre; the geometry is free to move it.
	const double uploaded_loiter_station_m = handoff_station_m - 400.0;
	const double uploaded_land_station_m = handoff_station_m + 40.0;

	rig.loiter.nav_cmd = Phase5MissionOverlay::kNavCmdLoiterToAlt;
	LandingGeometry::reprojectToGlobal(item_origin, uploaded_loiter_station_m * north_sign,
					   uploaded_loiter_station_m * east_sign,
					   rig.loiter.latitude_deg, rig.loiter.longitude_deg);
	rig.loiter.loiter_radius_m = static_cast<float>(rig.pattern.loiter_radius_m);
	rig.loiter.altitude_m = static_cast<float>(loiter_altitude_m);
	rig.loiter.loiter_exit_xtrack = true;
	rig.loiter.force_heading = true;

	rig.land.nav_cmd = Phase5MissionOverlay::kNavCmdLand;
	LandingGeometry::reprojectToGlobal(item_origin, uploaded_land_station_m * north_sign,
					   uploaded_land_station_m * east_sign,
					   rig.land.latitude_deg, rig.land.longitude_deg);
	rig.land.loiter_radius_m = 0.0f;
	rig.land.altitude_m = 0.0f;

	return rig;
}

LandingGeometry::Result derive(const Rig &rig)
{
	return LandingGeometry::derive(rig.session, rig.pattern, rig.runway, rig.clearance, rig.limits, 1'500'000);
}

bool sameItem(const MissionItemView &a, const MissionItemView &b)
{
	return a.nav_cmd == b.nav_cmd
	       && a.latitude_deg == b.latitude_deg
	       && a.longitude_deg == b.longitude_deg
	       && a.loiter_radius_m == b.loiter_radius_m
	       && a.altitude_m == b.altitude_m
	       && a.loiter_exit_xtrack == b.loiter_exit_xtrack
	       && a.force_heading == b.force_heading;
}

// --- checks ----------------------------------------------------------------------------------

// The baseline scenario must actually derive, or every check below is vacuous.
void checkBaselineDerives()
{
	const Rig rig = makeRig(kRunwayHeadingDeg, false, 100.0);
	const LandingGeometry::Result result = derive(rig);

	char detail[160];
	std::snprintf(detail, sizeof(detail), "valid=%d reason=%s L=%.4g m", result.valid ? 1 : 0,
		      LandingGeometry::reasonToken(result.reason), result.approach_length_m);
	report("overlay_baseline_scenario_derives", result.valid, detail);
}

// The central claim: an accepted derivation is applied, and the writes carry the derived targets.
void checkAcceptedGeometryIsApplied()
{
	bool all_applied = true;
	bool targets_match = true;
	bool flags_set = true;

	for (int i = 0; i < kHeadingCount; ++i) {
		for (int direction = 0; direction < 2; ++direction) {
			const bool ccw = direction == 1;
			const Rig rig = makeRig(kHeadingsDeg[i], ccw, 100.0);
			const LandingGeometry::Result result = derive(rig);

			if (!result.valid) {
				all_applied = false;
				continue;
			}

			const Phase5MissionOverlay::Overlay overlay =
				Phase5MissionOverlay::apply(result, rig.loiter, rig.land);

			if (!overlay.applied) {
				all_applied = false;
				continue;
			}

			// The overlay's job is to carry the derived WGS84 targets through unchanged, so this is
			// an exact comparison rather than a tolerance: any difference is a transcription error.
			if (overlay.loiter.latitude_deg != result.loiter_center_latitude_deg
			    || overlay.loiter.longitude_deg != result.loiter_center_longitude_deg
			    || overlay.land.latitude_deg != result.land_latitude_deg
			    || overlay.land.longitude_deg != result.land_longitude_deg) {
				targets_match = false;
			}

			// The two flags the native tangent rewrite gates on must be set on the effective item.
			if (!overlay.loiter.loiter_exit_xtrack || !overlay.loiter.force_heading) {
				flags_set = false;
			}
		}
	}

	report("overlay_applies_every_accepted_derivation", all_applied, nullptr);
	report("overlay_carries_the_derived_targets_unchanged", targets_match, nullptr);
	report("overlay_sets_the_exit_flags_the_tangent_rewrite_needs", flags_set, nullptr);
}

// A rejected derivation must never yield a target, and must hand back the caller's items untouched.
void checkRejectedDerivationIsRefused()
{
	bool all_refused = true;
	bool all_unchanged = true;
	bool reason_is_derivations = true;

	// Reasons that belong to the derivation rather than to the overlay. Each is provoked by breaking
	// one input the derivation rejects, so the pass-through is exercised on real rejections.
	const int breaks[] = {0, 1, 2, 3};
	const char *labels[] = {"no_pattern", "no_radius", "no_exit_xtrack", "no_force_heading"};

	for (int b = 0; b < 4; ++b) {
		Rig rig = makeRig(kRunwayHeadingDeg, false, 100.0);

		switch (breaks[b]) {
		case 0: rig.pattern.valid = false; break;
		case 1: rig.pattern.loiter_radius_m = NAN; break;
		case 2: rig.pattern.loiter_exit_xtrack = false; break;
		case 3: rig.pattern.force_heading = false; break;
		}

		const LandingGeometry::Result result = derive(rig);

		if (result.valid) {
			all_refused = false;
			continue;
		}

		const Phase5MissionOverlay::Overlay overlay =
			Phase5MissionOverlay::apply(result, rig.loiter, rig.land);

		if (overlay.applied) {
			all_refused = false;
		}

		if (!sameItem(overlay.loiter, rig.loiter) || !sameItem(overlay.land, rig.land)) {
			all_unchanged = false;
		}

		if (overlay.reason != result.reason) {
			reason_is_derivations = false;
		}
	}

	(void)labels;
	report("overlay_refuses_every_rejected_derivation", all_refused, nullptr);
	report("overlay_returns_the_callers_items_unchanged_on_refusal", all_unchanged, nullptr);
	report("overlay_passes_the_derivations_own_reason_through", reason_is_derivations, nullptr);
}

// The overlay's own refusals: a pattern that moved between derivation and injection, and items that
// are not the pair the geometry solved for. Each must refuse without writing anything.
void checkOverlayRefusals()
{
	bool all_refused = true;
	bool all_unchanged = true;
	bool reasons_specific = true;

	for (int c = 0; c < 6; ++c) {
		Rig rig = makeRig(kRunwayHeadingDeg, false, 100.0);
		const LandingGeometry::Result result = derive(rig);

		if (!result.valid) {
			all_refused = false;
			continue;
		}

		uint8_t expected = Phase5MissionOverlay::REASON_NONE;

		switch (c) {
		case 0: // the loiter item is not a LOITER_TO_ALT
			rig.loiter.nav_cmd = Phase5MissionOverlay::kNavCmdLand;
			expected = Phase5MissionOverlay::REASON_ITEM_NOT_LOITER_TO_ALT;
			break;

		case 1: // the LAND item is not a LAND
			rig.land.nav_cmd = Phase5MissionOverlay::kNavCmdLoiterToAlt;
			expected = Phase5MissionOverlay::REASON_ITEM_NOT_LAND;
			break;

		case 2: // the upload's radius changed after the derivation
			rig.loiter.loiter_radius_m = -rig.loiter.loiter_radius_m;
			expected = Phase5MissionOverlay::REASON_RADIUS_NOT_PRESERVED;
			break;

		case 3: // the upload's loiter altitude changed after the derivation
			rig.loiter.altitude_m = rig.loiter.altitude_m + 1.0f;
			expected = Phase5MissionOverlay::REASON_ALTITUDE_NOT_PRESERVED;
			break;

		case 4: // the upload's land altitude changed after the derivation
			rig.land.altitude_m = rig.land.altitude_m + 1.0f;
			expected = Phase5MissionOverlay::REASON_ALTITUDE_NOT_PRESERVED;
			break;

		case 5: { // the geometry's indices no longer order LAND after the loiter
			LandingGeometry::Result broken = result;
			broken.land_index = broken.loiter_index;
			const Phase5MissionOverlay::Overlay overlay =
				Phase5MissionOverlay::apply(broken, rig.loiter, rig.land);

			if (overlay.applied || !sameItem(overlay.loiter, rig.loiter) || !sameItem(overlay.land, rig.land)) {
				all_refused = false;
				all_unchanged = false;
			}

			if (overlay.reason != Phase5MissionOverlay::REASON_INDEX_ORDER_INVALID) {
				reasons_specific = false;
			}

			continue;
		}
		}

		const Phase5MissionOverlay::Overlay overlay =
			Phase5MissionOverlay::apply(result, rig.loiter, rig.land);

		if (overlay.applied) {
			all_refused = false;
		}

		if (!sameItem(overlay.loiter, rig.loiter) || !sameItem(overlay.land, rig.land)) {
			all_unchanged = false;
		}

		if (overlay.reason != expected) {
			reasons_specific = false;
		}
	}

	report("overlay_refuses_a_pattern_that_moved_under_the_derivation", all_refused, nullptr);
	report("overlay_returns_the_callers_items_unchanged_on_its_own_refusals", all_unchanged, nullptr);
	report("overlay_reports_the_specific_refusal_it_hit", reasons_specific, nullptr);
}

// Preservation, checked as a property over the whole sweep and both directions. A counter-clockwise
// pattern is covered here by construction: an overlay that compares the signed upload against the
// unsigned radius passes for clockwise and fails on the first counter-clockwise case.
void checkPreservation()
{
	bool radius_preserved = true;
	bool direction_preserved = true;
	bool altitudes_preserved = true;
	bool nav_cmds_preserved = true;
	int ccw_applied = 0;
	int cw_applied = 0;

	for (int i = 0; i < kHeadingCount; ++i) {
		for (int direction = 0; direction < 2; ++direction) {
			const bool ccw = direction == 1;

			for (int a = 0; a < kLoiterAltitudeCount; ++a) {
				const Rig rig = makeRig(kHeadingsDeg[i], ccw, kLoiterAltitudesM[a]);
				const LandingGeometry::Result result = derive(rig);

				if (!result.valid) {
					continue;
				}

				const Phase5MissionOverlay::Overlay overlay =
					Phase5MissionOverlay::apply(result, rig.loiter, rig.land);

				if (!overlay.applied) {
					continue;
				}

				if (ccw) {
					ccw_applied++;

				} else {
					cw_applied++;
				}

				if (overlay.loiter.loiter_radius_m != rig.loiter.loiter_radius_m) {
					radius_preserved = false;
				}

				if ((overlay.loiter.loiter_radius_m < 0.0f) != ccw) {
					direction_preserved = false;
				}

				if (overlay.loiter.altitude_m != rig.loiter.altitude_m
				    || overlay.land.altitude_m != rig.land.altitude_m) {
					altitudes_preserved = false;
				}

				if (overlay.loiter.nav_cmd != rig.loiter.nav_cmd || overlay.land.nav_cmd != rig.land.nav_cmd) {
					nav_cmds_preserved = false;
				}
			}
		}
	}

	recordValue("cw_applied", cw_applied);
	recordValue("ccw_applied", ccw_applied);

	report("overlay_preserves_the_uploaded_radius_bit_for_bit", radius_preserved, nullptr);
	report("overlay_preserves_the_orbit_direction_for_both_directions", direction_preserved, nullptr);
	report("overlay_preserves_both_uploaded_altitudes", altitudes_preserved, nullptr);
	report("overlay_preserves_both_nav_cmds", nav_cmds_preserved, nullptr);
}

} // namespace

int main()
{
	checkBaselineDerives();
	checkAcceptedGeometryIsApplied();
	checkRejectedDerivationIsRefused();
	checkOverlayRefusals();
	checkPreservation();

	std::printf("VALUES begin\n");

	for (int i = 0; i < g_value_count; ++i) {
		std::printf("VALUE %s %.9g\n", g_values[i].name, g_values[i].value);
	}

	std::printf("VALUES end\n");
	std::printf("SUMMARY checks=%d failures=%d\n", g_checks, g_failures);
	std::fflush(stdout);
	return g_failures == 0 ? 0 : 1;
}
