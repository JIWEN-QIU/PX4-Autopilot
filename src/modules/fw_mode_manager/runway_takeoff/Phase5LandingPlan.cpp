/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

#include "Phase5LandingPlan.h"

namespace runwaytakeoff
{

Phase5LandingPlan::Plan Phase5LandingPlan::build(const Inputs &inputs)
{
	Plan plan{};
	plan.enabled = inputs.enabled;
	plan.pattern_present = inputs.pattern_present;

	// Recorded before any check can refuse, so a refusal is reported alongside the pattern it was
	// refused for. Nothing below reads these back.
	plan.loiter_index = inputs.loiter.index;
	plan.land_index = inputs.land.index;
	plan.uploaded_loiter_latitude_deg = inputs.loiter.latitude_deg;
	plan.uploaded_loiter_longitude_deg = inputs.loiter.longitude_deg;
	plan.uploaded_land_latitude_deg = inputs.land.latitude_deg;
	plan.uploaded_land_longitude_deg = inputs.land.longitude_deg;

	// --- There is a landing pattern to derive for at all -----------------------------------------
	if (!inputs.pattern_present) {
		plan.reason = LandingGeometry::REASON_PATTERN_ABSENT;
		return plan;
	}

	// --- The scenario is declared ----------------------------------------------------------------
	//
	// Checked before anything else that could also fail, because a missing declaration is a
	// configuration error the operator can still fix on the ground, while the record and the frame
	// checks below are properties of a flight that has already happened. Reporting the fixable
	// cause first is the difference between a landing that can be recovered and one that cannot.
	if (!inputs.declared.runway_declared) {
		plan.reason = LandingGeometry::REASON_RUNWAY_GEOMETRY_ABSENT;
		return plan;
	}

	if (!inputs.declared.clearance_declared) {
		plan.reason = LandingGeometry::REASON_CLEARANCE_ABSENT;
		return plan;
	}

	if (!inputs.declared.limits_declared) {
		plan.reason = REASON_LIMITS_ABSENT;
		return plan;
	}

	// --- The two mission items can be read -------------------------------------------------------
	if (!inputs.loiter.present || !inputs.land.present) {
		plan.reason = REASON_MISSION_ITEMS_UNAVAILABLE;
		return plan;
	}

	// --- Both altitudes on the datum the derivation requires -------------------------------------
	double loiter_altitude_amsl_m = NAN;
	double land_altitude_amsl_m = NAN;

	if (!altitudeAmsl(inputs.loiter, inputs.home_altitude_valid, inputs.home_altitude_amsl_m, loiter_altitude_amsl_m)
	    || !altitudeAmsl(inputs.land, inputs.home_altitude_valid, inputs.home_altitude_amsl_m, land_altitude_amsl_m)) {
		plan.reason = REASON_ALTITUDE_DATUM_UNAVAILABLE;
		return plan;
	}

	// Rounded once, to the float the mission items and the overlay both carry, so the overlay's
	// preservation check compares the same number it was derived from. Converting twice from the
	// double would still agree, but only by construction of the same rounding; converting once
	// makes it a property of the code rather than of IEEE 754.
	const float loiter_altitude_amsl = static_cast<float>(loiter_altitude_amsl_m);
	const float land_altitude_amsl = static_cast<float>(land_altitude_amsl_m);

	LandingGeometry::UploadedPattern pattern{};
	pattern.valid = true;
	pattern.loiter_index = inputs.loiter.index;
	pattern.land_index = inputs.land.index;
	pattern.predecessor_is_loiter_to_alt = inputs.loiter.nav_cmd == Phase5MissionOverlay::kNavCmdLoiterToAlt;
	pattern.loiter_radius_m = static_cast<double>(inputs.loiter.loiter_radius_m);
	pattern.loiter_exit_xtrack = inputs.loiter.loiter_exit_xtrack;
	pattern.force_heading = inputs.loiter.force_heading;
	pattern.loiter_altitude_m = static_cast<double>(loiter_altitude_amsl);
	pattern.land_altitude_m = static_cast<double>(land_altitude_amsl);

	// The overlay's view of the items, on the same ASML datum as the pattern. The altitude is
	// carried because the overlay re-checks it against what the derivation preserved, not because
	// the overlay ever writes it.
	MissionItemView loiter_view{};
	loiter_view.nav_cmd = inputs.loiter.nav_cmd;
	loiter_view.latitude_deg = inputs.loiter.latitude_deg;
	loiter_view.longitude_deg = inputs.loiter.longitude_deg;
	loiter_view.loiter_radius_m = inputs.loiter.loiter_radius_m;
	loiter_view.altitude_m = loiter_altitude_amsl;
	loiter_view.loiter_exit_xtrack = inputs.loiter.loiter_exit_xtrack;
	loiter_view.force_heading = inputs.loiter.force_heading;

	MissionItemView land_view{};
	land_view.nav_cmd = inputs.land.nav_cmd;
	land_view.latitude_deg = inputs.land.latitude_deg;
	land_view.longitude_deg = inputs.land.longitude_deg;
	land_view.loiter_radius_m = inputs.land.loiter_radius_m;
	land_view.altitude_m = land_altitude_amsl;
	land_view.loiter_exit_xtrack = inputs.land.loiter_exit_xtrack;
	land_view.force_heading = inputs.land.force_heading;

	plan.geometry = LandingGeometry::derive(toSession(inputs.record), pattern, toRunway(inputs.declared),
						toClearance(inputs.declared), toLimits(inputs.declared, inputs.fw_lnd_ang_deg),
						inputs.now_us);

	plan.overlay = Phase5MissionOverlay::apply(plan.geometry, loiter_view, land_view);

	// The derivation's own first failure outranks the overlay's: the overlay reports the derivation
	// reason unchanged when the geometry is rejected, so this is only an ordering statement, not a
	// choice between two different causes.
	if (!plan.geometry.valid) {
		plan.reason = plan.geometry.reason;
		return plan;
	}

	if (!plan.overlay.applied) {
		plan.reason = plan.overlay.reason;
		return plan;
	}

	// The derivation and the overlay have both accepted, so this plan carries a coherent effective
	// target that is internally consistent -- a fact about the inputs and the arithmetic, and nothing
	// else. It is deliberately *not* gated on `inputs.enabled` here: `valid` answers "was a target
	// derived?", and the two callers that need the other half of the question -- may that target reach
	// a mission item, may the release be granted -- ask it themselves, because they are the ones that
	// can see the parameter and the mission.
	//
	// Folding the opt-in in here would answer a different question with the one field an inspector
	// reads first, and it would answer it destructively: `P5G_EN=0` would become indistinguishable
	// from a refusal, and a disabled vehicle would look like a vehicle whose geometry had been
	// rejected. Off is not a refusal; it is the operator saying the upload is flown as uploaded. The
	// plan stays inspectable either way, which is what makes `valid` worth reading while off.
	plan.valid = true;
	plan.reason = REASON_NONE;
	return plan;
}

Phase5LandingPlan::PublishedLocal Phase5LandingPlan::publishedLocalTargets(const LandingGeometry::Result &geometry,
		const Record &record)
{
	PublishedLocal local{};
	local.origin_refresh_count = record.origin_refresh_count;

	// No refresh has been reported, so the derivation's own frame is still the estimator's frame and
	// the pairs it produced are already the answer. Checked first, and the count above is carried
	// through unchanged: a record that reports no refresh is the ordinary case, not an error.
	if (!record.refreshed_valid) {
		local.tangent = geometry.tangent_local;
		local.loiter_center = geometry.loiter_center_local;
		local.land = geometry.land_local;
		local.frame = LOCAL_FRAME_CAPTURED;
		return local;
	}

	local.frame = LOCAL_FRAME_REFRESHED;

	// `projectToLocal()` writes x-then-y in floats, and PX4's local frame is x = North, y = East --
	// `Vec2`'s own convention -- so the pairs map across without a transposition. Stated because the
	// axes are named differently at the two ends and a swapped pair here would publish a target rotated
	// by 90 degrees, with nothing downstream able to notice.
	float north{};
	float east{};

	LandingSession::projectToLocal(record.refreshed_origin, geometry.tangent_latitude_deg,
				       geometry.tangent_longitude_deg, north, east);
	local.tangent = LandingGeometry::Vec2{north, east};

	LandingSession::projectToLocal(record.refreshed_origin, geometry.loiter_center_latitude_deg,
				       geometry.loiter_center_longitude_deg, north, east);
	local.loiter_center = LandingGeometry::Vec2{north, east};

	LandingSession::projectToLocal(record.refreshed_origin, geometry.land_latitude_deg,
				       geometry.land_longitude_deg, north, east);
	local.land = LandingGeometry::Vec2{north, east};

	// A refreshed origin that cannot be projected with. Every pair is discarded and the frame says so,
	// rather than falling back to the derivation's pairs: those describe a frame the estimator has left,
	// and publishing them under a refreshed-origin record is the mixed-frame statement this function
	// exists to avoid. `LandingSession::projectToLocal()` is what decides this -- it yields NaN for an
	// invalid or non-finite origin, and for non-finite inputs -- so the check here is on its result
	// rather than a second, drifting copy of its precondition.
	//
	// All six components are checked, not one per pair: the three pairs come from three independently
	// sourced latitude/longitude triples, so one failing says nothing about the others, and a partially
	// finite triple is exactly the state `LOCAL_FRAME_UNAVAILABLE` exists to prevent.
	if (!finitePair(local.tangent) || !finitePair(local.loiter_center) || !finitePair(local.land)) {
		local.tangent = LandingGeometry::Vec2{};
		local.loiter_center = LandingGeometry::Vec2{};
		local.land = LandingGeometry::Vec2{};
		local.frame = LOCAL_FRAME_UNAVAILABLE;
	}

	return local;
}

bool Phase5LandingPlan::finitePair(const LandingGeometry::Vec2 &point)
{
	return std::isfinite(point.north_m) && std::isfinite(point.east_m);
}

bool Phase5LandingPlan::groundReleaseBlocked(bool enabled, bool plan_available, bool valid)
{
	if (!enabled) {
		return false;
	}

	// Fail closed. An opted-in mission with no plan yet, or with a plan that refused, holds the
	// release: the operator asked for a validated landing geometry before the takeoff roll, and
	// "not established" is not "established".
	return !plan_available || !valid;
}

bool Phase5LandingPlan::uploadedLandingPatternBlocked(bool enabled, bool pattern_present, bool valid)
{
	// Not opted in: the upload is flown exactly as it was uploaded, which is the whole content of
	// `P5G_EN=0`. This is the branch that keeps a disabled vehicle flying the mission it was given.
	if (!enabled) {
		return false;
	}

	// Opted in, but the mission carries no LAND item at all. There is no uploaded landing target for
	// a refusal to fall through to, so there is nothing to withhold; the absence of a pattern is
	// reported on `phase5_landing_target` and is not a fault the mission should be stopped for.
	if (!pattern_present) {
		return false;
	}

	// Opted in, with a landing target uploaded, and no validated geometry for it. The uploaded
	// pattern is what must not be flown: this is the case the ground-release gate catches on the
	// ground, and the case a vehicle that is already airborne -- or one whose mission was replaced
	// after the release -- has no other gate for.
	return !valid;
}

bool Phase5LandingPlan::provenanceMatches(const PlanProvenance &verdict, const PlanProvenance &current,
		uint64_t now_us, uint64_t max_age_us)
{
	// A verdict stamped with no publication time is one that was never received. It cannot describe
	// the flight, so it cannot authorize anything; this is also what makes "nothing published yet for
	// this flight" true again after a session change, rather than sticky from the flight before.
	if (verdict.timestamp == 0) {
		return false;
	}

	if (verdict.armed_session_id != current.armed_session_id
	    || verdict.px4_boot_nonce != current.px4_boot_nonce
	    || verdict.mission_id != current.mission_id) {
		return false;
	}

	// Freshness is a second, independent bound. Matching identities say the verdict is about this
	// flight; they do not say anyone is still publishing. A navigator that has stopped -- or a gate
	// evaluated long after the last publication -- would otherwise hold a verdict from an arbitrary
	// time ago. `now_us < verdict.timestamp` is treated as stale rather than as fresh: the clock
	// disagreeing about the order of two events is not evidence that the newer one happened.
	if (now_us < verdict.timestamp || now_us - verdict.timestamp > max_age_us) {
		return false;
	}

	return true;
}

LandingGeometry::Session Phase5LandingPlan::toSession(const Record &record)
{
	LandingGeometry::Session session{};
	session.valid = record.valid;

	if (!record.valid) {
		// The derivation refuses a session without an attestable identity, so the identity fields
		// are only meaningful on a valid record; leaving them zero is what makes `valid` the single
		// gate rather than a field a caller has to re-check.
		return session;
	}

	session.px4_boot_nonce = record.px4_boot_nonce;
	session.armed_session_id = record.armed_session_id;

	// One origin, shared by both captures: the record publishes a single origin for the pair and
	// rejects a capture set that straddles an origin change itself. `LandingGeometry` re-checks the
	// consequence -- that each capture's local pair and WGS84 pair describe the same point -- which
	// is the check that actually catches a mixed frame.
	LandingSession::Origin origin{};
	origin.valid = record.origin_valid;
	origin.latitude_deg = record.origin_latitude_deg;
	origin.longitude_deg = record.origin_longitude_deg;
	origin.timestamp = record.origin_timestamp;
	origin.xy_reset_counter = record.origin_xy_reset_counter;

	LandingSession::Sample &pre_arm = session.pre_arm;
	pre_arm.valid = record.pre_arm_valid;
	pre_arm.timestamp = record.pre_arm_timestamp;
	pre_arm.latitude_deg = record.pre_arm_latitude_deg;
	pre_arm.longitude_deg = record.pre_arm_longitude_deg;
	pre_arm.local_x_m = record.pre_arm_local_x_m;
	pre_arm.local_y_m = record.pre_arm_local_y_m;
	pre_arm.origin = origin;

	LandingSession::Sample &handoff = session.handoff;
	handoff.valid = record.handoff_valid;
	handoff.timestamp = record.handoff_timestamp;
	handoff.latitude_deg = record.handoff_latitude_deg;
	handoff.longitude_deg = record.handoff_longitude_deg;
	handoff.local_x_m = record.handoff_local_x_m;
	handoff.local_y_m = record.handoff_local_y_m;
	handoff.origin = origin;

	session.handoff_heading_rad = static_cast<double>(record.handoff_heading_rad_ned);

	return session;
}

LandingGeometry::Limits Phase5LandingPlan::toLimits(const Declared &declared, double fw_lnd_ang_deg)
{
	// The remaining fields keep the member defaults documented at their definitions. They are
	// reviewed engineering tolerances -- course, frame and glide-slope margins, the exit-course
	// factor, the runway heading tolerance and the input TTL -- not scenario data, and requiring an
	// operator to declare a tolerance would invite it to be set to whatever makes the mission pass.
	LandingGeometry::Limits limits{};
	limits.minimum_separation_m = declared.minimum_separation_m;
	limits.maximum_approach_length_m = declared.maximum_approach_length_m;
	limits.fw_lnd_ang_deg = fw_lnd_ang_deg;
	return limits;
}

LandingGeometry::Runway Phase5LandingPlan::toRunway(const Declared &declared)
{
	LandingGeometry::Runway runway{};
	runway.valid = declared.runway_declared;
	runway.anchor_latitude_deg = declared.runway_anchor_latitude_deg;
	runway.anchor_longitude_deg = declared.runway_anchor_longitude_deg;
	runway.heading_deg = declared.runway_heading_deg;
	runway.length_m = declared.runway_length_m;
	runway.width_m = declared.runway_width_m;
	runway.lateral_margin_m = declared.runway_lateral_margin_m;
	runway.longitudinal_margin_m = declared.runway_longitudinal_margin_m;
	runway.required_rollout_m = declared.required_rollout_m;
	return runway;
}

LandingGeometry::Clearance Phase5LandingPlan::toClearance(const Declared &declared)
{
	LandingGeometry::Clearance clearance{};
	clearance.valid = declared.clearance_declared;
	clearance.max_corridor_elevation_m = declared.clearance_max_corridor_elevation_m;
	clearance.touchdown_zone_m = declared.clearance_touchdown_zone_m;
	clearance.required_clearance_m = declared.clearance_required_m;
	return clearance;
}

bool Phase5LandingPlan::altitudeAmsl(const Item &item, bool home_altitude_valid, double home_altitude_amsl_m,
				     double &altitude_amsl_m)
{
	if (!item.altitude_is_relative) {
		// Already AMSL, exactly as PX4 reads it.
		altitude_amsl_m = static_cast<double>(item.altitude_m);
		return true;
	}

	if (!home_altitude_valid) {
		// A home-relative altitude with no home altitude has no AMSL value. Substituting zero, the
		// planned home or the vehicle's current altitude would each produce a glide slope that
		// belongs to a different flight, so this is a refusal.
		return false;
	}

	// `MissionBlock::get_absolute_altitude_for_item()`: relative means relative to home.
	altitude_amsl_m = static_cast<double>(item.altitude_m) + home_altitude_amsl_m;
	return true;
}

const char *Phase5LandingPlan::reasonToken(uint8_t reason)
{
	switch (reason) {
	case REASON_LIMITS_ABSENT:              return "limits_absent";
	case REASON_MISSION_ITEMS_UNAVAILABLE:  return "mission_items_unavailable";
	case REASON_ALTITUDE_DATUM_UNAVAILABLE: return "altitude_datum_unavailable";
	default: break;
	}

	return Phase5MissionOverlay::reasonToken(reason);
}

const char *Phase5LandingPlan::reasonText(uint8_t reason)
{
	switch (reason) {
	case REASON_LIMITS_ABSENT:
		return "The scenario limits the landing geometry is checked against were not declared, so no "
		       "effective landing target was derived.";

	case REASON_MISSION_ITEMS_UNAVAILABLE:
		return "The uploaded LOITER_TO_ALT or LAND mission item could not be read back, so the landing "
		       "geometry could not be derived for the uploaded pattern.";

	case REASON_ALTITUDE_DATUM_UNAVAILABLE:
		return "An uploaded landing altitude is relative to home but no valid home altitude is available "
		       "to convert it, so the two item altitudes are not on one datum and the glide slope would "
		       "be wrong.";

	default: break;
	}

	return Phase5MissionOverlay::reasonText(reason);
}

} // namespace runwaytakeoff
