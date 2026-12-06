/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

#include "Phase5MissionOverlay.h"

#include <cmath>
#include <cstring>

namespace runwaytakeoff
{

namespace
{

// The uploaded radius and the radius the geometry reports it preserved have to be the same number,
// sign included. Compared as bit patterns rather than with a tolerance: both come from the same
// `mission_item_s` float, so any difference at all means the mission changed between the derivation
// and the injection, which is exactly the case this check exists to catch.
bool sameFloat(float a, float b)
{
	return std::memcmp(&a, &b, sizeof(float)) == 0;
}

// The same exact comparison for the derivation's own `double` results, which are carried through
// without a round trip through `float`. Used where the derivation reports what it preserved and the
// overlay checks its account against the item: any difference is a fault, not a tolerance question.
// Written with `memcmp` because the firmware compiles with `-Wfloat-equal`.
bool sameDouble(double a, double b)
{
	return std::memcmp(&a, &b, sizeof(double)) == 0;
}

} // namespace

Phase5MissionOverlay::Overlay Phase5MissionOverlay::apply(const LandingGeometry::Result &geometry,
		const MissionItemView &loiter, const MissionItemView &land)
{
	Overlay out{};
	out.loiter = loiter;
	out.land = land;

	// The derivation refused. Pass its own first-failure reason through unchanged: a later overlay
	// complaint must never overwrite the cause the operator needs to see.
	if (!geometry.valid) {
		out.reason = geometry.reason;
		return out;
	}

	// --- The items are the ones the geometry solved for ---------------------------------------
	if (loiter.nav_cmd != kNavCmdLoiterToAlt) {
		out.reason = REASON_ITEM_NOT_LOITER_TO_ALT;
		return out;
	}

	if (land.nav_cmd != kNavCmdLand) {
		out.reason = REASON_ITEM_NOT_LAND;
		return out;
	}

	if (geometry.loiter_index < 0 || geometry.land_index <= geometry.loiter_index) {
		out.reason = REASON_INDEX_ORDER_INVALID;
		return out;
	}

	// --- Nothing the operator uploaded is quietly changed --------------------------------------
	//
	// Radius and altitude are the two uploads whose rewriting would be invisible in the flown path
	// but decisive for it: the radius sign *is* the orbit direction, and H / L is the glide slope.
	// If the geometry's account of what it preserved disagrees with the item in hand, the pattern
	// moved and the derived targets no longer belong to it.
	// `preserved_loiter_radius_m` is the *signed* upload and `loiter_radius_m` is its magnitude, so
	// the item is compared against the signed one and the direction flag against the sign. Comparing
	// the signed upload against the magnitude would reject every counter-clockwise pattern.
	if (!sameFloat(loiter.loiter_radius_m, static_cast<float>(geometry.preserved_loiter_radius_m))
	    || geometry.loiter_counter_clockwise != (loiter.loiter_radius_m < 0.0f)
	    || !sameDouble(std::fabs(geometry.preserved_loiter_radius_m), geometry.loiter_radius_m)) {
		out.reason = REASON_RADIUS_NOT_PRESERVED;
		return out;
	}

	if (!sameFloat(loiter.altitude_m, static_cast<float>(geometry.preserved_loiter_altitude_m))
	    || !sameFloat(land.altitude_m, static_cast<float>(geometry.preserved_land_altitude_m))) {
		out.reason = REASON_ALTITUDE_NOT_PRESERVED;
		return out;
	}

	// An accepted derivation necessarily had both flags set -- `LandingGeometry` rejects the pattern
	// otherwise -- so a result that claims acceptance without them is internally inconsistent, not a
	// pattern to be repaired.
	if (!geometry.loiter_exit_xtrack || !geometry.force_heading) {
		out.reason = REASON_EXIT_FLAGS_MISSING;
		return out;
	}

	// --- The effective targets are injectable --------------------------------------------------
	if (!std::isfinite(geometry.loiter_center_latitude_deg) || !std::isfinite(geometry.loiter_center_longitude_deg)
	    || !std::isfinite(geometry.land_latitude_deg) || !std::isfinite(geometry.land_longitude_deg)) {
		out.reason = REASON_EFFECTIVE_TARGET_INVALID;
		return out;
	}

	// --- The four writes, and nothing else -----------------------------------------------------
	out.loiter.latitude_deg = geometry.loiter_center_latitude_deg;
	out.loiter.longitude_deg = geometry.loiter_center_longitude_deg;
	out.loiter.loiter_exit_xtrack = true;
	out.loiter.force_heading = true;

	out.land.latitude_deg = geometry.land_latitude_deg;
	out.land.longitude_deg = geometry.land_longitude_deg;

	out.loiter_moved = !sameDouble(out.loiter.latitude_deg, loiter.latitude_deg)
			   || !sameDouble(out.loiter.longitude_deg, loiter.longitude_deg);
	out.land_moved = !sameDouble(out.land.latitude_deg, land.latitude_deg)
			 || !sameDouble(out.land.longitude_deg, land.longitude_deg);

	out.applied = true;
	out.reason = REASON_NONE;
	return out;
}

const char *Phase5MissionOverlay::reasonToken(uint8_t reason)
{
	switch (reason) {
	case REASON_ITEM_NOT_LOITER_TO_ALT:  return "item_not_loiter_to_alt";
	case REASON_ITEM_NOT_LAND:           return "item_not_land";
	case REASON_INDEX_ORDER_INVALID:     return "index_order_invalid";
	case REASON_RADIUS_NOT_PRESERVED:    return "radius_not_preserved";
	case REASON_ALTITUDE_NOT_PRESERVED:  return "altitude_not_preserved";
	case REASON_EXIT_FLAGS_MISSING:      return "exit_flags_missing";
	case REASON_EFFECTIVE_TARGET_INVALID: return "effective_target_invalid";
	default: break;
	}

	return LandingGeometry::reasonToken(reason);
}

const char *Phase5MissionOverlay::reasonText(uint8_t reason)
{
	switch (reason) {
	case REASON_ITEM_NOT_LOITER_TO_ALT:
		return "The mission item to rewrite is not the LOITER_TO_ALT the landing geometry was derived for.";

	case REASON_ITEM_NOT_LAND:
		return "The mission item to rewrite is not the LAND item the landing geometry was derived for.";

	case REASON_INDEX_ORDER_INVALID:
		return "The derived landing geometry does not place LAND after the loiter item, so the effective "
		       "sequence cannot be applied.";

	case REASON_RADIUS_NOT_PRESERVED:
		return "The uploaded loiter radius or orbit direction is not the one the landing geometry was "
		       "derived with; the uploaded pattern changed and the effective targets no longer match it.";

	case REASON_ALTITUDE_NOT_PRESERVED:
		return "An uploaded landing altitude is not the one the landing geometry was derived with; the "
		       "uploaded pattern changed and the effective approach no longer matches it.";

	case REASON_EXIT_FLAGS_MISSING:
		return "The accepted landing geometry does not carry the loiter-exit flags PX4 needs to fly the "
		       "tangent exit, so the effective targets were not applied.";

	case REASON_EFFECTIVE_TARGET_INVALID:
		return "The landing geometry reported acceptance but an effective target is not a usable value, so "
		       "no target was applied.";

	default: break;
	}

	return LandingGeometry::reasonText(reason);
}

} // namespace runwaytakeoff
