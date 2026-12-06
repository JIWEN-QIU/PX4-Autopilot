/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
#pragma once

// The mission-item boundary that turns a validated `LandingGeometry::Result` into the two effective
// mission items the navigator actually flies.
//
// `LandingGeometry` answers *what* the landing geometry should be. This type answers the narrower
// and more dangerous question: *what exactly gets written, into which fields, and what is refused*.
// It exists as its own unit because that is where "preserve the uploaded mission" can be broken --
// a caller can derive perfect geometry and still destroy the operator's radius, direction, altitude
// or indices while injecting it.
//
// The overlay rewrites exactly four values, all of them positions:
//
//   loiter item  lat/lon  <- C   the effective loiter centre
//   land item    lat/lon  <- F   the effective LAND target
//
// and sets the two flags the native tangent rewrite requires (`loiter_exit_xtrack`, `force_heading`),
// which `LandingGeometry` has already validated as present in the upload and cannot be false in an
// accepted result. Nothing else is touched:
//
//   * `loiter_radius` is left exactly as uploaded, because its *sign* is the orbit direction PX4
//     reads (`mission_block.cpp` sets `loiter_direction_counter_clockwise = loiter_radius < 0`) and
//     its magnitude is the radius the tangent is taken at;
//   * both altitudes are left exactly as uploaded, because the flown glide slope is derived *from*
//     them (`H / L`) and rewriting either would silently change the approach the geometry was
//     validated against;
//   * `nav_cmd`, the mission indices and every unrelated item are untouched.
//
// T is deliberately *not* written. PX4 computes the tangent exit itself, from the orbit centre and
// the next waypoint, inside `MissionBlock::is_mission_item_reached_or_completed()`; injecting a
// tangent point as well would be a second, competing source of the same value. The derivation's job
// is to make the centre and the LAND target such that the tangent PX4 computes *is* the planned one,
// and `phase5_landing_geometry_native_conformance_harness.cpp` measures that it is (worst case
// 5.8e-4 m over the heading and altitude sweep).
//
// Every refusal path returns the caller's items unchanged with `applied == false` and a reason, so a
// caller that ignores `applied` still cannot fly a target from a rejected derivation. The overlay
// additionally re-checks the values it is about to preserve against the ones the geometry reports it
// preserved: if the two disagree, the upload changed under the derivation and the overlay refuses
// rather than injecting a target computed for a different pattern.
//
// Deliberately free of PX4 headers, like `LandingGeometry` and `LandingSession`, so it is executed by
// the host test suites rather than only read.

#include <cstdint>

#include "LandingGeometry.h"

namespace runwaytakeoff
{

// The mutable geometry of one mission item, as the navigator holds it. This is a view, not a
// mission item: it carries only the fields the overlay is allowed to reason about.
struct MissionItemView {
	int32_t nav_cmd{0};
	double latitude_deg{NAN};
	double longitude_deg{NAN};
	// Signed: positive is clockwise, negative is counter-clockwise. Carried through unchanged.
	float loiter_radius_m{NAN};
	float altitude_m{NAN};
	bool loiter_exit_xtrack{false};
	bool force_heading{false};
};

class Phase5MissionOverlay
{
public:
	enum Reason : uint8_t {
		REASON_NONE = LandingGeometry::REASON_NONE,

		// 1..33 are `LandingGeometry::Reason`, passed through unchanged, so an operator sees the
		// derivation's own first failure rather than a generic overlay complaint.

		// --- Overlay-specific refusals --------------------------------------------------------
		REASON_ITEM_NOT_LOITER_TO_ALT = 64, // the item to rewrite is not the loiter the geometry solved for
		REASON_ITEM_NOT_LAND = 65,          // the item to rewrite is not a LAND item
		REASON_INDEX_ORDER_INVALID = 66,    // the geometry's indices do not put LAND after the loiter
		REASON_RADIUS_NOT_PRESERVED = 67,   // the item's radius/direction is not what the geometry preserved
		REASON_ALTITUDE_NOT_PRESERVED = 68, // an item's altitude is not what the geometry preserved
		REASON_EXIT_FLAGS_MISSING = 69,     // an accepted result without the flags the tangent rewrite needs
		REASON_EFFECTIVE_TARGET_INVALID = 70, // a target the geometry reported is not finite
	};

	struct Overlay {
		// True only when every refusal check passed and the two items below are the effective ones.
		bool applied{false};
		uint8_t reason{REASON_NONE};
		MissionItemView loiter{}; // the loiter item as it should be flown
		MissionItemView land{};   // the LAND item as it should be flown
		// Which of the four positions actually moved. An accepted derivation whose effective
		// targets coincide with the upload is legal and must be reported as unchanged rather than
		// as a rewrite, so the operator-facing record does not claim an edit that did not happen.
		bool loiter_moved{false};
		bool land_moved{false};
	};

	// `loiter` and `land` are the navigator's *working copies* of the uploaded items, on their way
	// to becoming position setpoints. They are read, never stored, and the originals are never
	// reachable from here: the stored mission is the caller's to preserve.
	static Overlay apply(const LandingGeometry::Result &geometry, const MissionItemView &loiter,
			     const MissionItemView &land);

	// The stable snake_case token an operator-facing status surface carries for `reason`. Delegates
	// to `LandingGeometry::reasonToken()` for the derivation's own reasons.
	static const char *reasonToken(uint8_t reason);

	// The operator-readable sentence for `reason`. Never empty, and distinct per reason.
	static const char *reasonText(uint8_t reason);

	// `NAV_CMD_LOITER_TO_ALT` and `NAV_CMD_LAND` from `navigator/navigation.h`. Mirrored rather than
	// included for the same reason `LandingGeometry` mirrors the geodesy: `navigation.h` pulls in
	// uORB-generated headers, which cannot be compiled on the host. The test suite pins these
	// against the firmware enum.
	static constexpr int32_t kNavCmdLoiterToAlt = 31;
	static constexpr int32_t kNavCmdLand = 21;
};

} // namespace runwaytakeoff
