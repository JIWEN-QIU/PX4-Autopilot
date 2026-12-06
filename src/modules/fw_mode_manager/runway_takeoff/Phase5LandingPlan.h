/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
#pragma once

// The runtime input adapter and single production entry point for Phase 5 landing geometry.
//
// `LandingGeometry` derives geometry from a session, an uploaded pattern, a runway, a clearance
// declaration and a limit set. `Phase5MissionOverlay` turns an accepted result into the two
// effective mission items. Neither of them can see PX4 state, and neither of them is allowed to
// guess: every input they consume has to be produced from something that actually exists at
// runtime. This type is that producer, and it is the only place where "what the vehicle knows" is
// translated into "what the derivation is told".
//
// It exists as its own pure unit, free of PX4 headers like its three neighbours, so the translation
// itself -- which captured local pair is used, which origin goes with it, which altitude datum the
// pattern is expressed on, what happens when a declaration is missing -- is executed on the host by
// `test/phase5_landing_plan_snapshot_test.py` rather than only read. The navigator and
// fw_mode_manager each adapt their uORB topics to `Inputs` and call `build()`; nothing else computes
// a landing plan.
//
// Three translation decisions are worth stating, because each one is a place where a plausible
// shortcut would silently produce geometry that does not describe the flight:
//
//   * **Which local pair.** A `LandingSession::Record` carries two local pairs per capture: the
//     captured one, in the frame that was current when it was taken, and a refreshed one, in the
//     frame current after a later estimator origin reset. They are different frames. The adapter
//     takes the *captured* pair with the *captured* origin, because that is the pair the record
//     guarantees is self-consistent, and `LandingGeometry` re-checks that self-consistency. The
//     refreshed pair is a reprojection for display; using it would mean pairing an origin with a
//     capture that was never taken in it.
//
//   * **Which frame the published local pair is in.** The opposite direction, and deliberately not
//     symmetric with the bullet above. The *inputs* are taken captured-pair-with-captured-origin,
//     because an input has to be self-consistent. The *accepted targets* are held in WGS84 and are
//     what a later refresh reprojects, because an output has to name the point the vehicle is flying
//     to: after the estimator re-anchors the frame, a local pair left in the derivation's frame
//     denotes a different place. `publishedLocalTargets()` is that reprojection, and it is a
//     projection of the accepted targets -- never a re-derivation, and never the record's refreshed
//     capture pairs.
//
//   * **Which altitude datum.** `mission_item_s.altitude` is AMSL, but `altitude_is_relative` makes
//     it home-relative, and PX4 converts with `altitude + home_alt` (`MissionBlock::
//     get_absolute_altitude_for_item()`). The derivation's glide slope is `H / L` with H the
//     difference of the two item altitudes, so both have to be on one datum or the slope is wrong
//     by the home altitude. The adapter converts each item to AMSL with the *live* home altitude
//     and rejects when a relative altitude has no valid home altitude to convert with, rather than
//     substituting zero or the planned home.
//
//   * **What is declared and what is derived.** Runway rectangle, terrain/obstacle clearance and
//     the scenario limits are declarations. Nothing in this repository is a machine-readable runway
//     or terrain model, so an absent declaration is a rejection with the derivation's own
//     `REASON_RUNWAY_GEOMETRY_ABSENT` / `REASON_CLEARANCE_ABSENT`, never a default. The engineering
//     tolerances inside `LandingGeometry::Limits` (course, frame and glide-slope margins, the exit
//     course factor, the runway heading tolerance, the input TTL) are implementation constants with
//     defaults documented at their definitions; they are not operator declarations and this adapter
//     does not require them.
//
// Fail-closed, and in one direction only: every output is the caller's to ignore, but a rejected
// plan leaves `geometry.valid` false and `overlay.applied` false with every target NaN, so a caller
// that ignores `valid` still cannot inject anything. `reason` is the first failed check in the
// derivation's own vocabulary where one of its reasons fits, so the operator sees one status
// surface's worth of reasons rather than two overlapping ones.

#include <cmath>
#include <cstdint>

#include "LandingGeometry.h"
#include "Phase5MissionOverlay.h"

namespace runwaytakeoff
{

class Phase5LandingPlan
{
public:
	enum Reason : uint8_t {
		REASON_NONE = LandingGeometry::REASON_NONE,

		// 1..33 are `LandingGeometry::Reason` and 64..70 are `Phase5MissionOverlay::Reason`, both
		// passed through unchanged, so the operator sees the first real cause rather than an
		// adapter-level restatement of it. `REASON_RUNWAY_GEOMETRY_ABSENT` and
		// `REASON_CLEARANCE_ABSENT` are raised here as well as inside the derivation, because an
		// absent declaration never reaches the derivation at all; the reason is the same one either
		// way, so the vocabulary stays single.

		// --- Adapter-specific refusals --------------------------------------------------------
		REASON_LIMITS_ABSENT = 96,              // no scenario limit declaration was supplied
		REASON_MISSION_ITEMS_UNAVAILABLE = 97,  // the uploaded loiter or LAND item could not be read
		REASON_ALTITUDE_DATUM_UNAVAILABLE = 98, // a relative item altitude has no valid home altitude
	};

	// The published `phase5_session_record`, field for field. Mirrored rather than included so this
	// header stays free of generated uORB headers, exactly as `Phase5MissionOverlay` mirrors the two
	// NAV_CMD values.
	struct Record {
		bool valid{false};
		uint8_t state{0};
		uint8_t reason{0};
		uint64_t px4_boot_nonce{0};
		uint64_t armed_session_id{0};
		uint64_t arm_timestamp{0};

		bool pre_arm_valid{false};
		uint64_t pre_arm_timestamp{0};
		double pre_arm_latitude_deg{NAN};
		double pre_arm_longitude_deg{NAN};
		float pre_arm_local_x_m{NAN};
		float pre_arm_local_y_m{NAN};

		bool handoff_valid{false};
		uint64_t handoff_timestamp{0};
		uint64_t handoff_px4_boot_nonce{0};
		uint64_t handoff_sender_session_id{0};
		uint64_t handoff_sequence{0};
		float handoff_heading_rad_ned{NAN};
		double handoff_latitude_deg{NAN};
		double handoff_longitude_deg{NAN};
		float handoff_local_x_m{NAN};
		float handoff_local_y_m{NAN};

		bool origin_valid{false};
		double origin_latitude_deg{NAN};
		double origin_longitude_deg{NAN};
		uint64_t origin_timestamp{0};
		uint32_t origin_xy_reset_counter{0};

		// The post-capture local-origin refresh, as the record reports it. `refreshed_origin.valid`
		// mirrors `refreshed_valid` rather than being carried separately on the topic: the record only
		// ever installs a refreshed origin that was itself valid, so a refresh whose origin could not
		// be projected with is not a state the topic can be in. See `publishedLocalTargets()` for what
		// the adapter does with it.
		uint32_t origin_refresh_count{0};
		bool refreshed_valid{false};
		LandingSession::Origin refreshed_origin{};
	};

	// One uploaded mission item, as the navigator reads it back out of the mission store. `altitude_m`
	// is exactly the value the item carries, on whatever datum `altitude_is_relative` names; the
	// adapter is what puts it on AMSL, so the caller must not pre-convert.
	struct Item {
		bool present{false};
		int32_t index{-1};
		int32_t nav_cmd{0};
		double latitude_deg{NAN};
		double longitude_deg{NAN};
		float loiter_radius_m{NAN}; // signed: positive clockwise, negative counter-clockwise
		float altitude_m{NAN};
		bool altitude_is_relative{false};
		bool loiter_exit_xtrack{false};
		bool force_heading{false};
	};

	// The operator's explicit scenario declarations. Each group has a `*_declared` flag and the
	// group is refused as a whole when the flag is clear: a half-declared runway is not partially
	// usable, it is a different runway than the one described.
	struct Declared {
		bool runway_declared{false};
		double runway_anchor_latitude_deg{NAN};
		double runway_anchor_longitude_deg{NAN};
		double runway_heading_deg{NAN};
		double runway_length_m{NAN};
		double runway_width_m{NAN};
		double runway_lateral_margin_m{NAN};
		double runway_longitudinal_margin_m{NAN};
		double required_rollout_m{NAN};

		bool clearance_declared{false};
		double clearance_max_corridor_elevation_m{NAN};
		double clearance_touchdown_zone_m{NAN};
		double clearance_required_m{NAN};

		bool limits_declared{false};
		double minimum_separation_m{NAN};
		double maximum_approach_length_m{NAN};
	};

	struct Inputs {
		// The operator opted in. Carried on the plan so the status surface and the ground-release
		// gate read the same value rather than two independent parameter reads that could disagree.
		bool enabled{false};
		// The mission carries a LOITER_TO_ALT immediately followed by a LAND item at all. False
		// means there is no Phase 5 landing pattern to derive for; it is reported rather than
		// treated as a fault.
		bool pattern_present{false};

		Record record{};
		Item loiter{};
		Item land{};
		Declared declared{};

		// Live home altitude and its validity, for the relative-to-AMSL conversion. `valid_alt`
		// from the `home_position` topic; an invalid home altitude does not get a stand-in.
		bool home_altitude_valid{false};
		double home_altitude_amsl_m{NAN};

		// Live `FW_LND_ANG`, the glide-slope bound the mode manager clamps against at runtime.
		double fw_lnd_ang_deg{NAN};

		uint64_t now_us{0};
	};

	struct Plan {
		// The operator opted in. Read by both gates below as well as reported, because "off" and
		// "refused" call for opposite behaviour: off flies the upload unchanged, refused must not.
		bool enabled{false};
		bool pattern_present{false};
		// The derivation accepted and the overlay applied, so a coherent effective target exists and
		// is internally consistent. This is a statement about the inputs and the arithmetic, not about
		// permission: an accepted plan is neither injectable nor releasable on its own, and a disabled
		// vehicle can carry `valid == true` with a fully populated `geometry` for inspection while
		// nothing derived here reaches a mission item. `enabled` is what separates "would have been
		// accepted" from "was accepted and used", and both gates below test it.
		bool valid{false};
		uint8_t reason{REASON_NONE};

		LandingGeometry::Result geometry{};
		Phase5MissionOverlay::Overlay overlay{};

		// The uploaded pattern this plan was derived for, recorded whatever the outcome. Reported
		// next to a refusal because seeing what was sent is what makes the refusal diagnosable, and
		// next to an acceptance because it is what the effective targets have to be compared with to
		// see whether the geometry moved anything. `-1` and NaN when the items were not reachable.
		int32_t loiter_index{-1};
		int32_t land_index{-1};
		double uploaded_loiter_latitude_deg{NAN};
		double uploaded_loiter_longitude_deg{NAN};
		double uploaded_land_latitude_deg{NAN};
		double uploaded_land_longitude_deg{NAN};
	};

	// Which estimation frame a published local pair is expressed in. Mirrors the tokens on
	// `phase5_landing_target`, so the adapter and the topic cannot name different states.
	enum LocalFrame : uint8_t {
		LOCAL_FRAME_CAPTURED = 0,    // the derivation's own frame; no refresh has been reported
		LOCAL_FRAME_REFRESHED = 1,   // the refreshed frame the pairs below were projected into
		LOCAL_FRAME_UNAVAILABLE = 2, // a refresh was reported whose origin could not be projected with
	};

	// The three effective targets in local metres, in the frame `frame` names.
	struct PublishedLocal {
		LandingGeometry::Vec2 tangent{};
		LandingGeometry::Vec2 loiter_center{};
		LandingGeometry::Vec2 land{};
		LocalFrame frame{LOCAL_FRAME_CAPTURED};
		uint32_t origin_refresh_count{0};
	};

	// The local expression of the accepted effective targets, under the frame that is current now.
	//
	// This is the one thing about a locked plan that a local-origin refresh *does* change, and it is
	// why the plan being frame-independent is not the whole answer: the accepted targets are WGS84 and
	// the plan is never re-derived, so a refresh cannot move them -- but the local pair published
	// beside them is a statement about where they are in the estimator's frame, and that frame is
	// what moved. Pairing a refreshed origin with a pair left in the derivation's frame is the
	// mixed-frame failure `LandingGeometry` refuses on its inputs, and it is no less wrong here just
	// because nothing in the flight path reads the result yet.
	//
	// Three total outcomes, and the caller publishes all three rather than a pair plus a guess:
	//
	//   * no refresh reported -- the geometry's own pairs, LOCAL_FRAME_CAPTURED;
	//   * a refresh whose origin is usable -- each accepted WGS84 target projected into that origin,
	//     LOCAL_FRAME_REFRESHED;
	//   * a refresh whose origin is not usable -- all three pairs NaN, LOCAL_FRAME_UNAVAILABLE.
	//
	// The third is not a fallback to the first. A refresh that cannot be projected with leaves the
	// target where it is, which is a fact about the *frame*, not permission to describe it in one the
	// vehicle has left. `origin_refresh_count` is carried in every case so a consumer can tell one
	// refreshed frame from the next.
	static PublishedLocal publishedLocalTargets(const LandingGeometry::Result &geometry, const Record &record);

	// Build the plan. Never returns a target from a rejected input; see the header comment.
	static Plan build(const Inputs &inputs);

	// The ground-release gate, as a single total function so the release decision in
	// fw_mode_manager and the Navigator integration test cannot drift apart.
	//
	// `plan_available` is false while no plan has ever been published for this armed session. That
	// is deliberately an inhibition and not an abstention: the release decision is made at the
	// moment PX4 would otherwise start the takeoff roll, and "the landability of this mission has
	// not been established" is exactly the condition the approved plan says must hold back the
	// release. A disabled feature is the only way to release unverified, and `enabled` is a
	// parameter the operator has to set.
	static bool groundReleaseBlocked(bool enabled, bool plan_available, bool valid);

	// The mission-item boundary's gate, the counterpart of `groundReleaseBlocked()` for a vehicle that
	// is already flying. True means the uploaded LOITER_TO_ALT -> LAND pair must not be converted into
	// position setpoints, because the operator asked for a validated landing geometry for it and the
	// derivation refused.
	//
	// It is a separate function from the release gate because the two answer different questions and
	// only one of them is about being on the ground. `pattern_present` is the term the release gate
	// does not need and this one cannot do without: with no LAND item uploaded there is no landing
	// target to fall through to, and refusing to fly the mission for that would turn "this mission has
	// no landing pattern", which is reported and not a fault, into a hold.
	//
	// Written out as one total function for the same reason as the release gate: the navigator and the
	// integration test that drives it must not be able to disagree about when the upload is unflyable.
	static bool uploadedLandingPatternBlocked(bool enabled, bool pattern_present, bool valid);

	// The provenance a published verdict carries, and the provenance of the flight it would be used
	// for. The ground-release gate caches a verdict between publications, so it has to be able to ask
	// whether the thing it cached still describes the flight in front of it; without that, the last
	// verdict of one armed session outlives the session and speaks for the next one.
	struct PlanProvenance {
		uint64_t armed_session_id{0};
		uint64_t px4_boot_nonce{0};
		uint32_t mission_id{0};
		uint64_t timestamp{0}; // publication time of the verdict, 0 when none has been received
	};

	// Whether `verdict` may be used for a flight whose identity is `current`, at `now_us`.
	//
	// Two independent conditions, and both are needed. The identities -- armed session, boot nonce,
	// mission -- say the verdict is about *this* flight; a mismatch is a verdict from a flight that
	// has ended, and there is nothing to carry across because a plan is derived from the captures of
	// one session and the items of one mission. The age says the verdict is *current*; matching
	// identities survive a navigator that has stopped publishing, which is exactly the state in which
	// a stale acceptance is most dangerous.
	static bool provenanceMatches(const PlanProvenance &verdict, const PlanProvenance &current,
				      uint64_t now_us, uint64_t max_age_us);

	// The stable snake_case token an operator-facing status surface carries for `reason`. Delegates
	// to `Phase5MissionOverlay::reasonToken()`, which itself delegates to `LandingGeometry`.
	static const char *reasonToken(uint8_t reason);

	// The operator-readable sentence for `reason`. Never empty, and distinct per reason.
	static const char *reasonText(uint8_t reason);

private:
	// Both components of a local point are finite. Named because the three published pairs are tested
	// as pairs, and a check written once per component is a check that can be written for five of them.
	static bool finitePair(const LandingGeometry::Vec2 &point);

	static LandingGeometry::Session toSession(const Record &record);
	static LandingGeometry::Limits toLimits(const Declared &declared, double fw_lnd_ang_deg);
	static LandingGeometry::Runway toRunway(const Declared &declared);
	static LandingGeometry::Clearance toClearance(const Declared &declared);

	// The item's altitude on the AMSL datum the derivation requires. False when the item is
	// home-relative and no valid home altitude is available to convert it with.
	static bool altitudeAmsl(const Item &item, bool home_altitude_valid, double home_altitude_amsl_m,
				 double &altitude_amsl_m);
};

} // namespace runwaytakeoff
