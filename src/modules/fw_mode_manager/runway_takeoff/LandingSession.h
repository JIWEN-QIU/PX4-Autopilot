/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
#pragma once

// Phase 5 PX4-owned landing-session record.
//
// The record captures the *actual PX4-estimated* vehicle position observed while disarmed and
// freezes it at the Arm transition, then extends the same record with the accepted Phase 3
// completed-handoff position and yaw. It exists so a later Phase 5 geometry consumer never has
// to substitute PX4 Home, the QGC planned home position, or a position sampled after Arm.
//
// Both captures are tied to the cycle that actually produced them, and neither can be taken from
// a later one. The pre-Arm capture is the newest estimate the record observed *while disarmed*:
// the cycle that detects the Arm edge is not a legal source, because the arm command and the
// estimator publish interleave and nothing available here can show that cycle's sample predates
// the edge. The handoff position comes from the record's own observation of the cycle whose stamp
// GroundAlignment wrote into the accepted handoff, so the cycle that merely *notices* the
// acceptance cannot pair it with a newer, moved estimate.
//
// Lifetime: fw_mode_manager owns one instance, and the record is deliberately NOT coupled to
// GroundAlignment's takeoff-only reset. It survives the normal Phase 3 handoff, takeoff and the
// landing mission, and is invalidated by rearm, reboot, manual abort, disarm and any exit from
// the approved Phase 3-to-mission navigation chain.
//
// The captured points are write-once. A later estimator local-origin refresh is reported only as
// a reprojection of the locked WGS84 captures under the new origin; it never rewrites a captured
// point. This type holds no target, setpoint or command, so a refresh can never become new
// geometry by construction.
//
// Deliberately free of PX4 headers (no uORB, no hrt, no geo.h): the record is pure policy over
// plain inputs, so its capture, rejection and invalidation behaviour is executed on the host by
// `test/phase5_session_record_snapshot_test.py` rather than only asserted against source text.
// fw_mode_manager adapts uORB topics to these types and publishes `phase5_session_record`.

#include <cmath>
#include <cstdint>

namespace runwaytakeoff
{

class LandingSession
{
public:
	enum class State : uint8_t {
		Idle = 0,             // no open armed session; tracking the newest disarmed estimate
		Armed = 1,            // pre-Arm capture frozen, waiting for the Phase 3 handoff
		HandoffLatched = 2,   // complete and valid
		Invalid = 3,          // invalidated for `reason`; terminal until the next Arm transition
	};

	enum Reason : uint8_t {
		REASON_NONE = 0,
		REASON_DISARMED = 1,
		REASON_REARM = 2,
		REASON_REBOOT = 3,
		REASON_MANUAL_ABORT = 4,
		REASON_CHAIN_EXIT = 5,
		REASON_PRE_ARM_CAPTURE_MISSING = 6,
		REASON_NON_FINITE = 7,
		REASON_STALE_POSITION = 8,
		REASON_BOOT_MISMATCH = 9,
		REASON_SESSION_MISMATCH = 10,
		REASON_ORIGIN_MISMATCH = 11,
		REASON_BOOT_IDENTITY_UNAVAILABLE = 12,
		REASON_NO_VALID_POSITION = 13,
	};

	// Estimator sample freshness bound. The estimator publishes far faster than this, so a sample
	// older than this at a capture boundary means the estimate is not current, and the capture is
	// refused rather than built from a stale position.
	static constexpr uint64_t kSampleTtlUs = 500'000;

	// Equirectangular reference radius, identical to CONSTANTS_RADIUS_OF_EARTH in lib/geo/geo.h.
	static constexpr double kRadiusOfEarth = 6371000.0;

	// Estimator local-origin identity. Compared field by field; the values are stored verbatim
	// from vehicle_local_position, never computed, so exact comparison is meaningful.
	struct Origin {
		bool valid{false};
		double latitude_deg{NAN};
		double longitude_deg{NAN};
		uint64_t timestamp{0};
		uint32_t xy_reset_counter{0};
	};

	// One PX4-estimated position sample. `timestamp == 0` means "no estimate observed yet"; it is
	// the state before the estimator has ever produced a usable global/local fix.
	struct Sample {
		bool valid{false};
		uint64_t timestamp{0};
		double latitude_deg{NAN};
		double longitude_deg{NAN};
		float local_x_m{NAN};
		float local_y_m{NAN};
		Origin origin{};
	};

	// A Phase 3 completed-handoff claim. `accepted_cycle` is the identity of the cycle in which
	// GroundAlignment accepted the handoff, which the owner must stamp with the same cycle time it
	// passes to `update()`. The claim deliberately carries no position: the record takes that from
	// its own observation of `accepted_cycle`, so a caller cannot pair an accepted handoff with an
	// estimate from any other cycle.
	struct Handoff {
		bool valid{false};
		uint64_t accepted_cycle{0};
		uint64_t px4_boot_nonce{0};
		uint64_t sender_session_id{0};
		uint64_t sequence{0};
		float heading_rad_ned{NAN};
	};

	struct Record {
		uint8_t state{static_cast<uint8_t>(State::Idle)};
		uint8_t reason{REASON_NONE};
		bool valid{false};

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

		Origin origin{};

		uint32_t origin_refresh_count{0};
		bool refreshed_valid{false};
		Origin refreshed_origin{};
		float pre_arm_refreshed_local_x_m{NAN};
		float pre_arm_refreshed_local_y_m{NAN};
		float handoff_refreshed_local_x_m{NAN};
		float handoff_refreshed_local_y_m{NAN};
	};

	// Per-cycle update. `armed` and `manual_abort` mirror Commander state, `chain_ok` is true
	// while the vehicle is inside the approved AUTO_TAKEOFF -> AUTO_MISSION chain, and
	// `px4_boot_nonce` is the PX4-owned boot identity (0 while no consumer has published one).
	// `now` identifies the cycle: the owner must pass the same clock value it stamps into a
	// `Handoff`, so an accepted handoff can be resolved back to the estimate `sample` carries here.
	void update(uint64_t now, bool armed, bool chain_ok, bool manual_abort, uint64_t px4_boot_nonce,
		    const Sample &sample);

	// Present an accepted Phase 3 handoff. An invalid claim is ignored; the owner only calls this
	// while PX4 holds a valid completed handoff. Both captures are write-once.
	void latchHandoff(const Handoff &handoff, uint64_t now);

	const Record &record() const { return _record; }
	State state() const { return _state; }

	// Reprojection of a locked WGS84 capture into a local frame, mirroring
	// `MapProjection::project()` so refreshed coordinates land in the same frame PX4 reports.
	static void projectToLocal(const Origin &origin, double latitude_deg, double longitude_deg, float &x, float &y);

private:
	static bool originEquals(const Origin &a, const Origin &b);
	static bool sampleUsable(uint64_t now, const Sample &sample, Reason &reason);

	void updateBootIdentity(uint64_t px4_boot_nonce);
	void clearCaptures();
	void closeSession(Reason reason);
	void invalidate(Reason reason);
	void freezePreArm(const Sample &sample);
	void updateOriginRefresh(const Sample &sample, uint64_t now);

	State _state{State::Idle};
	bool _armed{false};
	bool _chain_entered{false};
	bool _has_latest{false};
	uint64_t _boot_nonce{0};
	uint64_t _armed_session_id{0};
	uint64_t _arm_timestamp{0};
	Sample _latest{};
	Record _record{};

	// This cycle's estimate and the one before it. An accepted Phase 3 handoff is only observed on
	// the cycle *after* the one that accepted it — the owner evaluates the record before the
	// takeoff controller runs, and the handoff is cleared as soon as the chain is left — so the
	// estimate belonging to the acceptance is the previous cycle's, not the current one's.
	uint64_t _cycle_timestamp{0};
	Sample _cycle_sample{};
	uint64_t _previous_cycle_timestamp{0};
	Sample _previous_cycle_sample{};
};

} // namespace runwaytakeoff
