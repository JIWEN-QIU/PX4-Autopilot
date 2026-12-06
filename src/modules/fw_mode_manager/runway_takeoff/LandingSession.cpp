/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
#include "LandingSession.h"

#include <algorithm>
#include <cstring>

namespace runwaytakeoff
{

namespace
{
constexpr double kPi = 3.14159265358979323846;

inline double radians(double degrees) { return degrees * (kPi / 180.0); }

// Exact identity of a stored coordinate. The origin fields are copied verbatim from
// `vehicle_local_position` and never computed here, so "same origin" means "same bits", and a
// tolerance would be the wrong instrument: two origins a nanometre apart are two different frames
// as far as a reprojection is concerned. Compared through integer bit patterns because PX4 is
// built with `-Wfloat-equal`.
inline uint64_t bits(double value)
{
	uint64_t encoded = 0;
	std::memcpy(&encoded, &value, sizeof(encoded));
	return encoded;
}
} // namespace

bool LandingSession::originEquals(const Origin &a, const Origin &b)
{
	return a.valid && b.valid
	       && a.timestamp == b.timestamp
	       && a.xy_reset_counter == b.xy_reset_counter
	       && bits(a.latitude_deg) == bits(b.latitude_deg)
	       && bits(a.longitude_deg) == bits(b.longitude_deg);
}

bool LandingSession::sampleUsable(const uint64_t now, const Sample &sample, Reason &reason)
{
	if (!sample.valid) {
		reason = REASON_NO_VALID_POSITION;
		return false;
	}

	const bool finite = std::isfinite(sample.latitude_deg) && std::isfinite(sample.longitude_deg)
			    && std::isfinite(sample.local_x_m) && std::isfinite(sample.local_y_m);

	if (!finite) {
		reason = REASON_NON_FINITE;
		return false;
	}

	// A sample dated in the future is as unusable as an old one: it cannot be shown to describe
	// the current estimate.
	if (sample.timestamp > now || now - sample.timestamp > kSampleTtlUs) {
		reason = REASON_STALE_POSITION;
		return false;
	}

	reason = REASON_NONE;
	return true;
}

void LandingSession::projectToLocal(const Origin &origin, const double latitude_deg, const double longitude_deg,
				    float &x, float &y)
{
	if (!origin.valid || !std::isfinite(latitude_deg) || !std::isfinite(longitude_deg)
	    || !std::isfinite(origin.latitude_deg) || !std::isfinite(origin.longitude_deg)) {
		x = NAN;
		y = NAN;
		return;
	}

	const double ref_lat_rad = radians(origin.latitude_deg);
	const double ref_lon_rad = radians(origin.longitude_deg);
	const double lat_rad = radians(latitude_deg);
	const double lon_rad = radians(longitude_deg);

	const double sin_lat = std::sin(lat_rad);
	const double cos_lat = std::cos(lat_rad);
	const double ref_sin_lat = std::sin(ref_lat_rad);
	const double ref_cos_lat = std::cos(ref_lat_rad);
	const double cos_d_lon = std::cos(lon_rad - ref_lon_rad);

	const double arg = std::max(-1.0, std::min(1.0, ref_sin_lat * sin_lat + ref_cos_lat * cos_lat * cos_d_lon));
	const double c = std::acos(arg);

	double k = 1.0;

	if (std::fabs(c) > 0.0) {
		k = c / std::sin(c);
	}

	x = static_cast<float>(k * (ref_cos_lat * sin_lat - ref_sin_lat * cos_lat * cos_d_lon) * kRadiusOfEarth);
	y = static_cast<float>(k * cos_lat * std::sin(lon_rad - ref_lon_rad) * kRadiusOfEarth);
}

void LandingSession::updateBootIdentity(const uint64_t px4_boot_nonce)
{
	if (px4_boot_nonce == 0) {
		// No PX4-owned boot identity has been published yet. That is expected before the Phase 3
		// gate runs, but it can never be treated as a match.
		return;
	}

	if (_boot_nonce == 0) {
		_boot_nonce = px4_boot_nonce;
		_record.px4_boot_nonce = _boot_nonce;
		return;
	}

	if (px4_boot_nonce != _boot_nonce) {
		// A different boot identity inside one process means the producer restarted. Every
		// capture that referred to the previous identity is unusable.
		_boot_nonce = px4_boot_nonce;
		_record.px4_boot_nonce = _boot_nonce;
		invalidate(REASON_REBOOT);
	}
}

void LandingSession::clearCaptures()
{
	_has_latest = false;
	_latest = Sample{};

	_record.pre_arm_valid = false;
	_record.pre_arm_timestamp = 0;
	_record.pre_arm_latitude_deg = NAN;
	_record.pre_arm_longitude_deg = NAN;
	_record.pre_arm_local_x_m = NAN;
	_record.pre_arm_local_y_m = NAN;

	_record.handoff_valid = false;
	_record.handoff_timestamp = 0;
	_record.handoff_px4_boot_nonce = 0;
	_record.handoff_sender_session_id = 0;
	_record.handoff_sequence = 0;
	_record.handoff_heading_rad_ned = NAN;
	_record.handoff_latitude_deg = NAN;
	_record.handoff_longitude_deg = NAN;
	_record.handoff_local_x_m = NAN;
	_record.handoff_local_y_m = NAN;

	_record.origin = Origin{};

	// The reprojection describes the captures, so it goes with them.
	_record.origin_refresh_count = 0;
	_record.refreshed_valid = false;
	_record.refreshed_origin = Origin{};
	_record.pre_arm_refreshed_local_x_m = NAN;
	_record.pre_arm_refreshed_local_y_m = NAN;
	_record.handoff_refreshed_local_x_m = NAN;
	_record.handoff_refreshed_local_y_m = NAN;
}

void LandingSession::closeSession(const Reason reason)
{
	clearCaptures();

	// `_boot_nonce` survives: it identifies the boot, not the session. `_armed_session_id` also
	// survives, so a later session carries a distinct identity and can never be confused with
	// this one.
	_armed = false;
	_chain_entered = false;
	_state = State::Idle;
	_record.state = static_cast<uint8_t>(State::Idle);
	_record.valid = false;
	_record.reason = reason;
}

void LandingSession::invalidate(const Reason reason)
{
	if (_state == State::Invalid) {
		// Terminal until the next Arm transition — not until the next disarm: the record stays
		// Invalid across a disarm, so a reboot or abort detected before the vehicle was disarmed
		// remains visible. The first cause is the one that is reported, so a later symptom cannot
		// overwrite the reason an operator needs to see.
		return;
	}

	_state = State::Invalid;
	_chain_entered = false;
	_record.state = static_cast<uint8_t>(State::Invalid);
	_record.valid = false;
	_record.reason = reason;

	// Every `*_valid` flag on the record means "usable", so an invalidated record must stop
	// claiming usable captures. A consumer that gates a capture on its own flag alone is then
	// still gated by the invalidation. The captured values, timestamps and origin are retained:
	// they are the diagnostic trace of what was frozen before the record was closed, and reading
	// them is only meaningful alongside the invalidation reason.
	_record.pre_arm_valid = false;
	_record.handoff_valid = false;
	_record.refreshed_valid = false;
}

void LandingSession::freezePreArm(const Sample &sample)
{
	_record.pre_arm_valid = true;
	_record.pre_arm_timestamp = sample.timestamp;
	_record.pre_arm_latitude_deg = sample.latitude_deg;
	_record.pre_arm_longitude_deg = sample.longitude_deg;
	_record.pre_arm_local_x_m = sample.local_x_m;
	_record.pre_arm_local_y_m = sample.local_y_m;
	_record.origin = sample.origin;
}

void LandingSession::update(const uint64_t now, const bool armed, const bool chain_ok, const bool manual_abort,
			    const uint64_t px4_boot_nonce, const Sample &sample)
{
	// Remember this cycle's estimate before anything consumes it. The accepted Phase 3 handoff is
	// observed one cycle after the cycle that accepted it, so `latchHandoff` has to be able to
	// resolve the acceptance back to the estimate of that earlier cycle.
	_previous_cycle_timestamp = _cycle_timestamp;
	_previous_cycle_sample = _cycle_sample;
	_cycle_timestamp = now;
	_cycle_sample = sample;

	updateBootIdentity(px4_boot_nonce);

	const bool arm_edge = armed && !_armed;
	_armed = armed;

	if (!armed) {
		if (_state != State::Idle && _state != State::Invalid) {
			closeSession(REASON_DISARMED);
		}

		// An invalidated record stays invalid while disarmed: a reboot detected before the next
		// arm must remain visible rather than being relabelled as an ordinary disarm.

		// Track the newest usable estimate so the Arm transition can freeze an actual pre-Arm
		// position. An unusable cycle keeps the previous candidate rather than replacing it, and
		// freshness is re-checked when the candidate is actually frozen.
		Reason reason = REASON_NONE;

		if (sampleUsable(now, sample, reason)) {
			_latest = sample;
			_has_latest = true;
		}

		return;
	}

	if (arm_edge) {
		// A new armed session always starts from a clean record. `Invalid` is terminal for the
		// armed session it invalidated, not for the vehicle: rearming begins a fresh session.
		const bool previous_session = (_armed_session_id != 0);
		_armed_session_id++;
		_arm_timestamp = now;

		// The capture must be an estimate that was observed *while disarmed*, and `_latest` is the
		// only source that is one by construction: it is written solely on the disarmed path below,
		// so it can never hold a sample the vehicle produced after Arm. The estimate presented on
		// the Arm cycle itself is deliberately not a candidate — the arm command and the estimator
		// publish interleave, so nothing here can show that sample predates the arming edge, and a
		// position sampled after Arm is exactly what this record exists to exclude. A session that
		// never observed a usable disarmed estimate is refused rather than captured from that cycle.
		//
		// Chosen before clearing, so an estimate from an earlier armed session cannot leak in.
		Reason reason_candidate = REASON_NONE;
		const bool candidate_ok = _has_latest && sampleUsable(now, _latest, reason_candidate);
		const bool had_candidate = _has_latest;
		const Sample candidate = _latest;

		clearCaptures();

		_state = State::Armed;
		_record.state = static_cast<uint8_t>(State::Armed);
		_record.valid = false;
		// A second and later armed session means the previous session's record was closed and
		// must not be reused; the new one starts empty.
		_record.reason = previous_session ? REASON_REARM : REASON_NONE;
		_record.armed_session_id = _armed_session_id;
		_record.arm_timestamp = _arm_timestamp;

		if (candidate_ok) {
			freezePreArm(candidate);

		} else if (had_candidate) {
			// A disarmed estimate was observed, but by the time the vehicle armed it was no longer
			// usable — too old to describe where the vehicle was when the session started.
			invalidate(reason_candidate);

		} else {
			// No estimate was ever observed while disarmed: there is no pre-Arm position to record,
			// and the Arm cycle's own sample is not a substitute for one.
			invalidate(REASON_PRE_ARM_CAPTURE_MISSING);
		}

		if (_state == State::Invalid) {
			return;
		}

		if (!_record.origin.valid) {
			invalidate(REASON_ORIGIN_MISMATCH);
			return;
		}
	}

	if (_state == State::Invalid) {
		// Terminal for this armed session. The first cause is the one reported, so a later symptom
		// cannot overwrite the reason an operator needs to see.
		return;
	}

	if (chain_ok) {
		_chain_entered = true;

	} else if (_chain_entered) {
		// Leaving AUTO_TAKEOFF/AUTO_MISSION is a manual or mode-driven abort of the approved
		// Phase 3-to-mission chain; the record must not be carried into whatever the operator
		// does next.
		invalidate(REASON_CHAIN_EXIT);
		return;
	}

	if (manual_abort && _chain_entered) {
		invalidate(REASON_MANUAL_ABORT);
		return;
	}

	if (_state == State::HandoffLatched) {
		updateOriginRefresh(sample, now);
	}
}

void LandingSession::updateOriginRefresh(const Sample &sample, const uint64_t now)
{
	Reason reason = REASON_NONE;

	if (!sampleUsable(now, sample, reason) || !sample.origin.valid) {
		return;
	}

	const Origin &last = _record.refreshed_valid ? _record.refreshed_origin : _record.origin;

	if (originEquals(sample.origin, last)) {
		return;
	}

	// The estimator local origin moved after both captures were taken. Both captures are locked
	// as WGS84; publish their coordinates in the new local frame without touching the captured
	// local points, and without deriving any target from them.
	_record.origin_refresh_count++;
	_record.refreshed_valid = true;
	_record.refreshed_origin = sample.origin;

	projectToLocal(sample.origin, _record.pre_arm_latitude_deg, _record.pre_arm_longitude_deg,
		       _record.pre_arm_refreshed_local_x_m, _record.pre_arm_refreshed_local_y_m);
	projectToLocal(sample.origin, _record.handoff_latitude_deg, _record.handoff_longitude_deg,
		       _record.handoff_refreshed_local_x_m, _record.handoff_refreshed_local_y_m);
}

void LandingSession::latchHandoff(const Handoff &handoff, const uint64_t now)
{
	if (!handoff.valid || _state == State::Invalid) {
		// An invalid claim is not evidence of a handoff, and an invalidated record is terminal
		// until the next Arm transition.
		return;
	}

	if (_record.handoff_valid) {
		// Write-once, and checked before the cycle binding below: an accepted handoff stays present
		// on `ground_alignment_status` and is re-presented on every later cycle, none of which is
		// the acceptance cycle. Letting those repeats reach the binding check would invalidate the
		// record it just accepted.
		return;
	}

	if (_state != State::Armed || !_record.pre_arm_valid) {
		// A handoff with no open armed session, or one that predates this session's capture,
		// belongs to a different session.
		invalidate(REASON_SESSION_MISMATCH);
		return;
	}

	if (_boot_nonce == 0) {
		invalidate(REASON_BOOT_IDENTITY_UNAVAILABLE);
		return;
	}

	if (handoff.px4_boot_nonce != _boot_nonce) {
		invalidate(REASON_BOOT_MISMATCH);
		return;
	}

	if (handoff.accepted_cycle < _arm_timestamp || handoff.accepted_cycle > now) {
		invalidate(REASON_SESSION_MISMATCH);
		return;
	}

	// The position belongs to the cycle that accepted the handoff, and to no other. The acceptance
	// is only observed on a later cycle, so the estimate of that later cycle has moved on from the
	// one the accepted yaw describes; pairing the two would record a position the vehicle was not
	// at when the handoff was accepted. An acceptance that cannot be resolved back to an observed
	// cycle is refused rather than paired with the estimate that happens to be at hand.
	if (handoff.accepted_cycle != _previous_cycle_timestamp) {
		invalidate(REASON_SESSION_MISMATCH);
		return;
	}

	const Sample &sample = _previous_cycle_sample;

	if (!std::isfinite(handoff.heading_rad_ned)) {
		invalidate(REASON_NON_FINITE);
		return;
	}

	Reason reason = REASON_NONE;

	if (!sampleUsable(now, sample, reason)) {
		invalidate(reason);
		return;
	}

	if (!originEquals(sample.origin, _record.origin)) {
		// The two captures were taken in different local frames, so their local coordinates are
		// not comparable. Refuse the pair rather than publish a mixed-frame record.
		invalidate(REASON_ORIGIN_MISMATCH);
		return;
	}

	_record.handoff_valid = true;
	_record.handoff_timestamp = handoff.accepted_cycle;
	_record.handoff_px4_boot_nonce = handoff.px4_boot_nonce;
	_record.handoff_sender_session_id = handoff.sender_session_id;
	_record.handoff_sequence = handoff.sequence;
	_record.handoff_heading_rad_ned = handoff.heading_rad_ned;
	_record.handoff_latitude_deg = sample.latitude_deg;
	_record.handoff_longitude_deg = sample.longitude_deg;
	_record.handoff_local_x_m = sample.local_x_m;
	_record.handoff_local_y_m = sample.local_y_m;

	_state = State::HandoffLatched;
	_record.state = static_cast<uint8_t>(State::HandoffLatched);
	_record.valid = true;
	_record.reason = REASON_NONE;
}

} // namespace runwaytakeoff
