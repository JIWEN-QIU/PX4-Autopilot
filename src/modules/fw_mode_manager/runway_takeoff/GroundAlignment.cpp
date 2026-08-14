/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
#include "GroundAlignment.h"

#include <mathlib/mathlib.h>
#include <matrix/math.hpp>
#include <fcntl.h>
#include <unistd.h>

namespace runwaytakeoff
{

void GroundAlignment::reset()
{
	_state = State::Disabled;
	_sender_session_id = 0;
	_sequence = 0;
	_target_heading_rad_ned = NAN;
	_accepted_at = 0;
	_request_expires_at = 0;
	_stable_since = 0;
	_abort_reason = ground_alignment_status_s::REASON_NONE;
	_completed_handoff = CompletedHandoff{};
}

void GroundAlignment::latchCompletedHandoff(const hrt_abstime now, const float vehicle_heading_rad_ned)
{
	// Capture the PX4-estimated heading at the one-way boundary, never the
	// bridge target that is intentionally cleared at handoff.
	if (!_completed_handoff.valid && PX4_ISFINITE(vehicle_heading_rad_ned)) {
		_completed_handoff.valid = true;
		_completed_handoff.timestamp = now;
		_completed_handoff.px4_boot_nonce = _boot_nonce;
		_completed_handoff.accepted_sender_session_id = _sender_session_id;
		_completed_handoff.accepted_sequence = _sequence;
		_completed_handoff.vehicle_heading_rad_ned = vehicle_heading_rad_ned;
	}
}

void GroundAlignment::abort(const uint8_t reason)
{
	_target_heading_rad_ned = NAN;
	_accepted_at = 0;
	_request_expires_at = 0;
	_stable_since = 0;
	_abort_reason = reason;
	_state = State::Aborted;
}

void GroundAlignment::expireRequest()
{
	// An expired bridge request must immediately relinquish Phase 3 control,
	// but expiry is recoverable: keep the sender session and replay watermark
	// so only a newer request from the same bridge session can reactivate.
	_target_heading_rad_ned = NAN;
	_accepted_at = 0;
	_request_expires_at = 0;
	_stable_since = 0;
	_abort_reason = ground_alignment_status_s::REASON_REQUEST_EXPIRED;
	_state = State::Wait;
}

bool GroundAlignment::generateBootNonce()
{
	uint64_t nonce = 0;
	// px4_open() is the PX4 virtual CDev interface on POSIX SITL.  It cannot
	// open host files such as /dev/urandom, so use the platform libc call for
	// this OS-provided entropy source.
	const int fd = ::open("/dev/urandom", O_RDONLY);

	if (fd < 0) {
		return false;
	}

	const ssize_t bytes_read = ::read(fd, &nonce, sizeof(nonce));
	::close(fd);

	if (bytes_read != sizeof(nonce) || nonce == 0) {
		return false;
	}

	_boot_nonce = nonce;
	return true;
}

bool GroundAlignment::acceptRequest(const ground_alignment_request_s &request, const hrt_abstime now,
		float vehicle_heading_rad_ned)
{
	const bool timestamp_valid = request.timestamp <= now && request.vehicle_heading_timestamp <= now;
	const bool fresh = timestamp_valid && now - request.timestamp <= request.relative_ttl_us;
	const bool heading_fresh = timestamp_valid && now - request.vehicle_heading_timestamp <= kMaxHeadingAgeUs;
	const bool semantic_valid = request.protocol_version == ground_alignment_request_s::PROTOCOL_VERSION
				    && request.semantic_reference == ground_alignment_request_s::SEMANTIC_REFERENCE_PX4_NED_GROUND_HEADING
				    && request.sign_declaration == ground_alignment_request_s::SIGN_DECLARATION_CALIBRATED;
	const bool risk_valid = request.lateral_edge_risk <= ground_alignment_request_s::LATERAL_EDGE_RISK_UNKNOWN;
	const bool request_valid = request.px4_boot_nonce == _boot_nonce && request.sender_session_id != 0
			   && request.sequence != 0 && request.relative_ttl_us >= kMinTtlUs
				   && request.relative_ttl_us <= kMaxTtlUs && fresh && heading_fresh && semantic_valid
			   && risk_valid
			   && request.requested_authorization
			   && (request.lateral_edge_risk != ground_alignment_request_s::LATERAL_EDGE_RISK_HIGH
			       || request.edge_recovery_authorized)
				   && PX4_ISFINITE(request.target_ground_heading_rad_ned)
				   && request.target_ground_heading_rad_ned > -M_PI_F && request.target_ground_heading_rad_ned <= M_PI_F
				   && PX4_ISFINITE(vehicle_heading_rad_ned);

	if (!request_valid) {
		return false;
	}

	if (_sender_session_id == 0) {
		_sender_session_id = request.sender_session_id;

	} else if (request.sender_session_id != _sender_session_id) {
		return false;
	}

	if (request.sequence <= _sequence) {
		return false;
	}

	_sequence = request.sequence;
	_target_heading_rad_ned = request.target_ground_heading_rad_ned;
	_accepted_at = now;
	_request_expires_at = now + request.relative_ttl_us;
	return true;
}

void GroundAlignment::publishStatus(const hrt_abstime now, const float vehicle_heading_rad_ned,
		uint8_t acknowledgment, uint8_t reason)
{
	ground_alignment_status_s status{};
	status.timestamp = now;
	status.px4_boot_nonce = _boot_nonce;
	status.accepted_sender_session_id = _sender_session_id;
	status.accepted_sequence = _sequence;
	status.vehicle_heading_timestamp = now;
	status.vehicle_heading_rad_ned = vehicle_heading_rad_ned;
	status.protocol_version = ground_alignment_status_s::PROTOCOL_VERSION;
	status.acknowledgment = acknowledgment;
	status.state = _state == State::Disabled ? ground_alignment_status_s::STATE_DISABLED :
		       _state == State::Wait ? ground_alignment_status_s::STATE_WAIT :
		       _state == State::Active ? ground_alignment_status_s::STATE_ACTIVE :
		       _state == State::Aborted ? ground_alignment_status_s::STATE_ABORTED :
		       ground_alignment_status_s::STATE_THROTTLE_RAMP;
	status.reason = reason;
	status.handoff_eligible = handoffReady();
	_status_pub.publish(status);
}

void GroundAlignment::update(const hrt_abstime now, const bool local_gate, const bool on_ground, const bool armed,
		bool healthy, float ground_speed, const float vehicle_heading_rad_ned, const float max_ground_speed,
		const float alignment_tolerance_rad, const hrt_abstime stable_time_us)
{
	// Generate a fresh, PX4-owned nonce once per boot. If platform entropy is
	// unavailable, fail closed rather than accepting a replayable session.
	if (_boot_nonce == 0 && !generateBootNonce()) {
		abort(ground_alignment_status_s::REASON_REQUEST_INVALID);
		publishStatus(now, vehicle_heading_rad_ned, ground_alignment_status_s::ACK_REJECTED, _abort_reason);
		return;
	}

	if (_state == State::ThrottleRamp) {
		// This is a one-way ownership handoff. Native runway takeoff owns the
		// remainder of this takeoff cycle, so later Phase 3 gate, ground,
		// speed, or health observations must not return control to the
		// pre-handoff neutral-throttle branch. Drain, but never accept, later
		// bridge requests.
		ground_alignment_request_s request{};
		const bool request_received = _request_sub.update(&request);
		publishStatus(now, vehicle_heading_rad_ned, request_received ? ground_alignment_status_s::ACK_REJECTED :
			      ground_alignment_status_s::ACK_NONE, ground_alignment_status_s::REASON_HANDOFF_COMPLETE);
		return;
	}

	if (!local_gate) {
		// An explicit local-gate cycle is the only way to replace a registered
		// bridge session. Drain any queued request, clear target and replay state,
		// and remain neutral in Disabled until PX4 sees a fresh post-cycle request.
		ground_alignment_request_s discarded_request{};
		_request_sub.update(&discarded_request);
		reset();
		_abort_reason = ground_alignment_status_s::REASON_GATE_DISABLED;
		publishStatus(now, vehicle_heading_rad_ned, ground_alignment_status_s::ACK_REJECTED, _abort_reason);
		return;
	}

	if (!armed) {
		// Commander may select auto-takeoff before arming. Hold a neutral, PX4
		// owned wait state until the vehicle is armed; do not turn that ordinary
		// command ordering into a terminal abort and do not retain a pre-arm
		// request for later actuation.
		ground_alignment_request_s discarded_request{};
		_request_sub.update(&discarded_request);

		if (_state != State::Aborted) {
			_state = State::Wait;
			_target_heading_rad_ned = NAN;
			_accepted_at = 0;
			_request_expires_at = 0;
			_stable_since = 0;
		}

		publishStatus(now, vehicle_heading_rad_ned, ground_alignment_status_s::ACK_NONE,
			      _state == State::Aborted ? _abort_reason : ground_alignment_status_s::REASON_NONE);
		return;
	}

	const bool alignment_config_valid = PX4_ISFINITE(max_ground_speed) && max_ground_speed >= 0.f
					    && max_ground_speed <= 10.f
					    && PX4_ISFINITE(alignment_tolerance_rad) && alignment_tolerance_rad > 0.f
					    && alignment_tolerance_rad <= math::radians(30.f) && stable_time_us > 0;

	if (!alignment_config_valid || !on_ground || !healthy || !PX4_ISFINITE(ground_speed) || ground_speed > max_ground_speed) {
		const uint8_t reason = !alignment_config_valid ? ground_alignment_status_s::REASON_REQUEST_INVALID :
				       !on_ground ? ground_alignment_status_s::REASON_NOT_ON_GROUND :
				       !healthy ? ground_alignment_status_s::REASON_HEALTH_LOST :
				       ground_alignment_status_s::REASON_GROUND_SPEED_LIMIT;
		abort(reason);
		publishStatus(now, vehicle_heading_rad_ned, ground_alignment_status_s::ACK_REJECTED, _abort_reason);
		return;
	}

	if (_state == State::Aborted) {
		publishStatus(now, vehicle_heading_rad_ned, ground_alignment_status_s::ACK_NONE, _abort_reason);
		return;
	}

	if (_state == State::Active && now > _request_expires_at) {
		expireRequest();
		publishStatus(now, vehicle_heading_rad_ned, ground_alignment_status_s::ACK_NONE,
			      ground_alignment_status_s::REASON_REQUEST_EXPIRED);
	}

	ground_alignment_request_s request{};
	bool request_accepted = false;

	if (_request_sub.update(&request)) {
		request_accepted = acceptRequest(request, now, vehicle_heading_rad_ned);

		if (!request_accepted) {
			abort(ground_alignment_status_s::REASON_REQUEST_INVALID);
			publishStatus(now, vehicle_heading_rad_ned, ground_alignment_status_s::ACK_REJECTED, _abort_reason);
			return;
		}
	}

	if (_state == State::Disabled) {
		_state = State::Wait;
	}

	if (request_accepted) {
		_state = State::Active;
	}

	if (_state == State::Active) {
		if (fabsf(matrix::wrap_pi(_target_heading_rad_ned - vehicle_heading_rad_ned)) <= alignment_tolerance_rad) {
			if (_stable_since == 0) {
				_stable_since = now;
			}

			if (now - _stable_since >= stable_time_us) {
				latchCompletedHandoff(now, vehicle_heading_rad_ned);
				_target_heading_rad_ned = NAN;
				_state = State::ThrottleRamp;
				_abort_reason = ground_alignment_status_s::REASON_HANDOFF_COMPLETE;
			}

		} else {
			_stable_since = 0;
		}
	}

	publishStatus(now, vehicle_heading_rad_ned, request_accepted ? ground_alignment_status_s::ACK_ACCEPTED :
		      ground_alignment_status_s::ACK_NONE, _state == State::ThrottleRamp ? _abort_reason :
		      ground_alignment_status_s::REASON_NONE);
}

} // namespace runwaytakeoff
