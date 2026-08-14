/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
#pragma once

// Phase 3 PX4-owned ground-alignment state-machine boundary.

#include <drivers/drv_hrt.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/ground_alignment_request.h>
#include <uORB/topics/ground_alignment_status.h>

namespace runwaytakeoff
{

class GroundAlignment
{
public:
	enum class State : uint8_t { Disabled, Wait, Active, Aborted, ThrottleRamp };

	struct CompletedHandoff {
		bool valid{false};
		hrt_abstime timestamp{0};
		uint64_t px4_boot_nonce{0};
		uint64_t accepted_sender_session_id{0};
		uint64_t accepted_sequence{0};
		float vehicle_heading_rad_ned{NAN};
	};

	void update(hrt_abstime now, bool local_gate, bool on_ground, bool armed, bool healthy, float ground_speed,
		    float vehicle_heading_rad_ned, float max_ground_speed, float alignment_tolerance_rad,
		    hrt_abstime stable_time_us);
	void reset();

	State state() const { return _state; }
	bool active() const { return _state == State::Active; }
	bool handoffReady() const { return _state == State::ThrottleRamp; }
	float targetHeading() const { return _target_heading_rad_ned; }
	const CompletedHandoff &completedHandoff() const { return _completed_handoff; }

private:
	static constexpr uint32_t kMinTtlUs = 10'000;
	static constexpr uint32_t kMaxTtlUs = 2'000'000;
	static constexpr uint32_t kMaxHeadingAgeUs = 500'000;
	bool acceptRequest(const ground_alignment_request_s &request, hrt_abstime now,
			   float vehicle_heading_rad_ned);
	bool generateBootNonce();
	void publishStatus(hrt_abstime now, float vehicle_heading_rad_ned, uint8_t acknowledgment, uint8_t reason);
	void abort(uint8_t reason);
	void expireRequest();
	void latchCompletedHandoff(hrt_abstime now, float vehicle_heading_rad_ned);

	State _state{State::Disabled};
	hrt_abstime _boot_nonce{0};
	hrt_abstime _accepted_at{0};
	hrt_abstime _request_expires_at{0};
	hrt_abstime _stable_since{0};
	uint64_t _sender_session_id{0};
	uint64_t _sequence{0};
	float _target_heading_rad_ned{NAN};
	uint8_t _abort_reason{ground_alignment_status_s::REASON_NONE};
	CompletedHandoff _completed_handoff{};

	uORB::Subscription _request_sub{ORB_ID(ground_alignment_request)};
	uORB::Publication<ground_alignment_status_s> _status_pub{ORB_ID(ground_alignment_status)};
};

} // namespace runwaytakeoff
