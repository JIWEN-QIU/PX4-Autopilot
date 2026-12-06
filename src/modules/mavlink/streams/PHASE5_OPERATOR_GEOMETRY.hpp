/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 ****************************************************************************/

#pragma once

#include <mavlink.h>
#include <mavlink/mavlink_stream.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/phase5_landing_fault.h>
#include <uORB/topics/phase5_landing_target.h>

#include <cstring>

// Phase 5 landing geometry, operator-ward.
//
// A projection and nothing else: every field is copied from the geometry topic PX4 already
// publishes, or from the landing-fault topic that carries the phase, and neither is interpreted
// here. In particular the uploaded and effective targets are copied through unchanged and in full
// precision rather than being reduced to a displacement, because a displacement is only meaningful
// once both absolutes are known to be this flight's, and the identity that establishes that
// travels in the same message.
//
// The fault topic is held rather than read per cycle: it is published when it has something to say,
// so a stream triggered off it alone would stop reporting the geometry between faults, and a stream
// that re-read it per cycle would drop the phase back to its neutral value on every cycle the
// supervisor was quiet. `_fault_valid` distinguishes "the supervisor has never spoken" from
// "the supervisor last said phase none".
class MavlinkStreamPhase5OperatorGeometry : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamPhase5OperatorGeometry(mavlink); }

	static constexpr const char *get_name_static() { return "PHASE5_OPERATOR_GEOMETRY"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_PHASE5_OPERATOR_GEOMETRY; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return (_target_sub.advertised() || _fault_sub.advertised())
		       ? MAVLINK_MSG_ID_PHASE5_OPERATOR_GEOMETRY_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES : 0;
	}

private:
	explicit MavlinkStreamPhase5OperatorGeometry(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _target_sub{ORB_ID(phase5_landing_target)};
	uORB::Subscription _fault_sub{ORB_ID(phase5_landing_fault)};

	phase5_landing_fault_s _fault{};
	bool _fault_valid{false};

	bool send() override
	{
		if (_mavlink->get_free_tx_buf() < get_size()) {
			return false;
		}

		if (_fault_sub.update(&_fault)) {
			_fault_valid = true;
		}

		phase5_landing_target_s target{};

		if (!_target_sub.update(&target)) {
			return false;
		}

		mavlink_phase5_operator_geometry_t message{};
		message.timestamp = target.timestamp;
		message.px4_boot_nonce = target.px4_boot_nonce;
		message.armed_session_id = target.armed_session_id;
		message.handoff_timestamp = target.handoff_timestamp;
		message.mission_id = target.mission_id;
		message.origin_refresh_count = target.origin_refresh_count;
		message.loiter_index = target.loiter_index;
		message.land_index = target.land_index;
		message.protocol_version = target.protocol_version;
		message.pattern_present = target.pattern_present ? 1 : 0;
		message.valid = target.valid ? 1 : 0;
		message.locked = target.locked ? 1 : 0;
		message.reason = target.reason;
		memcpy(message.reason_token, target.reason_token, sizeof(message.reason_token));
		message.local_frame = target.local_frame;
		message.loiter_moved = target.loiter_moved ? 1 : 0;
		message.land_moved = target.land_moved ? 1 : 0;

		// The fault supervisor's view, at its neutral values until it has published once. The phase
		// is the landing phase the supervisor is in; it is not derived here, because deriving it
		// would put the landing progression in a transport no host test can run.
		if (_fault_valid) {
			message.fault = _fault.fault ? 1 : 0;
			message.fault_reason = _fault.reason;
			message.fault_severity = _fault.severity;
			message.landing_phase = _fault.phase;
			memcpy(message.landing_phase_token, _fault.phase_token, sizeof(message.landing_phase_token));
			message.operator_required = _fault.operator_required ? 1 : 0;
		}

		message.approach_bearing_deg = target.approach_bearing_deg;
		message.course_error_deg = target.course_error_deg;
		message.runway_heading_error_deg = target.runway_heading_error_deg;
		message.approach_length_m = target.approach_length_m;
		message.approach_height_m = target.approach_height_m;
		message.glideslope_ratio = target.glideslope_ratio;
		message.rollout_available_m = target.rollout_available_m;

		message.uploaded_loiter_latitude_deg = target.uploaded_loiter_latitude_deg;
		message.uploaded_loiter_longitude_deg = target.uploaded_loiter_longitude_deg;
		message.uploaded_land_latitude_deg = target.uploaded_land_latitude_deg;
		message.uploaded_land_longitude_deg = target.uploaded_land_longitude_deg;
		message.effective_loiter_latitude_deg = target.effective_loiter_latitude_deg;
		message.effective_loiter_longitude_deg = target.effective_loiter_longitude_deg;
		message.effective_tangent_latitude_deg = target.effective_tangent_latitude_deg;
		message.effective_tangent_longitude_deg = target.effective_tangent_longitude_deg;
		message.effective_land_latitude_deg = target.effective_land_latitude_deg;
		message.effective_land_longitude_deg = target.effective_land_longitude_deg;

		mavlink_msg_phase5_operator_geometry_send_struct(_mavlink->get_channel(), &message);
		return true;
	}
};
