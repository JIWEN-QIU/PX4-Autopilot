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
#include <uORB/topics/ground_alignment_status.h>

class MavlinkStreamGroundAlignmentStatus : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamGroundAlignmentStatus(mavlink); }

	static constexpr const char *get_name_static() { return "GROUND_ALIGNMENT_STATUS"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_GROUND_ALIGNMENT_STATUS; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return _status_sub.advertised() ? MAVLINK_MSG_ID_GROUND_ALIGNMENT_STATUS_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES : 0;
	}

private:
	explicit MavlinkStreamGroundAlignmentStatus(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _status_sub{ORB_ID(ground_alignment_status)};

	bool send() override
	{
		ground_alignment_status_s status{};

		if ((_mavlink->get_free_tx_buf() >= get_size()) && _status_sub.update(&status)) {
			mavlink_ground_alignment_status_t message{};
			message.timestamp = status.timestamp;
			message.px4_boot_nonce = status.px4_boot_nonce;
			message.accepted_sender_session_id = status.accepted_sender_session_id;
			message.accepted_sequence = status.accepted_sequence;
			message.vehicle_heading_timestamp = status.vehicle_heading_timestamp;
			message.vehicle_heading_rad_ned = status.vehicle_heading_rad_ned;
			message.protocol_version = status.protocol_version;
			message.acknowledgment = status.acknowledgment;
			message.state = status.state;
			message.reason = status.reason;
			message.handoff_eligible = status.handoff_eligible;
			mavlink_msg_ground_alignment_status_send_struct(_mavlink->get_channel(), &message);
			return true;
		}

		return false;
	}
};
