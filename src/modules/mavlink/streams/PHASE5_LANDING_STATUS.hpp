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
#include <uORB/topics/phase5_landing_evidence_status.h>

// Phase 5 landing handshake, bridge-ward.
//
// Deliberately a transport and nothing else. Every field below is copied from the topic the mode
// manager publishes, including the heading: the mode manager is where the eligibility rule and the
// admission decision live, and both are executed on the host by the Phase 5 suites. A stream that
// computed the landing eligibility itself -- by latching "has this flight been airborne" here --
// would put a safety decision in a file no host test can run and no operator can read.
//
// The topic is published every cycle in every mode, so `update()` gives one send per publication
// and the bridge sees a continuously refreshed handshake rather than a one-shot one. While the
// topic has no publisher there is nothing to send, and `get_size()` reports zero so the stream does
// not reserve bandwidth for a message that cannot be formed.
class MavlinkStreamPhase5LandingStatus : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamPhase5LandingStatus(mavlink); }

	static constexpr const char *get_name_static() { return "PHASE5_LANDING_STATUS"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_PHASE5_LANDING_STATUS; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return _status_sub.advertised() ? MAVLINK_MSG_ID_PHASE5_LANDING_STATUS_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES : 0;
	}

private:
	explicit MavlinkStreamPhase5LandingStatus(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _status_sub{ORB_ID(phase5_landing_evidence_status)};

	bool send() override
	{
		phase5_landing_evidence_status_s status{};

		if ((_mavlink->get_free_tx_buf() >= get_size()) && _status_sub.update(&status)) {
			mavlink_phase5_landing_status_t message{};
			message.timestamp = status.timestamp;
			message.px4_boot_nonce = status.px4_boot_nonce;
			message.armed_session_id = status.armed_session_id;
			message.vehicle_heading_timestamp = status.vehicle_heading_timestamp;
			message.vehicle_heading_rad_ned = status.vehicle_heading_rad_ned;
			message.protocol_version = status.protocol_version;
			message.state = status.state;
			message.landing_eligible = status.landing_eligible ? 1 : 0;
			mavlink_msg_phase5_landing_status_send_struct(_mavlink->get_channel(), &message);
			return true;
		}

		return false;
	}
};
