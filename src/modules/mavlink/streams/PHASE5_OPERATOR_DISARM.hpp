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
#include <uORB/topics/phase5_disarm_decision.h>

#include <cstring>

// Commander's Phase 5 landing auto-disarm decision, operator-ward.
//
// The rollout topic carries the *request* -- `disarm_ready` and `defer_disarm` -- and this carries
// what Commander did with it: the hold it applied, the release it bound that hold to, the approval
// it re-validated for itself, and, separately again, whether the vehicle actually disarmed and on
// what reason. Keeping the three apart is the point of the message. A consumer that read the
// approval as the act, or the hold as an approval, would report an intention as an event, and the
// case that matters most is the one where the vehicle is still armed while the rollout believes it
// asked to stop.
//
// A pure transport: every field is copied from the topic Commander publishes. Nothing is derived
// here, so there is no second implementation of the acceptance rule for a reader to disagree with.
class MavlinkStreamPhase5OperatorDisarm : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamPhase5OperatorDisarm(mavlink); }

	static constexpr const char *get_name_static() { return "PHASE5_OPERATOR_DISARM"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_PHASE5_OPERATOR_DISARM; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return _decision_sub.advertised()
		       ? MAVLINK_MSG_ID_PHASE5_OPERATOR_DISARM_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES : 0;
	}

private:
	explicit MavlinkStreamPhase5OperatorDisarm(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _decision_sub{ORB_ID(phase5_disarm_decision)};

	bool send() override
	{
		phase5_disarm_decision_s decision{};

		if ((_mavlink->get_free_tx_buf() >= get_size()) && _decision_sub.update(&decision)) {
			mavlink_phase5_operator_disarm_t message{};
			message.timestamp = decision.timestamp;
			message.px4_boot_nonce = decision.px4_boot_nonce;
			message.armed_session_id = decision.armed_session_id;
			message.transaction_id = decision.transaction_id;
			message.armed_generation = decision.armed_generation;
			message.accepted_us = decision.accepted_us;
			message.disarm_timestamp = decision.disarm_timestamp;
			message.transaction_attempt = decision.transaction_attempt;
			message.protocol_version = decision.protocol_version;
			message.state = decision.state;
			memcpy(message.state_token, decision.state_token, sizeof(message.state_token));
			message.clear_reason = decision.clear_reason;
			memcpy(message.clear_reason_token, decision.clear_reason_token, sizeof(message.clear_reason_token));
			message.accepted = decision.accepted ? 1 : 0;
			message.suppress_landing_disarm = decision.suppress_landing_disarm ? 1 : 0;
			message.disarm_authorized = decision.disarm_authorized ? 1 : 0;
			message.alarm = decision.alarm ? 1 : 0;
			message.approval_bound = decision.approval_bound ? 1 : 0;
			message.stop_evidence_valid = decision.stop_evidence_valid ? 1 : 0;
			message.transaction_refused = decision.transaction_refused ? 1 : 0;
			message.disarm_executed = decision.disarm_executed ? 1 : 0;
			message.disarm_reason = decision.disarm_reason;
			memcpy(message.disarm_reason_token, decision.disarm_reason_token,
			       sizeof(message.disarm_reason_token));
			message.disarm_transition = decision.disarm_transition;
			mavlink_msg_phase5_operator_disarm_send_struct(_mavlink->get_channel(), &message);
			return true;
		}

		return false;
	}
};
