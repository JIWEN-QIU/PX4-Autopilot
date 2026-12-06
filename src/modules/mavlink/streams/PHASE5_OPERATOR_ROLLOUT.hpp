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
#include <uORB/topics/phase5_rollout_status.h>

#include <cstring>

// Phase 5 rollout arbitration, operator-ward.
//
// One message per arbitration cycle, copied field for field from the status topic the mode manager
// publishes. Nothing is recomputed and nothing is summarised: the owner the arbiter chose, the
// reason it chose it, the evidence ages it judged, and the stop criterion it applied all travel
// separately, so an operator reading the live stream sees the same distinctions a log reader sees
// afterwards.
//
// The topic carries `disarm_ready` and `defer_disarm`, and they are the *request*. What Commander
// decided and what the vehicle actually disarmed on are a separate claim and are carried by
// PHASE5_OPERATOR_DISARM; a consumer that reads this message's approval as a disarm would be
// reporting an intention as an event.
//
// The topic is published every cycle in every mode, so `update()` gives one send per publication.
// While it has no publisher there is nothing to send, and `get_size()` reports zero so the stream
// does not reserve bandwidth for a message that cannot be formed.
class MavlinkStreamPhase5OperatorRollout : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamPhase5OperatorRollout(mavlink); }

	static constexpr const char *get_name_static() { return "PHASE5_OPERATOR_ROLLOUT"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_PHASE5_OPERATOR_ROLLOUT; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return _status_sub.advertised()
		       ? MAVLINK_MSG_ID_PHASE5_OPERATOR_ROLLOUT_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES : 0;
	}

private:
	explicit MavlinkStreamPhase5OperatorRollout(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _status_sub{ORB_ID(phase5_rollout_status)};

	bool send() override
	{
		phase5_rollout_status_s status{};

		if ((_mavlink->get_free_tx_buf() >= get_size()) && _status_sub.update(&status)) {
			mavlink_phase5_operator_rollout_t message{};
			message.timestamp = status.timestamp;
			message.px4_boot_nonce = status.px4_boot_nonce;
			message.armed_session_id = status.armed_session_id;
			message.stop_dwell_elapsed_us = status.stop_dwell_elapsed_us;
			message.stop_dwell_bound_us = status.stop_dwell_bound_us;
			message.speed_sample_us = status.speed_sample_us;
			message.speed_age_us = status.speed_age_us;
			message.vision_sample_us = status.vision_sample_us;
			message.vision_sample_age_us = status.vision_sample_age_us;
			message.landed_transition_us = status.landed_transition_us;
			message.disarm_transaction_id = status.disarm_transaction_id;
			message.disarm_armed_generation = status.disarm_armed_generation;
			message.ownership_token = status.ownership_token;
			message.wheel_consumer_process_id = status.wheel_consumer_process_id;
			message.wheel_consumer_registration_us = status.wheel_consumer_registration_us;
			message.cycle_sequence = status.cycle_sequence;
			message.landed_transitions = status.landed_transitions;
			message.reset_cycles = status.reset_cycles;
			message.neutral_frames_sent = status.neutral_frames_sent;
			message.wheel_consumer_instance = status.wheel_consumer_instance;
			message.wheel_consumer_rebuild_sequence = status.wheel_consumer_rebuild_sequence;
			message.wheel_heading_rad_ned = status.wheel_heading_rad_ned;
			message.ground_speed_m_s = status.ground_speed_m_s;
			message.protocol_version = status.protocol_version;
			message.enabled = status.enabled ? 1 : 0;
			message.session_active = status.session_active ? 1 : 0;
			message.authoritative = status.authoritative ? 1 : 0;
			message.owner = status.owner;
			memcpy(message.owner_token, status.owner_token, sizeof(message.owner_token));
			message.reason = status.reason;
			memcpy(message.reason_token, status.reason_token, sizeof(message.reason_token));
			message.wheel_enabled = status.wheel_enabled ? 1 : 0;
			message.wheel_neutral = status.wheel_neutral ? 1 : 0;
			message.vision_authority = status.vision_authority ? 1 : 0;
			message.neutral_reset_issued = status.neutral_reset_issued ? 1 : 0;
			message.reset_pending = status.reset_pending ? 1 : 0;
			message.alarm = status.alarm ? 1 : 0;
			message.stop_evidence_alarm = status.stop_evidence_alarm ? 1 : 0;
			message.defer_disarm = status.defer_disarm ? 1 : 0;
			message.disarm_ready = status.disarm_ready ? 1 : 0;
			message.landed = status.landed ? 1 : 0;
			message.speed_valid = status.speed_valid ? 1 : 0;
			message.evidence_received = status.evidence_received ? 1 : 0;
			message.evidence_fresh = status.evidence_fresh ? 1 : 0;
			message.evidence_valid = status.evidence_valid ? 1 : 0;
			message.evidence_session_matches = status.evidence_session_matches ? 1 : 0;
			message.cleanup_suspended = status.cleanup_suspended ? 1 : 0;
			message.cleanup_fault = status.cleanup_fault ? 1 : 0;
			message.frame_purpose = status.frame_purpose;
			message.registry_refusal = status.registry_refusal;
			message.registry_obligation = status.registry_obligation;
			message.registry_fault = status.registry_fault ? 1 : 0;
			message.registry_residue_marked = status.registry_residue_marked ? 1 : 0;
			message.vision_quality = status.vision_quality;
			mavlink_msg_phase5_operator_rollout_send_struct(_mavlink->get_channel(), &message);
			return true;
		}

		return false;
	}
};
