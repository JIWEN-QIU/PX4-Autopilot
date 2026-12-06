#pragma once
#include <mavlink.h>
#include <mavlink/mavlink_stream.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/phase5_session_record.h>
#include <uORB/topics/vehicle_status.h>

// Outbound observation only: no geometry derivation, controller input or setpoint.
class MavlinkStreamPhase5OperatorOrigin : public MavlinkStream {
public:
    static MavlinkStream *new_instance(Mavlink *m) { return new MavlinkStreamPhase5OperatorOrigin(m); }
    static constexpr const char *get_name_static() { return "PHASE5_OPERATOR_ORIGIN"; }
    static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_PHASE5_OPERATOR_ORIGIN; }
    const char *get_name() const override { return get_name_static(); }
    uint16_t get_id() override { return get_id_static(); }
    unsigned get_size() override { return _record_sub.advertised() ? MAVLINK_MSG_ID_PHASE5_OPERATOR_ORIGIN_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES : 0; }
private:
    explicit MavlinkStreamPhase5OperatorOrigin(Mavlink *m) : MavlinkStream(m) {}
    uORB::Subscription _record_sub{ORB_ID(phase5_session_record)};
    uORB::Subscription _vehicle_sub{ORB_ID(vehicle_status)};
    bool send() override {
        phase5_session_record_s record{};
        if (_mavlink->get_free_tx_buf() < get_size() || !_record_sub.update(&record)) { return false; }
        vehicle_status_s vehicle{};
        const bool have_vehicle = _vehicle_sub.copy(&vehicle);
        mavlink_phase5_operator_origin_t message{};
        message.vehicle_status_timestamp = have_vehicle ? vehicle.timestamp : 0;
        message.vehicle_status_valid = have_vehicle && vehicle.timestamp != 0 && vehicle.timestamp <= record.timestamp
            && record.timestamp - vehicle.timestamp <= 500000;
        message.vehicle_armed = have_vehicle && vehicle.arming_state == vehicle_status_s::ARMING_STATE_ARMED;

        message.timestamp = record.timestamp;
        message.px4_boot_nonce = record.px4_boot_nonce;
        message.armed_session_id = record.armed_session_id;
        message.origin_timestamp = record.origin_timestamp;
        message.refreshed_origin_timestamp = record.refreshed_origin_timestamp;
        message.origin_latitude_deg = record.origin_latitude_deg;
        message.origin_longitude_deg = record.origin_longitude_deg;
        message.refreshed_origin_latitude_deg = record.refreshed_origin_latitude_deg;
        message.refreshed_origin_longitude_deg = record.refreshed_origin_longitude_deg;
        message.origin_xy_reset_counter = record.origin_xy_reset_counter;
        message.refreshed_xy_reset_counter = record.refreshed_xy_reset_counter;
        message.origin_refresh_count = record.origin_refresh_count;
        message.protocol_version = 1;
        message.origin_valid = record.origin_valid;
        message.refreshed_valid = record.refreshed_valid;
        mavlink_msg_phase5_operator_origin_send_struct(_mavlink->get_channel(), &message);
        return true;
    }
};
