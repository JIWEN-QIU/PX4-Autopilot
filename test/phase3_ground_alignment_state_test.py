#!/usr/bin/env python3
"""Host checks for the Phase 3 PX4-owned ground-alignment boundary."""

from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
SOURCE = (ROOT / "src/modules/fw_mode_manager/runway_takeoff/GroundAlignment.cpp").read_text()
MANAGER = (ROOT / "src/modules/fw_mode_manager/FixedWingModeManager.cpp").read_text()
ATTITUDE = (ROOT / "src/modules/fw_att_control/FixedwingAttitudeControl.cpp").read_text()
MAVLINK_MAIN = (ROOT / "src/modules/mavlink/mavlink_main.cpp").read_text()
MAVLINK_RECEIVER = (ROOT / "src/modules/mavlink/mavlink_receiver.cpp").read_text()
STATUS = (ROOT / "msg/GroundAlignmentStatus.msg").read_text()
PARAMS = (ROOT / "src/modules/fw_mode_manager/fw_mode_manager_params.c").read_text()
PHASE3_AIRFRAME = (ROOT / "ROMFS/px4fmu_common/init.d-posix/airframes/22000_gazebo-classic_phase3_steerable_plane").read_text()


class GroundAlignmentStateTest(unittest.TestCase):
    def test_request_validation_is_px4_relative_and_replay_protected(self):
        for token in (
            "request.px4_boot_nonce == _boot_nonce",
            "now - request.timestamp <= request.relative_ttl_us",
            "now - request.vehicle_heading_timestamp <= kMaxHeadingAgeUs",
            "request.sequence <= _sequence",
            "request.sender_session_id != _sender_session_id",
            "LATERAL_EDGE_RISK_HIGH",
            "request.edge_recovery_authorized",
		    "risk_valid",
		    "LATERAL_EDGE_RISK_UNKNOWN",
            "request.requested_authorization",
            "PX4_ISFINITE(request.target_ground_heading_rad_ned)",
        ):
            self.assertIn(token, SOURCE)

    def test_boot_nonce_uses_platform_entropy_and_fails_closed_when_unavailable(self):
        nonce_start = SOURCE.index("bool GroundAlignment::generateBootNonce()")
        nonce_body = SOURCE[nonce_start:SOURCE.index("bool GroundAlignment::acceptRequest", nonce_start)]
        self.assertIn('::open("/dev/urandom", O_RDONLY)', nonce_body)
        self.assertIn("::read(fd, &nonce, sizeof(nonce))", nonce_body)
        self.assertIn("::close(fd);", nonce_body)
        self.assertNotIn('px4_open("/dev/urandom", O_RDONLY)', nonce_body)
        self.assertIn("bytes_read != sizeof(nonce) || nonce == 0", nonce_body)
        self.assertNotIn("_boot_nonce = now", SOURCE)

        boot_start = SOURCE.index("if (_boot_nonce == 0 && !generateBootNonce())")
        boot_body = SOURCE[boot_start:SOURCE.index("if (_state == State::ThrottleRamp)", boot_start)]
        self.assertIn("abort(ground_alignment_status_s::REASON_REQUEST_INVALID)", boot_body)
        self.assertIn("ACK_REJECTED", boot_body)

    def test_only_px4_can_handoff_to_native_ramp(self):
        self.assertIn("_state = State::ThrottleRamp", SOURCE)
        self.assertIn("_ground_alignment.update", MANAGER)
        self.assertLess(MANAGER.index("_ground_alignment.update"), MANAGER.index("_runway_takeoff.init"))
        self.assertNotIn("native_takeoff_allowed", MANAGER)
        self.assertIn("if (!_ground_alignment.handoffReady())", MANAGER)

    def test_gate_cycle_or_health_loss_keeps_takeoff_neutral(self):
        gate_start = SOURCE.index("if (!local_gate)")
        gate_block = SOURCE[gate_start:SOURCE.index("if (!armed)", gate_start)]
        self.assertIn("_request_sub.update(&discarded_request);", gate_block)
        self.assertIn("reset();", gate_block)
        self.assertIn("_abort_reason = ground_alignment_status_s::REASON_GATE_DISABLED;", gate_block)
        self.assertIn("_vehicle_status.pre_flight_checks_pass", MANAGER)
        self.assertIn("REASON_HEALTH_LOST", SOURCE)
        self.assertIn("alignment_throttle_valid", MANAGER)
        self.assertIn("alignment_throttle_raw >= 0.f && alignment_throttle_raw <= 0.2f", MANAGER)
        self.assertNotIn("return handoffReady() || _state == State::Disabled", SOURCE)

    def test_lifecycle_reset_and_prearm_takeoff_are_safe_and_recoverable(self):
        reset_start = MANAGER.index("FixedWingModeManager::reset_takeoff_state()")
        reset_body = MANAGER[reset_start:reset_start + 500]
        self.assertIn("_ground_alignment.reset();", reset_body)
        self.assertIn("if (!armed)", SOURCE)
        self.assertIn("_state = State::Wait;", SOURCE)
        self.assertIn("do not retain a pre-arm", SOURCE)

        for function in ("control_auto_takeoff(", "control_auto_takeoff_no_nav("):
            start = MANAGER.index(function)
            body = MANAGER[start:MANAGER.index("\nvoid\n", start)]
            self.assertIn("if (!_control_mode.flag_armed)", body)
            self.assertIn("reset_takeoff_state();", body)

    def test_gate_isolated_from_native_takeoff_and_stable_time_is_validated_before_conversion(self):
        for function in ("control_auto_takeoff(", "control_auto_takeoff_no_nav("):
            start = MANAGER.index(function)
            body = MANAGER[start:MANAGER.index("\nvoid\n", start)]
            gate = body.index("if (phase3_takeoff_cycle)")
            update = body.index("_ground_alignment.update")
            native_init = body.index("_runway_takeoff.init")
            self.assertLess(gate, update)
            self.assertLess(update, native_init)
            self.assertIn("_phase3_ground_alignment_configured", body)
            self.assertIn("PX4_ISFINITE(stable_time_s)", body[gate:update])
            self.assertIn("stable_time_s >= 0.01f", body[gate:update])
            self.assertIn("stable_time_s <= 10.f", body[gate:update])
            self.assertIn("stable_time_us", body[update: update + 400])

    def test_gate_cycle_and_runtime_safety_losses_are_safe(self):
        gate_start = SOURCE.index("if (!local_gate)")
        gate_block = SOURCE[gate_start:SOURCE.index("if (!armed)", gate_start)]
        self.assertIn("only way to replace a registered", gate_block)
        self.assertIn("clear target and replay state", gate_block)
        self.assertIn("reset();", gate_block)
        self.assertIn("REASON_GATE_DISABLED", gate_block)
        armed_start = SOURCE.index("if (!armed)")
        active_safety = SOURCE[SOURCE.index("if (!alignment_config_valid", armed_start):SOURCE.index("if (_state == State::Aborted)", armed_start)]
        self.assertIn("abort(reason);", active_safety)
        self.assertIn("REASON_HEALTH_LOST", active_safety)
        config_start = SOURCE.index("const bool alignment_config_valid")
        config_block = SOURCE[config_start:SOURCE.index("if (!alignment_config_valid", config_start)]
        self.assertIn("max_ground_speed <= 10.f", config_block)
        self.assertIn("math::radians(30.f)", config_block)

    def test_wait_or_abort_explicitly_neutralizes_the_wheel_without_manual_yaw(self):
        for function in ("control_auto_takeoff(", "control_auto_takeoff_no_nav("):
            start = MANAGER.index(function)
            body = MANAGER[start:MANAGER.index("\nvoid\n", start)]
            alignment = body[body.index("alignment_runway_control"):body.index("return;", body.index("alignment_runway_control"))]
            self.assertIn("wheel_steering_enabled = _ground_alignment.active()", alignment)
            self.assertIn("wheel_steering_neutral = !_ground_alignment.active()", alignment)
            self.assertIn("wheel_steering_nudging_rate = 0.f", alignment)
            self.assertIn("_ground_alignment.active() ?", alignment)
            self.assertIn(": NAN", alignment)
            self.assertNotIn("_manual_control_setpoint.yaw", alignment)

        neutral_start = ATTITUDE.index("if (runway_control_recent && runway_control.wheel_steering_neutral)")
        neutral_block = ATTITUDE[neutral_start:ATTITUDE.index("} else if (wheel_controller_enabled)", neutral_start)]
        self.assertIn("_wheel_ctrl.reset_integrator();", neutral_block)
        self.assertIn("_steering_wheel_yaw_setpoint = NAN;", neutral_block)

    def test_phase3_configuration_latches_before_runtime_gate_revoke(self):
        update_start = MANAGER.index("FixedWingModeManager::parameters_update()")
        update_body = MANAGER[update_start:MANAGER.index("\nvoid\n", update_start)]
        self.assertIn(
            "_phase3_ground_alignment_configured = _phase3_ground_alignment_configured || _param_g3_align_en.get();",
            update_body,
        )
        self.assertIn("bool _phase3_ground_alignment_configured{false};", (ROOT / "src/modules/fw_mode_manager/FixedWingModeManager.hpp").read_text())

    def test_handoff_is_irreversible_before_phase3_safety_checks(self):
        handoff_start = SOURCE.index("if (_state == State::ThrottleRamp)")
        gate_start = SOURCE.index("if (!local_gate)")
        safety_start = SOURCE.index("if (!alignment_config_valid")
        self.assertLess(handoff_start, gate_start)
        self.assertLess(handoff_start, safety_start)
        handoff_block = SOURCE[handoff_start:gate_start]
        self.assertIn("one-way ownership handoff", handoff_block)
        self.assertIn("never accept, later", handoff_block)
        self.assertNotIn("abort(", handoff_block)

    def test_alignment_throttle_is_bounded_and_only_the_isolated_airframe_enables_gate(self):
        self.assertIn("PARAM_DEFINE_INT32(G3_ALIGN_EN, 0)", PARAMS)
        self.assertIn("PARAM_DEFINE_FLOAT(G3_ALIGN_THR, 0.15f)", PARAMS)
        self.assertIn("@max 0.2", PARAMS)
        self.assertIn("param set-default G3_ALIGN_EN 1", PHASE3_AIRFRAME)

    def test_alignment_completion_thresholds_are_parameters_with_isolated_defaults(self):
        for token in ("P3A_TOL", "P3A_STB", "P3A_GSPD"):
            self.assertIn("PARAM_DEFINE_FLOAT(" + token, PARAMS)
            self.assertIn("param set-default " + token, PHASE3_AIRFRAME)
        self.assertIn("alignment_config_valid", SOURCE)
        self.assertIn("alignment_tolerance_rad", SOURCE)
        self.assertIn("stable_time_us", SOURCE)

    def test_receiver_rejects_requests_addressed_to_another_vehicle_before_uorb(self):
        receiver_block = MAVLINK_RECEIVER[MAVLINK_RECEIVER.index("handle_message_ground_alignment_request"):]
        target_check = receiver_block.index("request.target_system != mavlink_system.sysid")
        publish = receiver_block.index("_ground_alignment_request_pub.publish")
        self.assertLess(target_check, publish)
        self.assertIn("MAV_COMP_ID_ALL", receiver_block[:publish])

    def test_px4_rejects_unknown_lateral_risk_enums(self):
        validation_start = SOURCE.index("const bool risk_valid")
        validation_block = SOURCE[validation_start:SOURCE.index("if (!request_valid)", validation_start)]
        self.assertIn("LATERAL_EDGE_RISK_UNKNOWN", validation_block)
        self.assertIn("&& risk_valid", validation_block)

    def test_replay_and_abort_reasons_are_explicit(self):
        self.assertIn("request.sender_session_id != 0", SOURCE)
        self.assertIn("request.sequence != 0", SOURCE)
        self.assertIn("if (_state == State::ThrottleRamp)", SOURCE)
        self.assertIn("never accept, later", SOURCE)
        for reason in ("REASON_GATE_DISABLED", "REASON_HEALTH_LOST", "REASON_REQUEST_INVALID", "REASON_REQUEST_EXPIRED"):
            self.assertIn(reason, STATUS)

    def test_request_expiry_is_recoverable_but_keeps_session_and_replay_protection(self):
        expiry_start = SOURCE.index("if (_state == State::Active && now > _request_expires_at)")
        expiry_block = SOURCE[expiry_start:SOURCE.index("ground_alignment_request_s request{};", expiry_start)]
        self.assertIn("expireRequest();", expiry_block)
        self.assertIn("REASON_REQUEST_EXPIRED", expiry_block)
        self.assertIn("publishStatus", expiry_block)

        expire_start = SOURCE.index("void GroundAlignment::expireRequest()")
        expire_block = SOURCE[expire_start:SOURCE.index("bool GroundAlignment::acceptRequest", expire_start)]
        self.assertIn("_state = State::Wait;", expire_block)
        self.assertIn("_target_heading_rad_ned = NAN;", expire_block)
        self.assertNotIn("_sender_session_id = 0;", expire_block)
        self.assertNotIn("_sequence = 0;", expire_block)

        request_start = SOURCE.index("ground_alignment_request_s request{};", expiry_start)
        request_block = SOURCE[request_start:SOURCE.index("if (_state == State::Disabled)", request_start)]
        self.assertIn("acceptRequest(request, now, vehicle_heading_rad_ned)", request_block)
        self.assertIn("abort(ground_alignment_status_s::REASON_REQUEST_INVALID)", request_block)

    def test_onboard_profile_emits_phase3_status_without_interval_request(self):
        onboard = MAVLINK_MAIN[MAVLINK_MAIN.index("case MAVLINK_MODE_ONBOARD:"):MAVLINK_MAIN.index("case MAVLINK_MODE_GIMBAL:")]
        self.assertIn('configure_stream_local("GROUND_ALIGNMENT_STATUS", 10.0f)', onboard)

    def test_wheel_path_uses_internal_heading_not_manual_nudge(self):
        self.assertIn("wheel_steering_heading_rad", ATTITUDE)
        alignment_block = MANAGER[MANAGER.index("alignment_runway_control"):MANAGER.index("alignment_runway_control") + 700]
        self.assertIn("wheel_steering_nudging_rate = 0.f", alignment_block)
        self.assertNotIn("_sticks.getYaw", alignment_block)

    def test_optional_wheel_heading_is_nan_outside_phase3_alignment(self):
        self.assertIn("NAN means unspecified", (ROOT / "msg/FixedWingRunwayControl.msg").read_text())
        landing_blocks = MANAGER.split("fixed_wing_runway_control_s fw_runway_control{};")[3:]
        self.assertEqual(len(landing_blocks), 2)
        for block in landing_blocks:
            publish = block.index("_fixed_wing_runway_control_pub.publish")
            self.assertIn("fw_runway_control.wheel_steering_heading_rad = NAN;", block[:publish])


if __name__ == "__main__":
    unittest.main()
