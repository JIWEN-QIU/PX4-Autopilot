#!/usr/bin/env python3
"""Static contract guard for the Phase 3 MAVLink/uORB boundary."""

from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
MSG_DIR = ROOT / "msg"
DEVELOPMENT_XML = ROOT / "src/modules/mavlink/mavlink/message_definitions/v1.0/development.xml"
RECEIVER = ROOT / "src/modules/mavlink/mavlink_receiver.cpp"
STATUS_STREAM = ROOT / "src/modules/mavlink/streams/GROUND_ALIGNMENT_STATUS.hpp"


class GroundAlignmentProtocolTest(unittest.TestCase):
    def test_request_and_status_have_required_protocol_fields(self):
        root = ET.parse(DEVELOPMENT_XML).getroot()
        messages = {message.attrib["name"]: message for message in root.findall("./messages/message")}
        self.assertEqual({"GROUND_ALIGNMENT_REQUEST", "GROUND_ALIGNMENT_STATUS"} - messages.keys(), set())

        request_fields = {field.attrib["name"] for field in messages["GROUND_ALIGNMENT_REQUEST"].findall("field")}
        self.assertTrue({
            "px4_boot_nonce", "sender_session_id", "sequence", "relative_ttl_us",
            "target_ground_heading_rad_ned", "protocol_version", "semantic_reference",
            "sign_declaration", "vehicle_heading_timestamp", "edge_recovery_authorized",
        }.issubset(request_fields))

        status_fields = {field.attrib["name"] for field in messages["GROUND_ALIGNMENT_STATUS"].findall("field")}
        self.assertTrue({
            "px4_boot_nonce", "accepted_sender_session_id", "accepted_sequence",
            "vehicle_heading_rad_ned", "vehicle_heading_timestamp", "acknowledgment",
            "state", "reason", "handoff_eligible",
        }.issubset(status_fields))

    def test_no_raw_visual_angles_cross_the_px4_boundary(self):
        boundary = "\n".join([
            (MSG_DIR / "GroundAlignmentRequest.msg").read_text(),
            (MSG_DIR / "GroundAlignmentStatus.msg").read_text(),
            DEVELOPMENT_XML.read_text(),
        ])
        self.assertNotIn("visual_correction_deg", boundary)
        self.assertNotIn("heading_error_deg", boundary)

    def test_receiver_stamps_px4_receive_time_and_publishes_semantic_target(self):
        source = RECEIVER.read_text()
        handler_start = source.index("void MavlinkReceiver::handle_message_ground_alignment_request")
        handler = source[handler_start:source.index("#endif", handler_start)]
        self.assertIn("uorb_request.timestamp = hrt_absolute_time();", handler)
        self.assertIn("uorb_request.target_ground_heading_rad_ned = request.target_ground_heading_rad_ned;", handler)
        self.assertIn("uorb_request.edge_recovery_authorized = request.edge_recovery_authorized != 0;", handler)
        self.assertNotIn("visual_correction_deg", handler)
        self.assertNotIn("heading_error_deg", handler)

    def test_status_stream_returns_the_handshake_and_acceptance_fields(self):
        stream = STATUS_STREAM.read_text()
        for field in (
            "px4_boot_nonce", "accepted_sender_session_id", "accepted_sequence",
            "vehicle_heading_timestamp", "vehicle_heading_rad_ned", "acknowledgment",
            "state", "reason", "handoff_eligible",
        ):
            self.assertIn(f"message.{field} = status.{field};", stream)


if __name__ == "__main__":
    unittest.main()
