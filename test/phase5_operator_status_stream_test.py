"""Phase 5 operator status: the dialect, the stream registration and the read-only boundary.

The three `PHASE5_OPERATOR_*` messages exist so that what the aircraft did can be read back off
the wire instead of argued about from a log -- the transformed geometry PX4 actually flew beside
the mission that was uploaded, the per-cycle rollout state, and Commander's disarm decision. This
module pins the PX4 half of that contract by reading the tree as text, because the half that
matters here *is* text: a message that is declared but never registered in `mavlink_messages.cpp`,
or registered but never configured in `mavlink_main.cpp`, or configured in a MAVLink instance the
companion is not connected to, produces a stream that silently sends nothing. Every one of those
failures looks exactly like a healthy system that has nothing to report.

It is textual by necessity and by choice:

  * the dialect, the registrations and the stream configuration are compile-time wiring, and a
    SITL run is the only thing that could execute them -- which this module must never start;
  * the read-only property is a statement about what the streams *do not* contain (no publisher,
    no incoming handler, no setpoint), and absence is what a text scan reads best.

The one thing checked arithmetically rather than textually is the payload size. MAVLink v2 caps a
payload at 255 bytes, and an oversized message fails at generation time in a way that is reported
against the generated Python dialect rather than against the XML field list that caused it.
"""

import re
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[2]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"
TEST_DIR = Path(__file__).resolve().parent

DIALECT_XML = (PX4_DIR / "src" / "modules" / "mavlink" / "mavlink" / "message_definitions"
               / "v1.0" / "development.xml")
MAVLINK_MESSAGES = PX4_DIR / "src" / "modules" / "mavlink" / "mavlink_messages.cpp"
MAVLINK_MAIN = PX4_DIR / "src" / "modules" / "mavlink" / "mavlink_main.cpp"
STREAMS_DIR = PX4_DIR / "src" / "modules" / "mavlink" / "streams"
LOGGED_TOPICS = PX4_DIR / "src" / "modules" / "logger" / "logged_topics.cpp"

# The three operator messages, the uORB topic each one is a transport for, and the stream class
# that carries it. Written out rather than derived, so that a message renamed on either side is a
# failure here rather than a stream that agrees with itself.
OPERATOR_MESSAGES = {
    "PHASE5_OPERATOR_GEOMETRY": {
        "id": 42004,
        "topic": "phase5_landing_target",
        "class": "MavlinkStreamPhase5OperatorGeometry",
        "header": "PHASE5_OPERATOR_GEOMETRY.hpp",
    },
    "PHASE5_OPERATOR_ROLLOUT": {
        "id": 42005,
        "topic": "phase5_rollout_status",
        "class": "MavlinkStreamPhase5OperatorRollout",
        "header": "PHASE5_OPERATOR_ROLLOUT.hpp",
    },
    "PHASE5_OPERATOR_DISARM": {
        "id": 42006,
        "topic": "phase5_disarm_decision",
        "class": "MavlinkStreamPhase5OperatorDisarm",
        "header": "PHASE5_OPERATOR_DISARM.hpp",
    },
}

# The topics the operator view is assembled from, and the second producer behind two of them. The
# geometry stream subscribes both `phase5_landing_target` (the transformed geometry) and
# `phase5_landing_fault` (why it is not valid); both are logged, because a fault that is only
# visible on the wire cannot be reconstructed after the fact from the ULog the run leaves behind.
OPERATOR_SOURCE_TOPICS = {
    "phase5_landing_target",
    "phase5_landing_fault",
    "phase5_rollout_status",
    "phase5_disarm_decision",
}

# Every Phase 5 topic whose contract is a wire record of a decision. These are the topics an
# evidence bundle has to contain for a reconstruction to be possible at all, so each must be in
# the logger's registration list rather than only in a publish path.
LOGGED_PHASE5_TOPICS = (
    "phase5_session_record",
    "phase5_landing_target",
    "phase5_landing_fault",
    "phase5_landing_evidence_status",
    "phase5_rollout_status",
    "phase5_disarm_handshake_ack",
    "phase5_disarm_decision",
)

# MAVLink v2's hard payload limit.
MAX_PAYLOAD_BYTES = 255

SCALAR_BYTES = {
    "char": 1, "int8_t": 1, "uint8_t": 1, "uint8_t_mavlink_version": 1,
    "int16_t": 2, "uint16_t": 2,
    "int32_t": 4, "uint32_t": 4, "float": 4,
    "int64_t": 8, "uint64_t": 8, "double": 8,
}


def dialect_messages():
    root = ET.parse(DIALECT_XML).getroot()
    return {message.get("name"): message for message in root.findall("messages/message")}


def field_type_size(declared):
    match = re.match(r"^(?P<base>[A-Za-z0-9_]+)\s*(\[(?P<count>\d+)\])?$", declared.strip())
    if not match:
        raise AssertionError(f"unparsable MAVLink field type {declared!r}")
    base = match.group("base")
    if base not in SCALAR_BYTES:
        raise AssertionError(f"unknown MAVLink field type {base!r}")
    return SCALAR_BYTES[base] * int(match.group("count") or 1)


def field_names(message):
    return [field.get("name") for field in message.findall("field")]


class OperatorDialectTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.messages = dialect_messages()

    def test_every_operator_message_is_declared_with_the_expected_id(self):
        for name, expected in OPERATOR_MESSAGES.items():
            with self.subTest(message=name):
                self.assertIn(name, self.messages,
                              "the operator message is not in the dialect, so nothing the ROS "
                              "transport is taught to read can ever be sent")
                self.assertEqual(str(expected["id"]), self.messages[name].get("id"))

    def test_the_ids_are_unique_across_the_whole_dialect(self):
        seen = {}
        for name, message in self.messages.items():
            seen.setdefault(message.get("id"), []).append(name)
        for name, expected in OPERATOR_MESSAGES.items():
            with self.subTest(message=name):
                self.assertEqual([name], seen[str(expected["id"])],
                                 "two messages share a MAVLink id; the operator status would be "
                                 "decoded as another message")

    def test_every_operator_message_opens_with_a_timestamp(self):
        """An operator has to be able to order and age every record it is shown.

        The ROS transport reports the age of a *frame* from its own receipt time, but the record's
        own instant is the PX4 timestamp, and a message that does not lead with one leaves the two
        readings with nothing to be reconciled against.
        """

        for name in OPERATOR_MESSAGES:
            with self.subTest(message=name):
                self.assertEqual("timestamp", field_names(self.messages[name])[0])

    def test_every_operator_message_carries_the_protocol_version(self):
        for name in OPERATOR_MESSAGES:
            with self.subTest(message=name):
                self.assertIn("protocol_version", field_names(self.messages[name]))

    def test_every_operator_message_carries_the_session_identity(self):
        """Without the boot nonce and armed session a sample cannot be attributed to a flight."""

        for name in OPERATOR_MESSAGES:
            with self.subTest(message=name):
                fields = field_names(self.messages[name])
                for required in ("px4_boot_nonce", "armed_session_id"):
                    self.assertIn(required, fields)

    def test_no_operator_message_exceeds_the_mavlink_v2_payload_limit(self):
        for name, message in self.messages.items():
            if not name.startswith("PHASE5_OPERATOR_"):
                continue
            with self.subTest(message=name):
                size = sum(field_type_size(field.get("type")) for field in message.findall("field"))
                self.assertLessEqual(
                    size, MAX_PAYLOAD_BYTES,
                    f"{name} declares {size} payload bytes; MAVLink v2 caps a payload at "
                    f"{MAX_PAYLOAD_BYTES}, and an oversized message fails during dialect "
                    f"generation rather than here")

    def test_the_operator_messages_are_not_the_handshake_messages(self):
        for name in OPERATOR_MESSAGES:
            with self.subTest(message=name):
                self.assertNotIn(name, ("PHASE5_LANDING_EVIDENCE", "PHASE5_LANDING_STATUS"))


class OperatorStreamRegistrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.registry = MAVLINK_MESSAGES.read_text(encoding="utf-8")
        cls.main = MAVLINK_MAIN.read_text(encoding="utf-8")

    def test_each_message_has_a_stream_source(self):
        for name, expected in OPERATOR_MESSAGES.items():
            with self.subTest(message=name):
                path = STREAMS_DIR / expected["header"]
                self.assertTrue(path.is_file(), f"{path} is missing")
                source = path.read_text(encoding="utf-8")
                self.assertIn(f"class {expected['class']}", source)
                self.assertIn(f'get_name_static() {{ return "{name}"; }}', source)

    def test_each_message_is_registered_in_the_stream_registry(self):
        for name, expected in OPERATOR_MESSAGES.items():
            with self.subTest(message=name):
                self.assertIn(f'#include "streams/{expected["header"]}"', self.registry)
                self.assertIn(f"create_stream_list_item<{expected['class']}>", self.registry)
                # The include and the registration are both behind the message-id guard, so a
                # checkout whose generated headers lack the message still compiles.
                guard = f"#if defined(MAVLINK_MSG_ID_{name})"
                self.assertIn(guard, self.registry)

    def test_each_message_is_configured_on_the_link_the_companion_reads(self):
        """A registered stream that is never configured is a stream that sends nothing.

        The companion connects to the onboard MAVLink instance, so this is where all three are
        configured. The block is located by its `case MAVLINK_MODE_ONBOARD:` label and bounded at
        the next mode label, so a configure line that drifts into another instance's block -- which
        would send the operator status somewhere nothing is listening -- fails here.
        """

        start = self.main.index("case MAVLINK_MODE_ONBOARD:")
        following = self.main.find("case MAVLINK_MODE_", start + 1)
        block = self.main[start:following if following != -1 else len(self.main)]
        self.assertIn("PHASE5_LANDING_STATUS", block,
                      "the onboard block was located wrongly; the handshake is known to be there")
        for name in OPERATOR_MESSAGES:
            with self.subTest(message=name):
                self.assertIn(f'configure_stream_local("{name}"', block,
                              f"{name} is registered but never configured on the onboard link, so "
                              f"it is never sent")

    def test_the_operator_streams_are_configured_at_a_finite_rate(self):
        for name in OPERATOR_MESSAGES:
            with self.subTest(message=name):
                match = re.search(r'configure_stream_local\("%s",\s*([0-9.]+)f\)' % name, self.main)
                self.assertIsNotNone(match, f"{name} is configured without a numeric rate")
                self.assertGreater(float(match.group(1)), 0.0)

    def test_the_stream_size_is_zero_until_the_topic_is_advertised(self):
        """A stream with no producer must not hold a slot in the send budget.

        Every operator stream reports its size from its subscription's `advertised()`, so a topic
        nothing has published yet contributes nothing rather than filling the link with samples of
        a default-constructed record.
        """

        for name, expected in OPERATOR_MESSAGES.items():
            with self.subTest(message=name):
                source = (STREAMS_DIR / expected["header"]).read_text(encoding="utf-8")
                size_method = source[source.index("unsigned get_size() override"):]
                size_method = size_method[:size_method.index("private:")]
                self.assertIn("advertised()", size_method)
                self.assertIn("MAVLINK_NUM_NON_PAYLOAD_BYTES", size_method)
                self.assertIn(": 0", size_method.replace("\n", " "))


class OperatorStreamsAreReadOnlyTest(unittest.TestCase):
    """The operator streams carry no authority in either direction."""

    def stream_source(self, name):
        return (STREAMS_DIR / OPERATOR_MESSAGES[name]["header"]).read_text(encoding="utf-8")

    def test_each_stream_subscribes_a_topic_and_publishes_nothing(self):
        for name, expected in OPERATOR_MESSAGES.items():
            with self.subTest(message=name):
                source = self.stream_source(name)
                self.assertIn(f"ORB_ID({expected['topic']})", source)
                self.assertNotIn("Publication", source,
                                 "an operator stream published a topic; these are read-only records "
                                 "of what PX4 decided, not a second decision path")
                self.assertNotIn("Adapter", source)
                self.assertNotIn("actuator", source.lower())

    def test_no_stream_handles_an_incoming_message(self):
        """An onboard send-only stream has no `handle_message`.

        A handler here would accept the same message back from a companion, which would make the
        operator status a bidirectional contract -- and there is deliberately no vehicle-side
        authority that could be exercised through it.
        """

        for name in OPERATOR_MESSAGES:
            with self.subTest(message=name):
                source = self.stream_source(name)
                self.assertNotIn("handle_message", source)
                self.assertNotIn("decode", source)

    def test_the_geometry_stream_is_the_only_one_with_two_subscriptions(self):
        """Geometry and its fault are one record; the other two are one topic each.

        A second subscription appearing on the rollout or disarm stream would be a new input to a
        transport that is meant to copy one topic and nothing else.
        """

        subscriptions = {name: self.stream_source(name).count("uORB::Subscription ")
                         for name in OPERATOR_MESSAGES}
        self.assertEqual(2, subscriptions["PHASE5_OPERATOR_GEOMETRY"])
        self.assertEqual(1, subscriptions["PHASE5_OPERATOR_ROLLOUT"])
        self.assertEqual(1, subscriptions["PHASE5_OPERATOR_DISARM"])

    def test_the_geometry_stream_subscribes_the_geometry_and_its_fault(self):
        source = self.stream_source("PHASE5_OPERATOR_GEOMETRY")
        self.assertIn("ORB_ID(phase5_landing_target)", source)
        self.assertIn("ORB_ID(phase5_landing_fault)", source)

    def test_the_operator_streams_do_not_write_to_any_vehicle_topic(self):
        """Scanned tree-wide, because a decision path would not be in these files.

        Nothing in the PX4 tree may read a `PHASE5_OPERATOR_*` message or publish the uORB topic
        named after one: the messages are an output of the flight, and a reader inside the vehicle
        would be the beginning of a control path that has no design behind it.
        """

        allowed = ({expected["header"] for expected in OPERATOR_MESSAGES.values()}
                   | {MAVLINK_MESSAGES.name, DIALECT_XML.name, MAVLINK_MAIN.name})
        offenders = []
        for root in (PX4_DIR / "src", PX4_DIR / "msg", PX4_DIR / "ROMFS"):
            for path in sorted(root.rglob("*")):
                if not path.is_file() or path.suffix not in {".c", ".cpp", ".h", ".hpp", ".msg"}:
                    continue
                if path.name in allowed:
                    continue
                try:
                    text = path.read_text(encoding="utf-8", errors="ignore")
                except OSError:
                    continue
                for name in OPERATOR_MESSAGES:
                    if name in text:
                        offenders.append(f"{path.relative_to(REPO_ROOT)}: {name}")
        self.assertEqual([], offenders,
                         "an operator message is named outside the dialect, the stream registry "
                         "and its own stream source")


class OperatorSourceTopicsAreLoggedTest(unittest.TestCase):
    """The operator view is a projection, so the ULog has to hold the thing it projects.

    The evidence bundle a run leaves behind is the ULog. A topic that reaches the operator's screen
    but not the log can be watched and cannot be reconstructed, so each topic the operator status
    is assembled from must be registered with the logger.
    """

    @classmethod
    def setUpClass(cls):
        cls.logged = LOGGED_TOPICS.read_text(encoding="utf-8")

    def test_every_topic_behind_the_operator_view_is_logged(self):
        for topic in sorted(OPERATOR_SOURCE_TOPICS):
            with self.subTest(topic=topic):
                self.assertIn(f'add_topic("{topic}"', self.logged,
                              f"{topic} reaches the operator but not the log; a run could be "
                              f"watched live and still not reconstructable afterwards")

    def test_every_phase5_decision_topic_is_logged(self):
        for topic in LOGGED_PHASE5_TOPICS:
            with self.subTest(topic=topic):
                self.assertIn(f'add_topic("{topic}"', self.logged)


if __name__ == "__main__":
    unittest.main()
