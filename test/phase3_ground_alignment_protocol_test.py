#!/usr/bin/env python3
"""Static contract guard for the Phase 3 MAVLink/uORB boundary."""

from pathlib import Path
import re
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
MSG_DIR = ROOT / "msg"
DEVELOPMENT_XML = ROOT / "src/modules/mavlink/mavlink/message_definitions/v1.0/development.xml"
RECEIVER = ROOT / "src/modules/mavlink/mavlink_receiver.cpp"
STATUS_STREAM = ROOT / "src/modules/mavlink/streams/GROUND_ALIGNMENT_STATUS.hpp"

# Full declared field names, never substrings: a bare substring search cannot tell the
# forbidden raw visual angle "heading_error_deg" from the outbound operator telemetry
# field "runway_heading_error_deg". A declaration is `<type> <name>`; a constant is
# `<type> <NAME> = <literal>`. Anything else declaration-shaped is an error: a line that
# cannot be parsed fails the guard rather than being skipped, so a forbidden name cannot
# be hidden behind malformed syntax or a missing name. Whitespace around a declaration is
# normalized before parsing, so padding a name neither hides it nor makes it a different
# name; and a captured name is only trusted when the regex consumed the whole line, so a
# trailing operand cannot be silently dropped.
# Every name pattern is anchored with \Z, not `$`: in Python `$` also matches just before a
# trailing newline, so `$` would accept a name carrying one. That matters most for XML, where
# an attribute value is a raw string and `&#10;` puts a real newline in it -- with `$` a
# field named "heading_error_deg\n" validated as legal and the tripwire never fired. A name
# must now match the whole attribute string, newline included. The .msg path is immune
# because it splits and strips lines first, but it is anchored the same way for consistency.
_IDENTIFIER = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*\Z")
_MSG_DECLARATION = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*\s*(?:\[[0-9]*\])?)\s+([A-Za-z_][A-Za-z0-9_]*)\Z")
# A constant's value is a single literal: an identifier, a decimal/float, or a hex
# literal. Anything else after `=` is a malformed assignment, not a constant.
_CONSTANT_VALUE = re.compile(r"^(?:[A-Za-z_][A-Za-z0-9_]*|[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?|0[xX][0-9A-Fa-f]+)\Z")


def _require_valid_identifier(name, where, what):
    if name is None:
        raise ValueError(f"{where}: {what} without a name")

    if not _IDENTIFIER.match(name):
        raise ValueError(f"{where}: {what} with a malformed name {name!r}")

    return name


def _declared_msg_field_names(text):
    """Return the set of full field names declared in a uORB .msg body.

    Comments are dropped and constants are excluded. Raises ValueError on any
    declaration-shaped line that is neither a comment, a well-formed constant, nor a
    well-formed field declaration -- including a constant whose value is missing or
    malformed, which would otherwise smuggle a field name through.
    """
    names = set()

    for number, raw_line in enumerate(text.splitlines(), start=1):
        line = raw_line.split("#", 1)[0].strip()

        if not line:
            continue

        if "=" in line:
            # `<type> <NAME> = <literal>`; not a published field. Only a well-formed
            # constant is excluded -- the value is validated, so `float32 name =` and
            # `float32 name == 1` fail instead of being silently swallowed.
            declaration, value = (part.strip() for part in line.split("=", 1))
            match = _MSG_DECLARATION.match(declaration)

            if match is None or not _CONSTANT_VALUE.match(value):
                raise ValueError(f"line {number}: malformed constant declaration {raw_line!r}")

            continue

        if line.endswith("=") or len(line.split()) < 2:
            raise ValueError(f"line {number}: malformed field declaration {raw_line!r}")

        match = _MSG_DECLARATION.match(line)

        # `match` is a prefix match and `\s+` absorbs padding, so `float32 name ` would
        # otherwise parse as a clean `name`. Require the whole line to be consumed
        # before trusting the captured field name.
        if match is None or match.end() != len(line):
            raise ValueError(f"line {number}: unparseable field declaration {raw_line!r}")

        names.add(_require_valid_identifier(match.group(2), f"line {number}", "field declaration"))

    return names


def _declared_dialect_names(xml_text):
    """Return every message and field name in a MAVLink dialect document.

    Uses an XML parser rather than text scanning, so a field is found by its declared
    name wherever it appears. Every message and field must carry a well-formed name:
    a missing or malformed name raises, so a field cannot be hidden from the guard
    behind a nameless element or a padded name.
    """
    names = set()

    for element in ET.fromstring(xml_text).iter():
        if element.tag in ("message", "field"):
            where = ET.tostring(element, encoding="unicode").strip()
            names.add(_require_valid_identifier(element.get("name"), where, f"{element.tag} declaration"))

    return names


FORBIDDEN_BOUNDARY_NAMES = ("visual_correction_deg", "heading_error_deg")


def boundary_tripwire(declared_names):
    """The guard's predicate: no forbidden raw visual angle is a declared name."""
    return not any(name in declared_names for name in FORBIDDEN_BOUNDARY_NAMES)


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
        # The guard covers the two Phase 3 boundary .msg files plus the whole MAVLink
        # dialect, exactly as before; only the predicate changes, from a raw substring
        # search to a full declared-name check, so that the forbidden bare names are
        # still caught at every entry point without matching longer field names that
        # merely contain them.
        boundary_names = set()
        boundary_names |= _declared_msg_field_names((MSG_DIR / "GroundAlignmentRequest.msg").read_text())
        boundary_names |= _declared_msg_field_names((MSG_DIR / "GroundAlignmentStatus.msg").read_text())
        boundary_names |= _declared_dialect_names(DEVELOPMENT_XML.read_text())

        self.assertTrue(boundary_tripwire(boundary_names), sorted(boundary_names & set(FORBIDDEN_BOUNDARY_NAMES)))
        # Proves the extraction actually reached the dialect: PX4's outbound, read-only
        # operator telemetry is a distinct full name and stays allowed.
        self.assertIn("runway_heading_error_deg", boundary_names)

        # Counterexamples operate on in-memory test text only; no production file is
        # written. The entry-point text is captured before injection, so each case
        # proves the result is a decision about the injected name itself.
        request_text = (MSG_DIR / "GroundAlignmentRequest.msg").read_text()
        status_text = (MSG_DIR / "GroundAlignmentStatus.msg").read_text()
        dialect_text = DEVELOPMENT_XML.read_text()

        def parse_msg(text, name):
            return _declared_msg_field_names(f"{text}\nfloat32 {name}\n")

        def parse_dialect(name):
            return _declared_dialect_names(
                dialect_text.replace(
                    "</message>",
                    f'  <field type="float" name="{name}" units="deg">injected</field>\n    </message>',
                    1,
                )
            )

        self.assertNotIn(
            "runway_heading_error_deg",
            _declared_msg_field_names(request_text),
            "the baseline Phase 3 boundary already declares the Phase 5 operator field",
        )

        entry_points = {
            "GroundAlignmentRequest.msg": lambda name: parse_msg(request_text, name),
            "GroundAlignmentStatus.msg": lambda name: parse_msg(status_text, name),
            "development.xml": parse_dialect,
        }

        for entry_point, parse_injected in entry_points.items():
            baseline = parse_injected("runway_heading_error_deg")

            for forbidden in FORBIDDEN_BOUNDARY_NAMES:
                self.assertNotIn(
                    forbidden,
                    baseline,
                    f"{forbidden} leaked into the unmodified {entry_point} baseline",
                )

                rejected = parse_injected(forbidden)
                self.assertIn(forbidden, rejected, f"{entry_point}: injection of {forbidden} was not seen")
                self.assertFalse(
                    boundary_tripwire(rejected),
                    f"{forbidden} was not rejected at {entry_point}",
                )

            # The same injector accepts the real Phase 5 operator field, so the
            # rejection above is a name decision and not a blanket refusal.
            self.assertIn(
                "runway_heading_error_deg",
                baseline,
                f"runway_heading_error_deg was rejected at {entry_point}",
            )

        # A comment naming a forbidden field is not a declaration, and the surrounding
        # real declarations must not be lost.
        commented = _declared_msg_field_names(f"{request_text}\n# float32 visual_correction_deg\n")
        self.assertNotIn("visual_correction_deg", commented)
        self.assertIn("target_ground_heading_rad_ned", commented)

        # A malformed declaration-shaped line is a parse failure and must fail closed.
        for number, malformed in enumerate(
            ("float32", "float32 name extra", "float32 9field", "float32 visual correction"),
            start=1,
        ):
            with self.assertRaises(ValueError, msg=f"malformed case {number} was not rejected"):
                _declared_msg_field_names(f"uint64 timestamp\n{malformed}\n")

        # A forbidden name cannot enter through whitespace padding: surrounding whitespace
        # is normalized before parsing, so a padded declaration is the same declaration and
        # the guard still sees (and rejects) the name. This is a catch, not a bypass.
        for forbidden in FORBIDDEN_BOUNDARY_NAMES:
            padded = _declared_msg_field_names(f"uint64 timestamp\nfloat32 {forbidden} \n")
            self.assertIn(
                forbidden, padded, f"{forbidden} was hidden by padding the declaration"
            )
            self.assertFalse(
                boundary_tripwire(padded), f"{forbidden} passed the guard when padded"
            )
            self.assertEqual(
                padded,
                _declared_msg_field_names(f"uint64 timestamp\nfloat32 {forbidden}\n"),
                "padding changed how the declaration was parsed",
            )

        # A forbidden name must not enter through malformed syntax either. A line with the
        # wrong number of operands fails the whole-line check instead of being truncated to
        # a clean name; a constant is excluded only when its value is a well-formed literal,
        # so an incomplete or comparison-shaped assignment fails instead of being swallowed
        # as a constant; and a declaration-shaped line without a well-formed name fails
        # instead of being skipped.
        for forbidden in FORBIDDEN_BOUNDARY_NAMES:
            lookalikes = {
                "constant with no value": f"float32 {forbidden} =",
                "constant comparison instead of assignment": f"float32 {forbidden} == 1",
                "field with no name": "float32",
                "name followed by an operand": f"float32 {forbidden} 1",
                "name that is not an identifier": "float32 9field",
            }

            for label, lookalike in lookalikes.items():
                with self.assertRaises(
                    ValueError, msg=f"{forbidden} was not rejected as {label}: {lookalike!r}"
                ):
                    result = _declared_msg_field_names(f"uint64 timestamp\n{lookalike}\n")
                    self.fail(f"{label} was accepted, returning {sorted(result)}")

        # A well-formed constant is still excluded, and real declarations around it are
        # still seen -- the strictness above is not a blanket refusal.
        constants = _declared_msg_field_names(
            "uint64 timestamp\n"
            "uint8 PROTOCOL_VERSION = 1\n"
            "uint8 ACK_NONE = 0\n"
            "uint8 MASK = 0x1\n"
            "bool FLAG_ENABLED = true\n"
            "uint8[4] COUNTS = 1\n"
            "float32 target_ground_heading_rad_ned\n"
        )
        self.assertEqual(constants, {"timestamp", "target_ground_heading_rad_ned"})

        # The same must hold for the dialect: every message and field requires a
        # well-formed name, so a nameless or padded field cannot hide a forbidden name.
        with self.assertRaises(ValueError, msg="a field with no name was accepted"):
            _declared_dialect_names('<messages><message name="X"><field type="float"/></message></messages>')

        with self.assertRaises(ValueError, msg="a message with no name was accepted"):
            _declared_dialect_names('<messages><message><field name="y"/></message></messages>')

        # Unlike .msg text, an XML attribute value is a whole string that is never
        # tokenized or trimmed, so padding is not normalized away there: a padded name is
        # a distinct, malformed name and must be refused rather than matched loosely.
        for forbidden in FORBIDDEN_BOUNDARY_NAMES:
            for padding in (" ", "\t"):
                with self.assertRaises(
                    ValueError, msg=f"{forbidden} was accepted as a padded dialect field name"
                ):
                    _declared_dialect_names(
                        '<messages><message name="X">'
                        f'<field type="float" name="{forbidden}{padding}"/>'
                        "</message></messages>"
                    )

            # A character reference decodes to a real byte in the attribute value, and unlike
            # literal whitespace it survives parsing: `&#10;` yields a trailing newline. A `$`
            # anchor would accept it and the tripwire would not fire, so this must be refused.
            for entity, decoded in (("&#10;", "\n"), ("&#13;", "\r")):
                with self.assertRaises(
                    ValueError,
                    msg=f"{forbidden} was accepted as a dialect field name with a decoded {decoded!r}",
                ):
                    _declared_dialect_names(
                        '<messages><message name="X">'
                        f'<field type="float" name="{forbidden}{entity}"/>'
                        "</message></messages>"
                    )

        with self.assertRaises(ET.ParseError):
            _declared_dialect_names("<messages><message name='X'><field name='y'></messages>")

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
