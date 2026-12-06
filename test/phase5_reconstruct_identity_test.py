#!/usr/bin/env python3
"""Cross-stream identity and required geometry, using rows from the production driver."""
import copy
import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from phase5_operator_reconstruction_test import driver_run, reconstruct, refusal_codes
from scripts.phase5_reconstruct import REFUSAL_SESSION_CHANGE, REFUSAL_MISSING_TOPIC, REFUSAL_OPERATOR_DISAGREEMENT

class FlightIdentityTest(unittest.TestCase):
    def setUp(self):
        self.data = driver_run().datasets("nominal")

    def assert_refused(self, data, code, operator=None):
        result = reconstruct(data, operator=operator)
        self.assertFalse(result.reconstructed)
        self.assertIn(code, refusal_codes(result))
        self.assertFalse(result.geometry)
        self.assertFalse(result.disarm)

    def test_positive_production_flight(self):
        self.assertTrue(reconstruct(self.data).reconstructed)

    def test_geometry_is_required(self):
        for value in (None, []):
            data = copy.deepcopy(self.data)
            if value is None:
                del data["phase5_landing_target"]
            else:
                data["phase5_landing_target"] = value
            self.assert_refused(data, REFUSAL_MISSING_TOPIC)

    def test_foreign_session_or_boot_in_each_authoritative_stream_is_refused(self):
        for topic in ("phase5_rollout_status", "phase5_disarm_decision", "phase5_landing_target"):
            for field in ("armed_session_id", "px4_boot_nonce"):
                for index in (0, len(self.data[topic]) - 1):
                    with self.subTest(topic=topic, field=field, index=index):
                        data = copy.deepcopy(self.data)
                        data[topic][index][field] += 1
                        self.assert_refused(data, REFUSAL_SESSION_CHANGE)

    def test_missing_identity_in_each_stream_is_refused(self):
        for topic in ("phase5_rollout_status", "phase5_disarm_decision", "phase5_landing_target"):
            for field in ("armed_session_id", "px4_boot_nonce"):
                data = copy.deepcopy(self.data)
                del data[topic][-1][field]
                self.assert_refused(data, REFUSAL_SESSION_CHANGE)

    def test_active_empty_identity_is_refused(self):
        data = copy.deepcopy(self.data)
        row = data["phase5_disarm_decision"][-1]
        row.update(armed_session_id=0, px4_boot_nonce=0, accepted=True)
        self.assert_refused(data, REFUSAL_SESSION_CHANGE)

    def test_inactive_empty_identity_is_not_foreign_flight(self):
        data = copy.deepcopy(self.data)
        row = data["phase5_disarm_decision"][0]
        row.update(armed_session_id=0, px4_boot_nonce=0, accepted=False,
                   suppress_landing_disarm=False, disarm_authorized=False, disarm_executed=False)
        self.assertTrue(reconstruct(data).reconstructed)

    def test_valid_unlocked_preflight_geometry_can_precede_admission(self):
        data = copy.deepcopy(self.data)
        row = copy.deepcopy(data["phase5_landing_target"][0])
        row.update(timestamp=row["timestamp"]-1, armed_session_id=0, locked=False)
        data["phase5_landing_target"].insert(0, row)
        self.assertTrue(reconstruct(data).reconstructed)

    def test_optional_origin_capture_requires_matching_identity(self):
        row = self.data["phase5_rollout_status"][0]
        valid = {name: row[name] for name in ("armed_session_id", "px4_boot_nonce")}
        self.assertTrue(reconstruct(self.data,
                        operator={"PHASE5_OPERATOR_ORIGIN": valid}).reconstructed)
        for field in valid:
            for value in (None, valid[field] + 1):
                invalid = dict(valid)
                if value is None:
                    del invalid[field]
                else:
                    invalid[field] = value
                self.assert_refused(self.data, REFUSAL_OPERATOR_DISAGREEMENT,
                                    {"PHASE5_OPERATOR_ORIGIN": invalid})

    def test_operator_identity_disagreement_is_refused(self):
        for message, topic in (("PHASE5_OPERATOR_ROLLOUT", "phase5_rollout_status"),
                               ("PHASE5_OPERATOR_DISARM", "phase5_disarm_decision"),
                               ("PHASE5_OPERATOR_GEOMETRY", "phase5_landing_target")):
            for field in ("armed_session_id", "px4_boot_nonce"):
                operator = {message: {field: self.data[topic][-1][field] + 1}}
                self.assert_refused(self.data, REFUSAL_OPERATOR_DISAGREEMENT, operator)

if __name__ == "__main__":
    unittest.main()
