"""Compile and drive real Navigator ground preparation; no simulator is started."""
from pathlib import Path
import unittest
from phase5_navigator_landing_binding_test import build_and_run_harness

class TakeoffPreparationTest(unittest.TestCase):
    def test_real_mission_preparation_and_rejections(self):
        result = build_and_run_harness(driver_source=Path(__file__).with_name("phase5_takeoff_preparation_driver.cpp"))
        output = result.stdout.decode("utf-8", "replace")
        self.assertEqual(result.returncode, 0, output)
        self.assertIn("CHECK initial_only_initial_preparation PASS", output)
        self.assertNotIn(" FAIL ", output)
        self.assertRegex(output, r"SUMMARY checks=\d+ failures=0")

if __name__ == "__main__":
    unittest.main()
