"""BridgeTelemetry without ROS or hardware."""

import unittest

from ddt_diff_drive.ddt_bridge import Feedback
from ddt_diff_drive.telemetry import BridgeTelemetry

FAULT_CODE = 0x1E


def feedback(motor_id: int = 1, fault: int = 0) -> Feedback:
    return Feedback(motor_id, 0, 0.0, 0.0, fault=fault, mode=2)


class BridgeTelemetryTest(unittest.TestCase):
    def setUp(self):
        self.telemetry = BridgeTelemetry()

    def test_keeps_the_latest_feedback_of_each_motor(self):
        self.telemetry.record(feedback(1), 0.0)
        self.telemetry.record(feedback(2), 0.01)
        self.telemetry.record(feedback(1), 0.02)
        self.assertEqual(self.telemetry.feedbacks[1][1], 0.02)
        self.assertEqual(self.telemetry.feedbacks[2][1], 0.01)

    def test_fault_code_is_kept_after_it_clears(self):
        self.telemetry.record(feedback(2, fault=FAULT_CODE), 0.0)
        self.telemetry.record(feedback(2), 0.01)
        self.assertEqual(self.telemetry.last_fault_codes, {2: FAULT_CODE})

    def test_forgetting_clears_the_fault_codes(self):
        self.telemetry.record(feedback(2, fault=FAULT_CODE), 0.0)
        self.telemetry.forget_fault_codes()
        self.assertEqual(self.telemetry.last_fault_codes, {})


if __name__ == "__main__":
    unittest.main()
