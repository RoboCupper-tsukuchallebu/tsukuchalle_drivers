"""Outage detection of BridgeTelemetry without ROS or hardware."""

import unittest

from ddt_diff_drive.ddt_bridge import Feedback
from ddt_diff_drive.telemetry import BridgeTelemetry

OUTAGE_GAP_S = 0.1
POLL_PERIOD_S = 0.02


def feedback(motor_id: int = 1) -> Feedback:
    return Feedback(motor_id, 0, 0.0, 0.0, fault=0, mode=2)


class OutageTest(unittest.TestCase):
    def setUp(self):
        self.telemetry = BridgeTelemetry(OUTAGE_GAP_S)
        self.telemetry.note_poll(0.0)
        self.telemetry.record(feedback(), 0.0)

    def poll_every_period_until(self, end_s: float) -> None:
        polled_at = POLL_PERIOD_S
        while polled_at < end_s:
            self.telemetry.note_poll(polled_at)
            polled_at += POLL_PERIOD_S

    def test_silence_seen_by_regular_polls_is_an_outage(self):
        self.poll_every_period_until(0.12)
        self.telemetry.note_poll(0.12)
        self.telemetry.record(feedback(), 0.12)
        self.assertEqual(self.telemetry.last_outage_ended_at, 0.12)

    def test_short_silence_is_not_an_outage(self):
        self.poll_every_period_until(0.08)
        self.telemetry.note_poll(0.08)
        self.telemetry.record(feedback(), 0.08)
        self.assertIsNone(self.telemetry.last_outage_ended_at)

    def test_stalled_reader_is_not_an_outage(self):
        self.telemetry.note_poll(0.15)  # One poll after a stall reads the frames that piled up.
        self.telemetry.record(feedback(), 0.15)
        self.assertIsNone(self.telemetry.last_outage_ended_at)

    def test_new_port_does_not_count_the_time_since_the_old_one(self):
        self.poll_every_period_until(0.5)
        self.telemetry.reset_outage_tracking()
        self.telemetry.note_poll(0.5)
        self.telemetry.note_poll(0.52)
        self.telemetry.record(feedback(), 0.52)
        self.assertIsNone(self.telemetry.last_outage_ended_at)


if __name__ == "__main__":
    unittest.main()
