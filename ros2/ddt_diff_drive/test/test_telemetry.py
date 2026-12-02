"""Outage detection of BridgeTelemetry without ROS or hardware."""

import os
import select
import struct
import time
import unittest
from unittest import mock

from ddt_diff_drive.ddt_bridge import TYPE_FEEDBACK, Feedback, encode_frame
from ddt_diff_drive.diff_drive_node import LoggingBridge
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


class LoggingBridgeOutageTest(unittest.TestCase):
    """The poll time that telemetry sees is the time the wait for the port returned."""

    STALL_S = 0.15  # Longer than OUTAGE_GAP_S, as a stalled ~/enable service call.

    def setUp(self):
        self.master_fd, slave_fd = os.openpty()
        self.addCleanup(os.close, self.master_fd)
        self.addCleanup(os.close, slave_fd)
        self.telemetry = BridgeTelemetry(OUTAGE_GAP_S)
        self.bridge = LoggingBridge(os.ttyname(slave_fd), mock.Mock(), self.telemetry, mock.Mock())
        self.addCleanup(self.bridge.close)

    def write_feedback(self) -> None:
        payload = struct.pack("<BhhHBB", 1, 0, 0, 0, 0, 2)
        os.write(self.master_fd, encode_frame(TYPE_FEEDBACK, payload))

    def poll_with_feedback(self) -> None:
        self.write_feedback()
        self.bridge.poll(POLL_PERIOD_S)

    def test_stall_inside_the_wait_is_not_an_outage(self):
        self.poll_with_feedback()
        self.poll_with_feedback()
        real_select = select.select

        def stalling_select(*arguments):
            time.sleep(self.STALL_S)  # The frames pile up while the node does not run.
            self.write_feedback()
            return real_select(*arguments)

        with mock.patch.object(select, "select", stalling_select):
            self.bridge.poll(POLL_PERIOD_S)
        self.assertIsNone(self.telemetry.last_outage_ended_at)

    def test_silence_while_polling_is_an_outage(self):
        self.poll_with_feedback()
        self.poll_with_feedback()
        silence_ends_at = time.monotonic() + self.STALL_S
        while time.monotonic() < silence_ends_at:
            self.bridge.poll(POLL_PERIOD_S)
        self.poll_with_feedback()
        self.assertIsNotNone(self.telemetry.last_outage_ended_at)


if __name__ == "__main__":
    unittest.main()
