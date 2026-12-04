"""Automatic re-enable after a motor fault and resuming the latest command (Issue #48).

Runs the real node against the pseudo-terminal firmware of test_node_integration.
"""

import time
import unittest
from unittest import mock

from rclpy.parameter import Parameter

from ddt_diff_drive import diff_drive_node
from ddt_diff_drive.fault_reenable import FaultReenablePolicy
from test_node_integration import (
    BACK_BUTTON,
    STATE_ACTIVE,
    STATE_DISABLED,
    STOP_REASON_FEEDBACK_LOST,
    STOP_REASON_MOTOR_FAULT,
    FEEDBACK_SILENCE_S,
    NodeTestBase,
    forward_twist,
)

FAULT_CODE = 0x1E  # Overheat 1 in the motor's table; any non-zero code stops the firmware.
DELAY_MARGIN_S = 0.1
# Short numbers so that the back-off and the give-up fit in a test. Same shape as the real ones.
SHORT_POLICY = FaultReenablePolicy(first_delay_s=0.3, max_delay_s=0.6, quick_refault_s=1.5,
                                   refault_window_s=600.0, max_quick_refaults=3)


class FaultTestBase(NodeTestBase):
    def setUp(self):
        super().setUp()
        self.power_on()

    def power_on(self) -> None:
        for motor_id in (1, 2):
            self.firmware.start_feedback(motor_id, 0)

    def fault_stop(self, code: int = FAULT_CODE) -> float:
        """Motor 2 reports a fault and the firmware stops for it. Returns the time of the stop."""
        self.firmware.start_feedback(2, 0, fault=code)
        self.release_all(0.05)
        self.firmware.set_state(STATE_DISABLED, STOP_REASON_MOTOR_FAULT)
        return time.monotonic()

    def clear_fault(self) -> None:
        self.firmware.start_feedback(2, 0)

    def wait_for_enable_count(self, expected: int, timeout_s: float = 3.0) -> None:
        deadline = time.monotonic() + timeout_s
        while self.firmware.enable_count < expected and time.monotonic() < deadline:
            self.release_all(0.02)

    def wait_for_active(self, timeout_s: float = 1.0) -> None:
        # Until the node has seen ACTIVE as well: STATUS comes at 10 Hz.
        deadline = time.monotonic() + timeout_s
        while ((self.firmware.state != STATE_ACTIVE or self.node._firmware_state != STATE_ACTIVE)
               and time.monotonic() < deadline):
            self.release_all(0.02)
        self.assertEqual(self.firmware.state, STATE_ACTIVE)
        self.assertEqual(self.node._firmware_state, STATE_ACTIVE)


class MotorFaultReenableTest(FaultTestBase):
    def test_reenables_after_the_first_delay_once_the_fault_clears(self):
        self.enable_by_pad()
        stopped_at = self.fault_stop()
        self.clear_fault()
        self.release_all(0.6)
        self.assertEqual(self.firmware.enable_count, 1)  # Still inside the 1 s wait.
        self.wait_for_enable_count(2)
        self.assertGreaterEqual(self.firmware.enable_times[-1] - stopped_at, 1.0 - DELAY_MARGIN_S)
        self.wait_for_active()
        self.assertEqual(self.node._fault_reenable_count, 1)
        self.assertIn("fault_reenables=1", self.node._describe_state())

    def test_waits_while_a_motor_still_reports_the_fault(self):
        self.enable_by_pad()
        self.fault_stop()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.clear_fault()
        self.wait_for_enable_count(2, timeout_s=1.0)
        self.assertEqual(self.firmware.enable_count, 2)

    def test_back_after_the_fault_prevents_the_reenable(self):
        self.enable_by_pad()
        self.fault_stop()
        self.press(0.1, [BACK_BUTTON])
        self.clear_fault()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_disable_service_after_the_fault_prevents_the_reenable(self):
        self.enable_by_pad()
        self.fault_stop()
        self.assertTrue(self.call_enable(False).success)
        self.clear_fault()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)

    def test_never_enabled_node_does_not_enable_after_a_fault(self):
        self.fault_stop()
        self.clear_fault()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 0)

    def test_parameter_off_keeps_the_motors_stopped(self):
        self.set_parameter("auto_reenable_after_motor_fault", False)
        self.enable_by_pad()
        self.fault_stop()
        self.clear_fault()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_rejects_a_non_bool_parameter(self):
        results = self.node.set_parameters(
            [Parameter("auto_reenable_after_motor_fault", value=1)])
        self.assertFalse(results[0].successful)

    def test_logs_the_fault_code_at_every_stop(self):
        logger = mock.MagicMock()  # Not wrapping: rclpy ties throttling to the call site.
        with mock.patch.object(self.node, "get_logger", return_value=logger):
            self.enable_by_pad()
            self.fault_stop(FAULT_CODE)
            self.clear_fault()
            self.release_all(0.2)
        messages = [str(call.args[0]) for call in logger.error.call_args_list
                    + logger.warn.call_args_list + logger.warning.call_args_list if call.args]
        stop_messages = [message for message in messages if "motor fault" in message]
        self.assertTrue(stop_messages, messages)
        self.assertIn("0x1E", stop_messages[0])


class MotorFaultBackOffTest(FaultTestBase):
    def setUp(self):
        patcher = mock.patch.object(diff_drive_node, "MOTOR_FAULT_REENABLE_POLICY", SHORT_POLICY)
        patcher.start()
        self.addCleanup(patcher.stop)
        super().setUp()

    def refault_after_reenable(self, expected_enable_count: int) -> float:
        self.clear_fault()
        self.wait_for_enable_count(expected_enable_count)
        enabled_at = self.firmware.enable_times[-1]
        self.wait_for_active()
        self.fault_stop()  # Well inside quick_refault_s.
        return enabled_at

    def test_waits_longer_after_each_quick_refault_then_gives_up(self):
        self.enable_by_pad()
        stopped_at = self.fault_stop()
        waits = []
        for expected_enable_count in (2, 3, 4):
            enabled_at = self.refault_after_reenable(expected_enable_count)
            waits.append(enabled_at - stopped_at)
            stopped_at = time.monotonic()
        # 0.3 (first), 0.6 (after one quick re-fault), 0.6 (capped); the third quick re-fault
        # gives up.
        self.assertGreaterEqual(waits[0], 0.3 - DELAY_MARGIN_S)
        self.assertGreaterEqual(waits[1], 0.6 - DELAY_MARGIN_S)
        self.assertGreaterEqual(waits[2], 0.6 - DELAY_MARGIN_S)
        self.clear_fault()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 4)
        self.assertEqual(self.firmware.state, STATE_DISABLED)
        self.assertFalse(self.node._is_enable_intended)

    def test_person_enable_after_giving_up_starts_afresh(self):
        self.enable_by_pad()
        self.fault_stop()
        for expected_enable_count in (2, 3, 4):
            self.refault_after_reenable(expected_enable_count)
        self.clear_fault()
        self.release_all(1.0)
        self.assertEqual(self.firmware.enable_count, 4)
        self.enable_by_pad()
        self.fault_stop()
        self.clear_fault()
        self.wait_for_enable_count(6, timeout_s=1.5)
        self.assertEqual(self.firmware.enable_count, 6)

    def test_enable_service_while_active_does_not_reset_the_count(self):
        # Something that calls ~/enable true again and again must not lift the give-up.
        self.enable_by_pad()
        self.fault_stop()
        self.refault_after_reenable(2)
        self.clear_fault()
        self.wait_for_enable_count(3)
        self.wait_for_active()
        self.assertTrue(self.call_enable(True).success)
        self.assertEqual(self.firmware.enable_count, 3)  # ACTIVE: no ENABLE was sent.
        self.fault_stop()
        self.refault_after_reenable(4)
        self.clear_fault()
        self.release_all(1.5)
        self.assertEqual(self.firmware.enable_count, 4)
        self.assertFalse(self.node._is_enable_intended)

    def test_long_active_run_starts_the_count_again(self):
        self.enable_by_pad()
        self.fault_stop()
        self.refault_after_reenable(2)
        self.clear_fault()
        self.wait_for_enable_count(3)
        self.wait_for_active()
        self.release_all(SHORT_POLICY.quick_refault_s + 0.2)
        stopped_at = self.fault_stop()
        self.clear_fault()
        self.wait_for_enable_count(4)
        wait_s = self.firmware.enable_times[-1] - stopped_at
        self.assertLess(wait_s, SHORT_POLICY.max_delay_s - DELAY_MARGIN_S)

    def test_attempt_that_times_out_is_retried_with_a_longer_wait(self):
        self.enable_by_pad()
        self.fault_stop()
        self.clear_fault()
        self.firmware.arming_failures_remaining = 1
        self.wait_for_enable_count(2)
        self.wait_for_enable_count(3, timeout_s=4.0)
        self.wait_for_active()
        self.assertEqual(self.firmware.enable_count, 3)


class ResumeLatestCommandTest(FaultTestBase):
    """After an automatic re-enable, a fresh command is followed from zero (Issue #48)."""

    def power_off(self) -> None:
        for motor_id in (1, 2):
            self.firmware.stop_feedback(motor_id)
        self.release_all(FEEDBACK_SILENCE_S)
        self.firmware.set_state(STATE_DISABLED, STOP_REASON_FEEDBACK_LOST)

    def assert_ramps_from_zero_toward_the_command(self) -> None:
        speeds = [first for first, _ in self.firmware.velocities]
        self.assertTrue(speeds)
        self.assertLessEqual(abs(speeds[0]), 4)
        self.assertGreater(max(speeds), 10)
        steps = [abs(after - before) for before, after in zip(speeds, speeds[1:])]
        self.assertLessEqual(max(steps), 5)  # 100 rpm/s at 50 Hz is 2 rpm a step.

    def test_power_loss_reenable_follows_a_command_sent_during_arming(self):
        self.enable_by_pad()
        self.power_off()
        self.power_on()
        self.wait_for_enable_count(2)
        self.firmware.velocities.clear()
        self.spin_for(0.02, forward_twist())  # One command, then silence.
        self.release_all(0.5)
        self.assert_ramps_from_zero_toward_the_command()

    def test_motor_fault_reenable_follows_a_command_sent_during_arming(self):
        self.enable_by_pad()
        self.fault_stop()
        self.clear_fault()
        self.wait_for_enable_count(2)
        self.firmware.velocities.clear()
        self.spin_for(0.02, forward_twist())
        self.release_all(0.5)
        self.assert_ramps_from_zero_toward_the_command()

    def test_command_older_than_half_a_second_is_not_resumed(self):
        self.enable_by_pad()
        self.power_off()
        self.spin_for(0.02, forward_twist())
        self.release_all(0.6)
        self.firmware.velocities.clear()
        self.power_on()
        self.wait_for_enable_count(2)
        self.wait_for_active()
        self.release_all(0.4)
        self.assertTrue(self.firmware.velocities)
        self.assertEqual(set(self.firmware.velocities), {(0, 0)})

    def test_person_enable_still_drops_a_command_sent_while_disabled(self):
        self.spin_for(0.05, forward_twist())
        self.assertTrue(self.call_enable(True).success)
        self.release_all(0.3)
        self.assertTrue(self.firmware.velocities)
        self.assertEqual(set(self.firmware.velocities), {(0, 0)})


if __name__ == "__main__":
    unittest.main()
