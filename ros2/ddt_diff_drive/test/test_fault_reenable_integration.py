"""Automatic re-enable after a firmware stop, retried without end, and resuming the latest command.

Issue #48. Runs the real node against the pseudo-terminal firmware of test_node_integration.
"""

import time
import unittest
from unittest import mock

from diagnostic_msgs.msg import DiagnosticArray
from rclpy.parameter import Parameter

from ddt_diff_drive.reenable_diagnostics import REENABLE_DIAGNOSTIC_NAME
from test_node_integration import (
    BACK_BUTTON,
    FEEDBACK_SILENCE_S,
    MORE_THAN_THE_OLD_LIMIT,
    REENABLE_DELAY_S,
    REENABLE_TIMING_MARGIN_S,
    STATE_ACTIVE,
    STATE_DISABLED,
    STATUS_PERIOD_S,
    STICK_Y_AXIS,
    STOP_REASON_FEEDBACK_LOST,
    STOP_REASON_MOTOR_FAULT,
    NodeTestBase,
    forward_twist,
)

FAULT_CODE = 0x1E  # Overheat 1 in the motor's table; any non-zero code stops the firmware.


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
    def test_reenables_once_the_fault_clears(self):
        self.enable_by_pad()
        self.fault_stop()
        self.clear_fault()
        self.wait_for_enable_count(2, timeout_s=1.0)
        self.assertEqual(self.firmware.enable_count, 2)
        self.wait_for_active()
        self.assertEqual(self.node._stop_reenable_count, 1)
        self.assertIn("stop_reenables=1", self.node._describe_state())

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


class RetryForeverTest(FaultTestBase):
    """Issue #48 (user decision 2026-12-04): never give up, never wait longer."""

    def test_keeps_trying_after_many_failed_attempts(self):
        self.enable_by_pad()
        self.fault_stop()
        self.firmware.arming_failures_remaining = MORE_THAN_THE_OLD_LIMIT
        self.clear_fault()
        self.wait_for_enable_count(MORE_THAN_THE_OLD_LIMIT + 2, timeout_s=15.0)
        self.wait_for_active()
        self.assertTrue(self.node._is_enable_intended)
        # The wait does not grow: every ENABLE follows the DISABLED before it closely.
        failed_at = self.firmware.disabled_times[-MORE_THAN_THE_OLD_LIMIT:]
        retried_at = self.firmware.enable_times[-MORE_THAN_THE_OLD_LIMIT:]
        delays = [retry - failure for failure, retry in zip(failed_at, retried_at)]
        self.assertLessEqual(max(delays), STATUS_PERIOD_S + REENABLE_DELAY_S
                             + REENABLE_TIMING_MARGIN_S)

    def test_keeps_trying_after_many_quick_refaults(self):
        # The old rule gave up after 5 quick re-faults.
        self.enable_by_pad()
        for expected_enable_count in range(2, 9):
            with self.subTest(expected_enable_count):
                self.fault_stop()
                self.clear_fault()
                self.wait_for_enable_count(expected_enable_count)
                self.wait_for_active()
        self.assertEqual(self.node._stop_reenable_count, 7)

    def test_reenables_within_a_status_period_after_the_fault_clears(self):
        self.enable_by_pad()
        self.fault_stop()
        self.release_all(0.3)
        self.clear_fault()
        cleared_at = time.monotonic()
        self.wait_for_enable_count(2)
        # The node sees the cleared fault at the next feedback (10 ms) and sends at the next tick.
        self.assertLess(self.firmware.enable_times[-1] - cleared_at, REENABLE_DELAY_S
                        + REENABLE_TIMING_MARGIN_S)

    def test_person_enable_starts_the_count_in_a_row_again(self):
        self.enable_by_pad()
        self.fault_stop()
        self.firmware.arming_failures_remaining = 2
        self.clear_fault()
        self.wait_for_enable_count(3, timeout_s=3.0)
        self.assertGreaterEqual(self.node._stop_reenable_attempts_in_a_row, 2)
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.5)
        self.enable_by_pad()
        self.assertEqual(self.node._stop_reenable_attempts_in_a_row, 0)

    def test_attempt_count_reaches_diagnostics(self):
        received = []
        self.client_node.create_subscription(DiagnosticArray, "/diagnostics",
                                             received.append, 10)
        self.enable_by_pad()
        self.fault_stop()
        self.firmware.arming_failures_remaining = 2
        self.clear_fault()
        self.wait_for_enable_count(3, timeout_s=3.0)
        self.release_all(1.2)  # At least one periodic message.
        statuses = [status for message in received for status in message.status
                    if status.name == REENABLE_DIAGNOSTIC_NAME]
        self.assertTrue(statuses)
        values = [{item.key: item.value for item in status.values} for status in statuses]
        attempts_in_a_row = [int(value["attempts in a row"]) for value in values]
        self.assertGreaterEqual(max(attempts_in_a_row), 2)
        self.assertGreaterEqual(int(values[-1]["attempts since start"]), 3)
        self.assertIn("motor 2 fault 0x1E", " ".join(value["last fault codes"]
                                                     for value in values))


class ReenableAcrossDisconnectTest(FaultTestBase):
    """A lost USB link does not end the automatic re-enable (Issue #48, user decision 2026-12-04).

    The board keeps running and comes back still reporting why it stopped.
    """

    def replug_keeping_the_fault_stop(self) -> None:
        self.firmware.disconnect()
        self.release_all(0.3)
        self.firmware.reconnect(STOP_REASON_MOTOR_FAULT)
        self.firmware.start_feedback(1, 0)
        self.firmware.start_feedback(2, 0, fault=FAULT_CODE)

    def test_motor_fault_stop_is_undone_after_a_replug_once_the_fault_clears(self):
        self.enable_by_pad()
        self.fault_stop()
        self.release_all(0.15)
        self.replug_keeping_the_fault_stop()
        self.release_all(1.5)
        self.assertEqual(self.firmware.enable_count, 1)  # Not while the motor reports the fault.
        self.clear_fault()
        self.wait_for_enable_count(2)
        self.wait_for_active()
        self.assertEqual(self.node._stop_reenable_count, 1)

    def test_power_loss_parameter_does_not_decide_a_motor_fault_stop_across_a_replug(self):
        self.set_parameter("auto_reenable_after_power_loss", False)
        self.enable_by_pad()
        self.fault_stop()
        self.release_all(0.15)
        self.replug_keeping_the_fault_stop()
        self.clear_fault()
        self.wait_for_enable_count(2, timeout_s=4.0)
        self.wait_for_active()

    def test_back_while_unplugged_still_ends_it(self):
        self.enable_by_pad()
        self.fault_stop()
        self.release_all(0.15)
        self.firmware.disconnect()
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.3)
        self.firmware.reconnect(STOP_REASON_MOTOR_FAULT)
        self.power_on()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_parameter_off_is_still_respected_across_a_replug(self):
        self.set_parameter("auto_reenable_after_motor_fault", False)
        self.enable_by_pad()
        self.fault_stop()
        self.release_all(0.15)
        self.replug_keeping_the_fault_stop()
        self.clear_fault()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertEqual(self.firmware.state, STATE_DISABLED)


class ReenableAfterABoardResetTest(FaultTestBase):
    """The board is powered over USB, so unplugging it resets it (review of PR #50).

    It comes back DISABLED with no stop reason; the node keeps the reason it saw before the loss.
    Since the board no longer tells why it stopped, the pad must be at rest as after any replug.
    """

    def replug_a_reset_board_with_the_fault(self) -> None:
        self.firmware.disconnect()
        self.release_all(0.3)
        self.firmware.reconnect()
        self.firmware.start_feedback(1, 0)
        self.firmware.start_feedback(2, 0, fault=FAULT_CODE)

    def stop_for_a_fault_and_replug(self) -> None:
        self.enable_by_pad()
        self.fault_stop()
        self.release_all(0.15)
        self.replug_a_reset_board_with_the_fault()

    def test_motor_fault_stop_is_undone_once_the_fault_clears(self):
        self.stop_for_a_fault_and_replug()
        self.release_all(1.5)
        self.assertEqual(self.firmware.enable_count, 1)  # Not while the motor reports the fault.
        report = self.node._reenable_report()
        self.assertTrue(report.is_retrying)
        self.assertEqual(report.stop_reason, "motor fault")
        self.clear_fault()
        self.wait_for_enable_count(2)
        self.wait_for_active()
        self.assertEqual(self.node._stop_reenable_count, 1)

    def test_waits_for_the_pad_to_be_at_rest(self):
        self.stop_for_a_fault_and_replug()
        self.clear_fault()
        self.press(1.5, axes={STICK_Y_AXIS: 0.5})
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertTrue(self.node._reenable_report().is_retrying)
        self.wait_for_enable_count(2)
        self.wait_for_active()

    def test_power_loss_parameter_does_not_decide_it(self):
        self.set_parameter("auto_reenable_after_power_loss", False)
        self.stop_for_a_fault_and_replug()
        self.clear_fault()
        self.wait_for_enable_count(2, timeout_s=4.0)
        self.wait_for_active()

    def test_motor_fault_parameter_off_keeps_the_motors_stopped(self):
        self.set_parameter("auto_reenable_after_motor_fault", False)
        self.stop_for_a_fault_and_replug()
        self.clear_fault()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_back_while_unplugged_still_ends_it(self):
        self.enable_by_pad()
        self.fault_stop()
        self.release_all(0.15)
        self.firmware.disconnect()
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.3)
        self.firmware.reconnect()
        self.power_on()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_back_after_the_replug_still_ends_it(self):
        self.stop_for_a_fault_and_replug()
        self.release_all(1.0)
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.2)
        self.clear_fault()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertFalse(self.node._reenable_report().is_retrying)

    def test_a_second_replug_keeps_the_reason(self):
        self.stop_for_a_fault_and_replug()
        self.release_all(1.0)
        self.replug_a_reset_board_with_the_fault()
        self.release_all(1.5)
        self.assertEqual(self.firmware.enable_count, 1)
        self.clear_fault()
        self.wait_for_enable_count(2)
        self.wait_for_active()


class ParameterIndependenceTest(FaultTestBase):
    """Turning one parameter on forgets an old enable only for the stop reasons it covers."""

    def test_turning_the_power_loss_parameter_on_keeps_a_motor_fault_retry(self):
        self.set_parameter("auto_reenable_after_power_loss", False)
        self.enable_by_pad()
        self.fault_stop()
        self.release_all(0.2)
        self.set_parameter("auto_reenable_after_power_loss", True)
        self.clear_fault()
        self.wait_for_enable_count(2)
        self.wait_for_active()

    def test_turning_the_motor_fault_parameter_on_still_forgets_an_old_fault_stop(self):
        self.set_parameter("auto_reenable_after_motor_fault", False)
        self.enable_by_pad()
        self.fault_stop()
        self.release_all(0.2)
        self.set_parameter("auto_reenable_after_motor_fault", True)
        self.clear_fault()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertEqual(self.firmware.state, STATE_DISABLED)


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

    def test_command_older_than_half_a_second_is_not_resumed_with_a_long_timeout(self):
        # command_timeout_s of 2 s must not stretch the 0.5 s of the resume.
        self.set_parameter("command_timeout_s", 2.0)
        self.enable_by_pad()
        self.power_off()
        self.spin_for(0.02, forward_twist())
        self.release_all(0.7)
        self.firmware.velocities.clear()
        self.power_on()
        self.wait_for_enable_count(2)
        self.wait_for_active()
        self.release_all(0.4)
        self.assertTrue(self.firmware.velocities)
        self.assertEqual(set(self.firmware.velocities), {(0, 0)})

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
