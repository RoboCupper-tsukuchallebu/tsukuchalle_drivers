"""Runs the real node against a pseudo-terminal that plays the firmware's role."""

import math
import os
import pty
import shutil
import struct
import tempfile
import threading
import time
import tty
import unittest
from unittest import mock

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState, Joy
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage

from ddt_diff_drive.ddt_bridge import (
    STATE_ACTIVE,
    STATE_DISABLED,
    TYPE_DISABLE,
    TYPE_ENABLE,
    TYPE_FEEDBACK,
    TYPE_SET_VELOCITY,
    TYPE_STATUS,
    decode_frames,
    encode_frame,
)
from ddt_diff_drive import diff_drive_node
from ddt_diff_drive.diff_drive_node import (
    JOY_STALE_S,
    STATE_WAIT_S,
    DiffDriveNode,
)


STATE_ARMING = 1
STATE_STOPPING = 3
STATUS_PERIOD_S = 0.1
ARMING_DELAY_S = 0.15
FEEDBACK_PERIOD_S = 0.01  # Per motor, as the firmware reports.
STOPPING_DELAY_S = 0.2
ARMING_TIMEOUT_S = 0.5  # As the firmware's ARMING_TIMEOUT_MS.
STOP_REASON_FEEDBACK_LOST = 3
STOP_REASON_MOTOR_FAULT = 4
STOP_REASON_ARMING_TIMEOUT = 5
STOP_REASON_CAN_TRANSMIT_FAILED = 6
STOP_REASON_MODE_LOST = 7
MOTOR_FAULT_CODE = 0x01
FEEDBACK_SILENCE_S = 0.35  # Longer than the firmware's 100 ms feedback timeout.
# Issue #48: the node sends the next automatic ENABLE within this long after it sees DISABLED.
# It sees DISABLED at the next STATUS (10 Hz), so the bound from the firmware's DISABLED is the sum.
REENABLE_DELAY_S = 0.1
REENABLE_TIMING_MARGIN_S = 0.1
MORE_THAN_THE_OLD_LIMIT = 12  # The power-loss path used to give up after 10 failed attempts.
JOY_PERIOD_S = 0.05  # joy_node's autorepeat_rate of 20 Hz.
START_BUTTON = 7
BACK_BUTTON = 6
DEADMAN_BUTTON = 0
STICK_Y_AXIS = 1
BUTTON_COUNT = 11
AXIS_COUNT = 8


class FakeFirmware:
    """Mimics the firmware's delayed transitions and its 10 Hz STATUS from its own thread.

    A thread is required because the node's enable service blocks until the state changes.
    The node opens a symlink, like /dev/serial/by-id: disconnect() removes it and closes the
    pty, reconnect() makes a new pty (a rebooted board, DISABLED) and points the symlink at it.
    """

    def __init__(self):
        self._link_directory = tempfile.mkdtemp()
        self.device_path = os.path.join(self._link_directory, "by-id-board")
        self._lock = threading.RLock()
        self.state = STATE_DISABLED
        self.stop_reason = 0
        self.velocities = []
        self.rejected_velocity_count = 0
        self.enable_count = 0
        self.disable_count = 0
        self.ignored_enable = False  # Simulates an ENABLE that never reaches ACTIVE.
        self.arming_failures_remaining = 0  # ENABLEs that end in DISABLED, arming timeout.
        self.arming_failure_stop_reason = STOP_REASON_ARMING_TIMEOUT
        self.enable_times = []  # time.monotonic() of every ENABLE received.
        self.disabled_times = []  # time.monotonic() of every entry into DISABLED.
        self.frames_to_drop = 0  # Simulates DISABLE frames that are lost.
        self.is_status_sent = True  # False simulates a board that opens but stays silent.
        self._buffer = bytearray()
        self._pending = None
        self._last_status_time = 0.0
        self._feedbacks = {}  # motor id -> (rpm, current_raw, fault, mode)
        self._last_feedback_times = {}
        self._open_pty()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _open_pty(self) -> None:
        self.controller_fd, self._device_fd = pty.openpty()
        tty.setraw(self.controller_fd)
        os.set_blocking(self.controller_fd, False)
        temporary_link = self.device_path + ".new"
        os.symlink(os.ttyname(self._device_fd), temporary_link)
        os.replace(temporary_link, self.device_path)

    def disconnect(self) -> None:
        with self._lock:
            if self.controller_fd is None:
                return
            os.unlink(self.device_path)
            self._feedbacks.clear()  # A board that is gone reports nothing; start_feedback again.
            os.close(self.controller_fd)
            os.close(self._device_fd)
            self.controller_fd = None
            self._pending = None

    def reconnect(self, stop_reason: int = 0) -> None:
        # stop_reason other than 0: a board that kept running and still reports why it stopped.
        with self._lock:
            self.state = STATE_DISABLED
            self.stop_reason = stop_reason
            self._buffer.clear()
            self._open_pty()

    def _run(self) -> None:
        while not self._stop.wait(0.001):
            with self._lock:
                if self.controller_fd is not None:
                    self._run_once()

    def _run_once(self) -> None:
        self._service()
        now = time.monotonic()
        if self._pending and now >= self._pending[0]:
            self.state = self._pending[1]
            if self._pending[2] is not None:
                self.stop_reason = self._pending[2]
            if self.state == STATE_DISABLED:
                self.disabled_times.append(now)
            self._pending = None
        self._send_feedbacks(now)
        if self.is_status_sent and now - self._last_status_time >= STATUS_PERIOD_S:
            self._last_status_time = now
            os.write(self.controller_fd, encode_frame(TYPE_STATUS, bytes([self.state, self.stop_reason])))

    def start_feedback(self, motor_id: int, rpm: int, current_raw: int = 0, fault: int = 0,
                       mode: int = 0x02) -> None:
        with self._lock:
            self._feedbacks[motor_id] = (rpm, current_raw, fault, mode)

    def stop_feedback(self, motor_id: int) -> None:
        with self._lock:
            self._feedbacks.pop(motor_id, None)

    def _send_feedbacks(self, now: float) -> None:
        for motor_id, (rpm, current_raw, fault, mode) in list(self._feedbacks.items()):
            if now - self._last_feedback_times.get(motor_id, 0.0) < FEEDBACK_PERIOD_S:
                continue
            self._last_feedback_times[motor_id] = now
            payload = struct.pack("<BhhHBB", motor_id, rpm, current_raw, 0, fault, mode)
            try:
                os.write(self.controller_fd, encode_frame(TYPE_FEEDBACK, payload))
            except BlockingIOError:
                pass  # The node is not reading right now; a real board would drop it as well.

    def set_state(self, state: int, stop_reason: int = 0) -> None:
        self.state = state
        self.stop_reason = stop_reason
        self._pending = None
        if state == STATE_DISABLED:
            self.disabled_times.append(time.monotonic())
        os.write(self.controller_fd, encode_frame(TYPE_STATUS, bytes([state, stop_reason])))

    def _is_any_motor_faulted(self) -> bool:
        return any(fault != 0 for _, _, fault, _ in self._feedbacks.values())

    def _service(self) -> None:
        try:
            self._buffer += os.read(self.controller_fd, 4096)
        except BlockingIOError:
            return
        for message_type, payload in decode_frames(self._buffer):
            # Transitions follow firmware/src/bridge_controller.cpp: ENABLE is accepted only in
            # DISABLED with no motor reporting a fault, and a refused one leaves the stop reason
            # as it was; DISABLE in ARMING or ACTIVE goes through STOPPING to DISABLED.
            if message_type == TYPE_ENABLE:
                self.enable_count += 1
                self.enable_times.append(time.monotonic())
                if (self.state == STATE_DISABLED and not self.ignored_enable
                        and not self._is_any_motor_faulted()):
                    self.state = STATE_ARMING
                    self.stop_reason = 0
                    if self.arming_failures_remaining > 0:
                        self.arming_failures_remaining -= 1
                        self._pending = (time.monotonic() + ARMING_TIMEOUT_S, STATE_DISABLED,
                                         self.arming_failure_stop_reason)
                    else:
                        self._pending = (time.monotonic() + ARMING_DELAY_S, STATE_ACTIVE, None)
            elif message_type == TYPE_DISABLE:
                self.disable_count += 1
                if self.frames_to_drop > 0:
                    self.frames_to_drop -= 1
                elif self.state in (STATE_ARMING, STATE_ACTIVE):
                    self.state = STATE_STOPPING
                    self._pending = (time.monotonic() + STOPPING_DELAY_S, STATE_DISABLED, None)
            elif message_type == TYPE_SET_VELOCITY and self.state == STATE_ACTIVE:
                self.velocities.append(struct.unpack("<hh", payload))
            elif message_type == TYPE_SET_VELOCITY:
                self.rejected_velocity_count += 1

    def close(self) -> None:
        self._stop.set()
        self._thread.join()
        self.disconnect()
        shutil.rmtree(self._link_directory)


class NodeTestBase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()

    def setUp(self):
        self.firmware = FakeFirmware()
        self.node = DiffDriveNode([Parameter("port", value=self.firmware.device_path)])
        self.client_node = rclpy.create_node("test_client")
        self.publisher = self.client_node.create_publisher(Twist, "cmd_vel", 10)
        self.joy_publisher = self.client_node.create_publisher(Joy, "joy", 10)
        self.enable_client = self.client_node.create_client(SetBool, "diff_drive_node/enable")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.executor.add_node(self.client_node)
        self.addCleanup(self._tear_down)
        deadline = time.monotonic() + 5.0
        while (self.publisher.get_subscription_count() == 0
               or self.joy_publisher.get_subscription_count() == 0) and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.01)
        self.assertEqual(self.publisher.get_subscription_count(), 1)
        self.assertEqual(self.joy_publisher.get_subscription_count(), 1)

    def _tear_down(self):
        self.executor.shutdown()
        self.client_node.destroy_node()
        self.node.close()
        self.node.destroy_node()
        self.firmware.close()

    def spin_for(self, seconds: float, publish: Twist | None = None,
                 joy: Joy | None = None) -> None:
        deadline = time.monotonic() + seconds
        next_joy_time = 0.0
        while time.monotonic() < deadline:
            if publish is not None:
                self.publisher.publish(publish)
            if joy is not None and time.monotonic() >= next_joy_time:
                self.joy_publisher.publish(joy)
                next_joy_time = time.monotonic() + JOY_PERIOD_S
            self.executor.spin_once(timeout_sec=0.005)

    def press(self, seconds: float, buttons=(), axes=None, publish: Twist | None = None) -> None:
        self.spin_for(seconds, publish, make_joy(buttons, axes))

    def release_all(self, seconds: float = 0.1) -> None:
        self.press(seconds)

    def enable_by_pad(self) -> None:
        self.release_all()
        self.press(0.1, [START_BUTTON])
        self.release_all(0.4)
        self.assertEqual(self.firmware.state, STATE_ACTIVE)

    def call_enable(self, is_enabled: bool) -> SetBool.Response:
        self.assertTrue(self.enable_client.wait_for_service(timeout_sec=5.0))
        future = self.enable_client.call_async(SetBool.Request(data=is_enabled))
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.005)
        self.assertTrue(future.done())
        return future.result()

    def set_parameter(self, name: str, value) -> None:
        self.assertTrue(self.node.set_parameters([Parameter(name, value=value)])[0].successful)


class DiffDriveNodeTest(NodeTestBase):
    def test_stays_silent_until_enabled(self):
        self.spin_for(0.3, forward_twist())
        self.assertEqual(self.firmware.velocities, [])

    def test_ramps_with_right_sign_inverted_after_enable(self):
        self.spin_for(0.15)
        self.assertTrue(self.call_enable(True).success)
        self.spin_for(0.5, forward_twist())
        first, second = self.firmware.velocities[-1]
        self.assertGreater(first, 10)
        self.assertLess(first, 100)
        self.assertEqual(second, -first)

    def test_stale_command_ramps_back_to_zero(self):
        self.assertTrue(self.call_enable(True).success)
        self.spin_for(0.4, forward_twist())
        self.assertGreater(self.firmware.velocities[-1][0], 0)
        self.spin_for(1.6)
        self.assertEqual(self.firmware.velocities[-1], (0, 0))

    def test_firmware_stop_blocks_commands_and_restart_begins_at_zero(self):
        self.assertTrue(self.call_enable(True).success)
        self.spin_for(0.4, forward_twist())
        self.firmware.set_state(STATE_DISABLED, 2)
        self.spin_for(0.05, forward_twist())
        self.firmware.velocities.clear()
        self.spin_for(0.1, forward_twist())
        self.assertEqual(self.firmware.velocities, [])
        self.assertTrue(self.call_enable(True).success)
        self.spin_for(0.03, forward_twist())
        self.assertLessEqual(abs(self.firmware.velocities[0][0]), 4)

    def test_repeated_enable_keeps_speed(self):
        self.assertTrue(self.call_enable(True).success)
        self.spin_for(0.4, forward_twist())
        speed_before = self.firmware.velocities[-1][0]
        self.assertTrue(self.call_enable(True).success)
        self.spin_for(0.03, forward_twist())
        self.assertGreaterEqual(self.firmware.velocities[-1][0], speed_before)
        self.assertEqual(self.firmware.enable_count, 1)

    def test_command_received_while_disabled_does_not_start_motors(self):
        self.spin_for(0.15, forward_twist())
        self.assertTrue(self.call_enable(True).success)
        self.spin_for(0.2)
        self.assertTrue(self.firmware.velocities)
        self.assertEqual(self.firmware.velocities[-1], (0, 0))

    def test_first_step_after_enable_respects_acceleration_limit(self):
        self.spin_for(0.15)
        self.assertTrue(self.call_enable(True).success)
        self.spin_for(0.1, forward_twist())
        steps = [abs(after[0] - before[0]) for before, after
                 in zip(self.firmware.velocities, self.firmware.velocities[1:])]
        self.assertLessEqual(abs(self.firmware.velocities[0][0]), 4)
        self.assertLessEqual(max(steps), 5)

    def test_gentle_acceleration_still_stops_quickly_on_command_loss(self):
        self.assertTrue(self.call_enable(True).success)
        self.spin_for(0.4, forward_twist())
        self.assertTrue(self.node.set_parameters(
            [Parameter("max_acceleration_rpm_per_s", value=5.0)])[0].successful)
        self.spin_for(1.0)
        self.assertEqual(self.firmware.velocities[-1], (0, 0))

    def test_rejects_unbounded_command_timeout(self):
        for seconds in (float("inf"), float("nan"), 0.0, 5.1):
            with self.subTest(seconds):
                results = self.node.set_parameters(
                    [Parameter("command_timeout_s", value=seconds)])
                self.assertFalse(results[0].successful)

    def test_rejects_wheel_assignment_change_while_enabled(self):
        self.assertTrue(self.call_enable(True).success)
        results = self.node.set_parameters([Parameter("left_sign", value=-1)])
        self.assertFalse(results[0].successful)

    def test_runtime_limit_applies(self):
        results = self.node.set_parameters([Parameter("max_wheel_rpm", value=5.0)])
        self.assertTrue(results[0].successful)
        self.assertTrue(self.call_enable(True).success)
        self.spin_for(0.5, forward_twist())
        self.assertEqual(self.firmware.velocities[-1], (5, -5))

    def test_rejects_unsafe_limit(self):
        results = self.node.set_parameters([Parameter("max_wheel_rpm", value=500.0)])
        self.assertFalse(results[0].successful)

    def test_disable_service_reports_disabled(self):
        self.assertTrue(self.call_enable(True).success)
        self.assertTrue(self.call_enable(False).success)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_idle_joy_does_not_enable(self):
        self.release_all(0.3)
        self.assertEqual(self.firmware.enable_count, 0)

    def test_start_button_enables_once_per_press(self):
        self.release_all()
        self.press(0.1, [START_BUTTON])
        self.press(0.4, [START_BUTTON])
        self.assertEqual(self.firmware.state, STATE_ACTIVE)
        self.assertEqual(self.firmware.enable_count, 1)

    def test_start_held_in_first_joy_message_does_not_enable(self):
        self.press(0.3, [START_BUTTON])
        self.assertEqual(self.firmware.enable_count, 0)
        self.release_all()
        self.press(0.4, [START_BUTTON])
        self.assertEqual(self.firmware.state, STATE_ACTIVE)

    def test_back_button_disables(self):
        self.enable_by_pad()
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.4)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_back_sends_no_velocity_to_a_stopping_firmware(self):
        self.enable_by_pad()
        self.firmware.rejected_velocity_count = 0
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.4)
        self.assertEqual(self.firmware.state, STATE_DISABLED)
        # SET_VELOCITY outside ACTIVE makes the firmware answer "invalid state".
        self.assertEqual(self.firmware.rejected_velocity_count, 0)

    def test_deadman_held_blocks_enable(self):
        self.release_all()
        self.press(0.3, [DEADMAN_BUTTON, START_BUTTON])
        self.assertEqual(self.firmware.enable_count, 0)

    def test_stick_away_from_center_blocks_enable_until_a_new_press(self):
        self.release_all()
        self.press(0.3, [START_BUTTON], {STICK_Y_AXIS: 0.5})
        self.assertEqual(self.firmware.enable_count, 0)
        self.press(0.3, [START_BUTTON])  # Centered now, but Start is still the same press.
        self.assertEqual(self.firmware.enable_count, 0)
        self.release_all()
        self.press(0.4, [START_BUTTON])
        self.assertEqual(self.firmware.state, STATE_ACTIVE)

    def test_start_and_back_together_do_not_enable(self):
        self.release_all()
        self.press(0.3, [BACK_BUTTON, START_BUTTON])
        self.assertEqual(self.firmware.enable_count, 0)

    def test_pad_enable_can_be_turned_off_but_disable_stays(self):
        self.assertTrue(self.node.set_parameters(
            [Parameter("joy_enable_button", value=-1)])[0].successful)
        self.release_all()
        self.press(0.3, [START_BUTTON])
        self.assertEqual(self.firmware.enable_count, 0)
        self.assertTrue(self.call_enable(True).success)
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.4)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_joy_with_too_few_buttons_is_ignored(self):
        self.release_all()
        self.spin_for(0.3, joy=Joy(buttons=[1, 1, 1]))
        self.assertEqual(self.firmware.enable_count, 0)

    def test_first_velocity_after_pad_enable_is_small(self):
        self.release_all()
        self.press(0.1, [START_BUTTON])
        self.press(0.5, publish=forward_twist())
        self.assertLessEqual(abs(self.firmware.velocities[0][0]), 4)

    def test_back_during_arming_wins(self):
        self.release_all()
        self.press(0.04, [START_BUTTON])
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.6)
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertEqual(self.firmware.state, STATE_DISABLED)
        # A blocking enable would let the firmware reach ACTIVE before Back is handled.
        self.assertEqual(self.firmware.velocities, [])
        self.spin_for(2.0, forward_twist())
        self.assertEqual(self.firmware.velocities, [])

    def test_lost_disable_during_arming_is_resent(self):
        self.release_all()
        self.press(0.04, [START_BUTTON])
        self.firmware.frames_to_drop = 1
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.1)
        self.spin_for(2.0, forward_twist())
        self.assertEqual(self.firmware.state, STATE_DISABLED)
        self.assertGreater(self.firmware.disable_count, 1)
        self.assertTrue(all(velocity == (0, 0) for velocity in self.firmware.velocities))

    def test_commands_stay_dropped_while_disable_is_unconfirmed(self):
        self.enable_by_pad()
        self.firmware.frames_to_drop = 1000
        self.press(0.1, [BACK_BUTTON])
        self.firmware.velocities.clear()
        self.spin_for(2.0, forward_twist())
        self.assertEqual(self.firmware.state, STATE_ACTIVE)
        self.assertTrue(all(velocity == (0, 0) for velocity in self.firmware.velocities))

    def test_start_is_ignored_after_a_silence_on_joy(self):
        self.release_all()
        self.spin_for(JOY_STALE_S + 0.2)  # joy_node restarted; Start is held when it returns.
        self.press(0.3, [START_BUTTON])
        self.assertEqual(self.firmware.enable_count, 0)
        self.release_all()
        self.press(0.4, [START_BUTTON])
        self.assertEqual(self.firmware.state, STATE_ACTIVE)

    def test_back_still_works_on_the_first_message_after_a_silence(self):
        self.enable_by_pad()
        self.spin_for(JOY_STALE_S + 0.2)
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.4)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_enable_that_never_reaches_active_can_be_retried(self):
        self.firmware.ignored_enable = True
        self.release_all()
        self.press(0.1, [START_BUTTON])
        self.release_all(STATE_WAIT_S + 0.5)
        self.firmware.ignored_enable = False
        self.press(0.1, [START_BUTTON])
        self.release_all(0.4)
        self.assertEqual(self.firmware.state, STATE_ACTIVE)
        self.assertEqual(self.firmware.enable_count, 2)

    def test_start_while_active_does_not_send_enable_again(self):
        self.enable_by_pad()
        self.press(0.1, [START_BUTTON])
        self.release_all()
        self.assertEqual(self.firmware.enable_count, 1)

    def test_rejects_unusable_joy_parameters(self):
        invalid_changes = (
            {"joy_disable_button": -1},
            {"joy_enable_button": DEADMAN_BUTTON},
            {"joy_enable_button": BACK_BUTTON},
            {"joy_disable_button": DEADMAN_BUTTON},
            {"joy_neutral_axes": [-1]},
            {"joy_enable_button": -2},
        )
        for change in invalid_changes:
            with self.subTest(change):
                results = self.node.set_parameters(
                    [Parameter(name, value=value) for name, value in change.items()])
                self.assertFalse(results[0].successful)
        self.assertTrue(self.node.set_parameters(
            [Parameter("joy_enable_button", value=-1)])[0].successful)

    # --- USB disconnect and automatic recovery ---

    def unplug_and_replug(self, outage_s: float = 0.3, buttons=(), axes=None) -> None:
        self.firmware.disconnect()
        self.press(outage_s, buttons, axes)
        self.firmware.reconnect()

    def spin_until_waiting_for_neutral(self, buttons=(), axes=None) -> None:
        # Reopening takes 0.5 to 1 s after the loss; a fixed sleep would race with it.
        deadline = time.monotonic() + 3.0
        while self.node._connection != "WAITING_NEUTRAL" and time.monotonic() < deadline:
            self.press(0.02, buttons, axes)
        self.assertEqual(self.node._connection, "WAITING_NEUTRAL")

    def assert_reenabled_count(self, expected: int) -> None:
        self.assertEqual(self.firmware.enable_count, expected)
        self.assertEqual(self.firmware.state, STATE_ACTIVE if expected > 1 else STATE_DISABLED)

    def test_disconnect_does_not_end_the_node(self):
        self.enable_by_pad()
        self.firmware.disconnect()
        self.spin_for(0.3, forward_twist())
        self.assertTrue(rclpy.ok())
        self.assertFalse(self.call_enable(True).success)

    def test_commands_and_joy_while_the_board_is_missing_do_not_crash(self):
        self.release_all()
        self.firmware.disconnect()
        self.press(1.2, [START_BUTTON], publish=forward_twist())
        self.release_all(0.3)
        self.press(0.1, [START_BUTTON], publish=forward_twist())
        self.assertTrue(rclpy.ok())
        self.assertEqual(self.firmware.enable_count, 0)

    def test_replug_reenables_when_the_pad_is_idle(self):
        self.enable_by_pad()
        self.firmware.velocities.clear()
        self.unplug_and_replug()
        self.press(2.0, publish=forward_twist())
        self.assertEqual(self.firmware.enable_count, 2)
        self.assertEqual(self.firmware.state, STATE_ACTIVE)
        self.assertLessEqual(abs(self.firmware.velocities[0][0]), 4)

    def test_reenable_waits_for_the_deadman_to_be_released(self):
        self.enable_by_pad()
        self.unplug_and_replug(buttons=[DEADMAN_BUTTON])
        self.press(1.0, [DEADMAN_BUTTON])
        self.assertEqual(self.firmware.enable_count, 1)
        self.release_all(1.0)
        self.assert_reenabled_count(2)

    def test_reenable_waits_for_the_stick_to_return_to_center(self):
        self.enable_by_pad()
        self.unplug_and_replug(axes={STICK_Y_AXIS: 0.5})
        self.press(1.0, axes={STICK_Y_AXIS: 0.5})
        self.assertEqual(self.firmware.enable_count, 1)
        self.release_all(1.0)
        self.assert_reenabled_count(2)

    def test_reenable_keeps_waiting_for_neutral_after_the_wait(self):
        # Issue #48, user decision 2026-12-04: only a person's disable ends the automatic
        # re-enable. The wait only decides when the node starts to complain in the log.
        self.set_parameter("auto_reenable_wait_s", 1.0)
        self.enable_by_pad()
        self.unplug_and_replug(buttons=[DEADMAN_BUTTON])
        self.press(1.5, [DEADMAN_BUTTON])
        self.assert_reenabled_count(1)
        self.assertEqual(self.node._connection, "WAITING_NEUTRAL")
        self.assertTrue(self.node._is_enable_intended)
        self.assertTrue(self.node._reenable_report().is_retrying)
        self.release_all(1.0)
        self.assert_reenabled_count(2)

    def test_no_joy_at_all_is_not_neutral(self):
        self.set_parameter("auto_reenable_wait_s", 1.0)
        self.assertTrue(self.call_enable(True).success)
        self.firmware.disconnect()
        self.spin_for(0.3)
        self.firmware.reconnect()
        self.spin_for(2.0)
        self.assert_reenabled_count(1)
        self.assertEqual(self.node._connection, "WAITING_NEUTRAL")
        self.assertTrue(self.node._is_enable_intended)
        self.release_all(1.0)
        self.assert_reenabled_count(2)

    def test_without_pad_enable_the_reenable_needs_no_joy(self):
        self.set_parameter("joy_enable_button", -1)
        self.assertTrue(self.call_enable(True).success)
        self.firmware.disconnect()
        self.spin_for(0.3)
        self.firmware.reconnect()
        self.spin_for(2.0)
        self.assert_reenabled_count(2)

    def test_without_pad_enable_a_fresh_joy_still_has_to_be_neutral(self):
        self.set_parameter("joy_enable_button", -1)
        self.assertTrue(self.call_enable(True).success)
        self.unplug_and_replug(buttons=[DEADMAN_BUTTON])
        self.press(1.0, [DEADMAN_BUTTON])
        self.assertEqual(self.firmware.enable_count, 1)
        self.release_all(1.0)
        self.assert_reenabled_count(2)

    def test_service_enable_while_waiting_for_neutral_ends_the_automatic_path(self):
        self.enable_by_pad()
        self.unplug_and_replug(buttons=[DEADMAN_BUTTON])
        self.spin_until_waiting_for_neutral([DEADMAN_BUTTON])
        self.assertTrue(self.call_enable(True).success)
        self.assertEqual(self.firmware.state, STATE_ACTIVE)
        self.press(0.5, [DEADMAN_BUTTON])
        self.assert_reenabled_count(2)
        # A path still waiting for neutral would send ENABLE once the deadman is released.
        self.release_all(1.0)
        self.assert_reenabled_count(2)

    def test_start_while_waiting_for_neutral_ends_the_automatic_path(self):
        self.set_parameter("auto_reenable_wait_s", 1.0)
        self.enable_by_pad()
        self.unplug_and_replug(axes={STICK_Y_AXIS: 0.5})
        self.spin_until_waiting_for_neutral(axes={STICK_Y_AXIS: 0.5})
        self.press(0.1, axes={STICK_Y_AXIS: 0.5})
        self.press(0.4, [START_BUTTON])
        self.assertEqual(self.firmware.state, STATE_ACTIVE)
        self.release_all(1.5)
        self.assert_reenabled_count(2)

    def test_back_while_unplugged_cancels_the_reenable(self):
        self.enable_by_pad()
        self.firmware.disconnect()
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.2)
        self.firmware.reconnect()
        self.release_all(1.5)
        self.assert_reenabled_count(1)

    def test_disable_service_while_unplugged_succeeds_and_cancels_the_reenable(self):
        self.enable_by_pad()
        self.firmware.disconnect()
        self.spin_for(0.2)
        self.assertTrue(self.call_enable(False).success)
        self.firmware.reconnect()
        self.release_all(1.5)
        self.assert_reenabled_count(1)

    def test_enable_requests_while_unplugged_are_ignored_but_the_memory_stays(self):
        self.enable_by_pad()
        self.firmware.disconnect()
        self.press(0.1, [START_BUTTON])
        self.release_all(0.1)
        self.assertFalse(self.call_enable(True).success)
        self.firmware.reconnect()
        self.release_all(2.0)
        self.assert_reenabled_count(2)

    def test_enable_request_while_unplugged_does_not_enable_a_disabled_board(self):
        self.release_all()
        self.firmware.disconnect()
        self.press(0.1, [START_BUTTON])
        self.release_all(0.1)
        self.firmware.reconnect()
        self.release_all(1.5)
        self.assertEqual(self.firmware.enable_count, 0)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_back_while_waiting_for_neutral_cancels_the_reenable(self):
        self.enable_by_pad()
        self.unplug_and_replug(buttons=[DEADMAN_BUTTON])
        self.spin_until_waiting_for_neutral([DEADMAN_BUTTON])
        self.press(0.2, [DEADMAN_BUTTON, BACK_BUTTON])
        self.press(0.3, [DEADMAN_BUTTON])
        self.release_all(1.0)
        self.assert_reenabled_count(1)

    def test_manual_disable_before_the_disconnect_is_not_reenabled_after_a_power_loss_stop(self):
        self.enable_by_pad()
        self.firmware.set_state(STATE_DISABLED, STOP_REASON_FEEDBACK_LOST)
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.15)
        self.unplug_and_replug()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_power_loss_stop_before_the_disconnect_is_reenabled_after_the_replug(self):
        self.enable_by_pad()
        self.firmware.set_state(STATE_DISABLED, STOP_REASON_FEEDBACK_LOST)
        self.spin_for(0.15)
        self.unplug_and_replug()
        self.release_all(2.0)
        self.assert_reenabled_count(2)

    def test_status_that_went_silent_before_the_disconnect_is_not_trusted(self):
        self.enable_by_pad()
        self.firmware.is_status_sent = False
        self.spin_for(0.6)
        self.firmware.is_status_sent = True
        self.unplug_and_replug()
        self.release_all(2.0)
        self.assert_reenabled_count(1)

    def test_service_enable_during_automatic_arming_starts_the_settle_window(self):
        self.set_parameter("joy_enable_button", -1)
        self.assertTrue(self.call_enable(True).success)
        self.unplug_and_replug()
        deadline = time.monotonic() + 3.0
        while self.node._connection != "ARMING" and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.002)
        self.assertEqual(self.node._connection, "ARMING")
        self.assertTrue(self.call_enable(True).success)
        self.assertGreater(self.node._ignore_commands_until, time.monotonic())
        self.assertEqual(self.node._connection, "CONNECTED")

    def test_replug_after_a_manual_disable_stays_disabled(self):
        self.enable_by_pad()
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.5)
        self.unplug_and_replug()
        self.release_all(1.5)
        self.assert_reenabled_count(1)

    def test_replug_while_disabled_stays_disabled(self):
        self.release_all()
        self.unplug_and_replug()
        self.release_all(1.5)
        self.assertEqual(self.firmware.enable_count, 0)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_silent_board_is_closed_and_retried(self):
        self.enable_by_pad()
        self.firmware.is_status_sent = False
        with mock.patch.object(diff_drive_node, "LoggingBridge",
                               wraps=diff_drive_node.LoggingBridge) as open_bridge:
            self.unplug_and_replug()
            self.release_all(STATE_WAIT_S * 2 + 0.5)
            self.assertGreaterEqual(open_bridge.call_count, 2)
            self.assertEqual(self.firmware.enable_count, 1)
            self.firmware.is_status_sent = True
            self.release_all(1.5)
        self.assert_reenabled_count(2)

    def test_recovers_every_time_without_a_limit(self):
        self.enable_by_pad()
        for expected_enable_count in range(2, 7):
            with self.subTest(expected_enable_count):
                self.unplug_and_replug()
                self.release_all(1.5)
                self.assert_reenabled_count(expected_enable_count)

    def test_closing_while_unplugged_does_not_raise(self):
        self.enable_by_pad()
        self.firmware.disconnect()
        self.spin_for(0.3)
        self.node.stop_motors()
        self.node.close()

    def test_rejects_invalid_auto_reenable_wait(self):
        for seconds in (-1.0, float("nan"), float("inf")):
            with self.subTest(seconds):
                results = self.node.set_parameters(
                    [Parameter("auto_reenable_wait_s", value=seconds)])
                self.assertFalse(results[0].successful)


class PowerLossReenableTest(NodeTestBase):
    """The 24 V supply goes away while the board stays on USB power (Issue #44)."""

    def setUp(self):
        super().setUp()
        self.power_on()

    def power_on(self) -> None:
        for motor_id in (1, 2):
            self.firmware.start_feedback(motor_id, 0)

    def power_off(self, stop_reason: int = STOP_REASON_FEEDBACK_LOST) -> None:
        # The firmware gives up only after the feedback has been silent for a while.
        for motor_id in (1, 2):
            self.firmware.stop_feedback(motor_id)
        self.release_all(FEEDBACK_SILENCE_S)
        self.firmware.set_state(STATE_DISABLED, stop_reason)

    def unplug_and_replug(self) -> None:
        self.firmware.disconnect()
        self.release_all(0.3)
        self.firmware.reconnect()

    def wait_for_enable_count(self, expected: int, timeout_s: float = 3.0) -> None:
        deadline = time.monotonic() + timeout_s
        while self.firmware.enable_count < expected and time.monotonic() < deadline:
            self.release_all(0.02)

    def test_reenables_when_the_feedback_returns(self):
        self.enable_by_pad()
        self.power_off()
        self.release_all(1.5)
        self.assertEqual(self.firmware.enable_count, 1)  # No ENABLE while the power is away.
        self.power_on()
        self.release_all(0.6)
        self.assertEqual(self.firmware.enable_count, 2)
        self.assertEqual(self.firmware.state, STATE_ACTIVE)
        self.assertEqual(self.node._stop_reenable_count, 1)
        self.assertIn("stop_reenables=1", self.node._describe_state())

    def test_power_loss_stop_across_a_replug_outlasts_the_pad_wait(self):
        # Review of PR #50: the end of the pad wait used to forget the enable.
        self.set_parameter("auto_reenable_wait_s", 0.5)
        self.enable_by_pad()
        self.power_off()
        self.firmware.disconnect()
        self.press(0.3, axes={STICK_Y_AXIS: 0.5})
        self.firmware.reconnect(STOP_REASON_FEEDBACK_LOST)
        self.power_on()
        self.press(1.5, axes={STICK_Y_AXIS: 0.5})
        self.assertEqual(self.firmware.enable_count, 1)  # Never while the stick is held.
        self.assertTrue(self.node._is_enable_intended)
        self.release_all(1.0)
        self.assertEqual(self.firmware.enable_count, 2)
        self.assertEqual(self.firmware.state, STATE_ACTIVE)

    def test_reenables_without_a_neutral_pad(self):
        self.enable_by_pad()
        self.power_off()
        self.release_all(0.3)
        self.power_on()
        self.press(0.6, [DEADMAN_BUTTON], axes={STICK_Y_AXIS: 1.0})
        self.assertEqual(self.firmware.state, STATE_ACTIVE)
        self.assertEqual(self.firmware.enable_count, 2)

    def test_starts_from_zero_after_the_reenable(self):
        # Issue #48 resumes a fresh command after the re-enable; it still starts from zero.
        self.enable_by_pad()
        self.spin_for(0.3, forward_twist())
        self.power_off()
        self.firmware.velocities.clear()
        self.spin_for(0.3, forward_twist())
        self.power_on()
        deadline = time.monotonic() + 3.0
        while not self.firmware.velocities and time.monotonic() < deadline:
            self.spin_for(0.02, forward_twist())
        self.assertEqual(self.firmware.state, STATE_ACTIVE)
        self.assertLessEqual(abs(self.firmware.velocities[0][0]), 4)

    def test_waits_for_both_motors(self):
        self.enable_by_pad()
        self.power_off()
        self.firmware.start_feedback(1, 0)
        self.release_all(1.5)
        self.assertEqual(self.firmware.enable_count, 1)
        self.firmware.start_feedback(2, 0)
        self.release_all(0.6)
        self.assertEqual(self.firmware.enable_count, 2)

    def test_reenables_after_can_transmit_failure_and_mode_loss_when_the_motors_went_silent(self):
        self.enable_by_pad()
        for expected_enable_count, stop_reason in enumerate(
                (STOP_REASON_CAN_TRANSMIT_FAILED, STOP_REASON_MODE_LOST), start=2):
            with self.subTest(stop_reason):
                self.power_off(stop_reason)
                self.power_on()
                self.wait_for_enable_count(expected_enable_count)
                self.release_all(0.4)
                self.assertEqual(self.firmware.enable_count, expected_enable_count)
                self.assertEqual(self.firmware.state, STATE_ACTIVE)
                self.release_all(1.0)  # Keep the next attempt a full retry period away.

    def test_reenables_after_a_short_outage_that_stopped_the_firmware(self):
        self.enable_by_pad()
        for motor_id in (1, 2):
            self.firmware.stop_feedback(motor_id)
        self.release_all(0.12)  # Just over the firmware's 100 ms feedback timeout.
        self.firmware.set_state(STATE_DISABLED, STOP_REASON_FEEDBACK_LOST)
        self.power_on()
        self.release_all(0.6)
        self.assertEqual(self.firmware.enable_count, 2)
        self.assertEqual(self.firmware.state, STATE_ACTIVE)

    def test_stop_with_live_motors_is_reenabled(self):
        # Issue #48 (user decision 2026-12-04): mode lost and the other stops are undone also
        # when the motors never went silent. Until then only a real outage counted.
        self.enable_by_pad()
        for expected_enable_count, stop_reason in enumerate(
                (STOP_REASON_CAN_TRANSMIT_FAILED, STOP_REASON_MODE_LOST,
                 STOP_REASON_ARMING_TIMEOUT, STOP_REASON_FEEDBACK_LOST), start=2):
            with self.subTest(stop_reason):
                self.firmware.set_state(STATE_DISABLED, stop_reason)  # The feedback never stops.
                self.wait_for_enable_count(expected_enable_count)
                self.release_all(0.4)
                self.assertEqual(self.firmware.enable_count, expected_enable_count)
                self.assertEqual(self.firmware.state, STATE_ACTIVE)

    def test_motor_fault_stop_is_not_undone_by_the_power_loss_path(self):
        # The motor fault path (Issue #48, test_fault_reenable_integration) is off here.
        self.set_parameter("auto_reenable_after_motor_fault", False)
        self.enable_by_pad()
        self.power_off(STOP_REASON_MOTOR_FAULT)
        self.power_on()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_motor_that_reports_a_fault_is_not_reenabled(self):
        self.enable_by_pad()
        self.power_off()
        self.firmware.start_feedback(1, 0)
        self.firmware.start_feedback(2, 0, fault=MOTOR_FAULT_CODE)
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.firmware.start_feedback(2, 0)
        self.release_all(0.6)
        self.assertEqual(self.firmware.enable_count, 2)

    def test_command_timeout_stop_is_not_reenabled(self):
        self.enable_by_pad()
        self.firmware.set_state(STATE_DISABLED, 2)
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)

    def test_back_button_before_the_power_loss_prevents_the_reenable(self):
        self.enable_by_pad()
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.4)
        self.power_off()
        self.power_on()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_back_button_after_the_power_loss_prevents_the_reenable(self):
        self.enable_by_pad()
        self.power_off()
        self.release_all(0.3)
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.1)
        self.power_on()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)

    def test_disable_service_prevents_the_reenable(self):
        self.enable_by_pad()
        self.assertTrue(self.call_enable(False).success)
        self.power_off()
        self.power_on()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)

    def test_never_enabled_node_does_not_enable_a_stopped_firmware(self):
        self.firmware.set_state(STATE_DISABLED, STOP_REASON_FEEDBACK_LOST)
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 0)

    def test_enable_by_a_person_after_the_stop_brings_the_reenable_back(self):
        self.enable_by_pad()
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.4)
        self.enable_by_pad()
        self.power_off()
        self.power_on()
        self.release_all(0.6)
        self.assertEqual(self.firmware.enable_count, 3)
        self.assertEqual(self.firmware.state, STATE_ACTIVE)

    def test_parameter_off_keeps_the_motors_stopped(self):
        self.set_parameter("auto_reenable_after_power_loss", False)
        self.enable_by_pad()
        self.power_off()
        self.power_on()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_turning_the_parameter_on_forgets_an_old_enable(self):
        self.set_parameter("auto_reenable_after_power_loss", False)
        self.enable_by_pad()
        self.power_off()
        self.power_on()
        self.release_all(0.5)
        self.assertEqual(self.firmware.enable_count, 1)
        self.set_parameter("auto_reenable_after_power_loss", True)
        self.release_all(1.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertEqual(self.firmware.state, STATE_DISABLED)
        self.enable_by_pad()  # A person's enable counts again.
        self.power_off()
        self.power_on()
        self.release_all(0.6)
        self.assertEqual(self.firmware.enable_count, 3)

    def test_rejects_a_non_bool_parameter(self):
        results = self.node.set_parameters(
            [Parameter("auto_reenable_after_power_loss", value=1)])
        self.assertFalse(results[0].successful)

    def test_retries_when_the_power_drops_again_during_arming(self):
        self.enable_by_pad()
        self.power_off()
        self.firmware.arming_failures_remaining = 1  # The first attempt does not get to ACTIVE.
        self.power_on()
        self.wait_for_enable_count(2)
        self.power_off(STOP_REASON_ARMING_TIMEOUT)  # The supply fell away while arming.
        self.power_on()
        self.wait_for_enable_count(3, timeout_s=4.0)
        self.release_all(0.4)
        self.assertEqual(self.firmware.enable_count, 3)
        self.assertEqual(self.firmware.state, STATE_ACTIVE)
        self.assertEqual(self.node._stop_reenable_count, 1)

    def test_arming_timeout_with_live_motors_is_retried_without_giving_up(self):
        # Issue #48 (user decision 2026-12-04): no limit, no growing wait. Until then one
        # attempt only, and at most 10 in a row after a real outage.
        self.enable_by_pad()
        self.power_off()
        self.firmware.arming_failures_remaining = MORE_THAN_THE_OLD_LIMIT
        self.power_on()
        self.wait_for_enable_count(MORE_THAN_THE_OLD_LIMIT + 2, timeout_s=15.0)
        self.release_all(0.4)
        self.assertEqual(self.firmware.enable_count, MORE_THAN_THE_OLD_LIMIT + 2)
        self.assertEqual(self.firmware.state, STATE_ACTIVE)
        self.assertTrue(self.node._is_enable_intended)

    def test_next_attempt_follows_the_failed_one_at_once(self):
        self.enable_by_pad()
        self.power_off()
        self.firmware.arming_failures_remaining = 4
        self.power_on()
        self.wait_for_enable_count(6, timeout_s=6.0)
        # Each failed attempt ends in DISABLED; the next ENABLE follows within one STATUS period
        # (the node sees DISABLED only then) plus REENABLE_DELAY_S.
        failed_at = self.firmware.disabled_times[-4:]
        retried_at = self.firmware.enable_times[-4:]
        delays = [retry - failure for failure, retry in zip(failed_at, retried_at)]
        self.assertEqual(len(delays), 4)
        for delay in delays:
            self.assertGreater(delay, 0.0)
            self.assertLessEqual(delay, STATUS_PERIOD_S + REENABLE_DELAY_S
                                 + REENABLE_TIMING_MARGIN_S)

    def test_enable_refused_by_the_firmware_is_retried_at_the_next_status(self):
        self.enable_by_pad()
        self.power_off()
        self.firmware.ignored_enable = True  # Refused: DISABLED, stop reason unchanged.
        self.power_on()
        self.wait_for_enable_count(2)
        started_at = time.monotonic()
        self.wait_for_enable_count(5, timeout_s=2.0)
        self.assertEqual(self.firmware.enable_count, 5)
        # Not the 1.5 s of the arming deadline: about one STATUS period each.
        self.assertLess(time.monotonic() - started_at, 3 * (STATUS_PERIOD_S + 0.15))
        self.firmware.ignored_enable = False
        self.wait_for_enable_count(6)
        self.release_all(0.4)
        self.assertEqual(self.firmware.state, STATE_ACTIVE)

    def test_power_loss_parameter_alone_decides_a_retry_after_an_arming_timeout(self):
        # Review of PR #50: a motor fault attempt that ends in arming timeout is not retried when
        # auto_reenable_after_power_loss is false.
        self.set_parameter("auto_reenable_after_power_loss", False)
        self.enable_by_pad()
        self.firmware.start_feedback(2, 0, fault=MOTOR_FAULT_CODE)
        self.release_all(0.05)
        self.firmware.set_state(STATE_DISABLED, STOP_REASON_MOTOR_FAULT)
        self.firmware.arming_failures_remaining = 3
        self.firmware.start_feedback(2, 0)
        self.wait_for_enable_count(2)
        self.release_all(4.0)  # Longer than the old wait of 1.5 s plus the back-off of 2 s.
        self.assertEqual(self.firmware.enable_count, 2)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_motor_fault_parameter_alone_decides_a_retry_after_a_motor_fault(self):
        self.set_parameter("auto_reenable_after_motor_fault", False)
        self.enable_by_pad()
        self.power_off()
        self.firmware.arming_failures_remaining = 3
        self.firmware.arming_failure_stop_reason = STOP_REASON_MOTOR_FAULT
        self.power_on()
        self.wait_for_enable_count(2)
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 2)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_back_during_an_automatic_arming_wins(self):
        self.enable_by_pad()
        self.power_off()
        self.power_on()
        self.wait_for_enable_count(2)
        self.press(0.1, [BACK_BUTTON])
        self.release_all(0.5)
        self.power_off()
        self.power_on()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 2)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_disable_service_during_an_automatic_arming_wins(self):
        self.enable_by_pad()
        self.power_off()
        self.power_on()
        self.wait_for_enable_count(2)
        self.assertTrue(self.call_enable(False).success)
        self.power_off()
        self.power_on()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 2)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_failed_reconnect_arming_hands_over_to_the_stop_path_at_once(self):
        # Issue #48 (user decision 2026-12-04): only a person's disable ends the automatic
        # re-enable. The failed ENABLE leaves arming timeout, which the stop path undoes.
        self.enable_by_pad()
        self.firmware.arming_failures_remaining = 1
        self.unplug_and_replug()
        self.power_on()
        self.wait_for_enable_count(3, timeout_s=4.0)
        self.release_all(0.4)
        self.assertEqual(self.firmware.enable_count, 3)
        self.assertEqual(self.firmware.state, STATE_ACTIVE)
        self.assertTrue(self.node._is_enable_intended)
        # Not after the 1.5 s of the node's arming wait: within 0.1 s of the node seeing DISABLED.
        failed_at = self.firmware.disabled_times[-1]
        self.assertLessEqual(self.firmware.enable_times[-1] - failed_at,
                             STATUS_PERIOD_S + REENABLE_DELAY_S + REENABLE_TIMING_MARGIN_S)

    def test_failed_reconnect_arming_waits_for_the_power_without_giving_up(self):
        # 24 V away and USB lost as well: the reconnect re-enable fails while the motors are
        # silent, and the stop path enables them once they report again.
        self.enable_by_pad()
        self.power_off()
        self.firmware.arming_failures_remaining = 1  # The fake arms without feedback otherwise.
        self.unplug_and_replug()
        self.wait_for_enable_count(2, timeout_s=4.0)
        self.release_all(2.5)
        self.assertEqual(self.firmware.enable_count, 2)
        self.assertTrue(self.node._is_enable_intended)
        self.power_on()
        self.wait_for_enable_count(3)
        self.release_all(0.4)
        self.assertEqual(self.firmware.state, STATE_ACTIVE)

    def test_enable_that_failed_for_lack_of_power_does_not_start_when_the_power_returns(self):
        self.power_off()
        self.firmware.arming_failures_remaining = 1
        self.release_all()
        self.press(0.1, [START_BUTTON])
        self.release_all(2.5)
        self.assertEqual(self.firmware.enable_count, 1)
        self.power_on()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)  # Nobody's enable reached ACTIVE.
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_service_enable_that_failed_does_not_start_when_the_power_returns(self):
        self.power_off()
        self.firmware.arming_failures_remaining = 1
        self.assertFalse(self.call_enable(True).success)
        self.release_all(1.0)
        self.power_on()
        self.release_all(2.0)
        self.assertEqual(self.firmware.enable_count, 1)
        self.assertEqual(self.firmware.state, STATE_DISABLED)

    def test_repeated_power_loss_is_recovered_every_time(self):
        self.enable_by_pad()
        for expected_enable_count in range(2, 5):
            with self.subTest(expected_enable_count):
                self.power_off()
                self.release_all(0.3)
                self.power_on()
                self.wait_for_enable_count(expected_enable_count)
                self.release_all(0.4)
                self.assertEqual(self.firmware.state, STATE_ACTIVE)
                self.assertEqual(self.firmware.enable_count, expected_enable_count)
        self.assertEqual(self.node._stop_reenable_count, 3)


METERS_PER_REVOLUTION = 2.0 * math.pi * 0.0935
FORWARD_SPEED_M_S = METERS_PER_REVOLUTION  # 60 rpm
SPIN_RATE_RAD_S = METERS_PER_REVOLUTION * 2.0 / 0.26  # wheels at -60 / +60 rpm
FEEDBACK_STALE_S = 0.1
STEADY_AFTER_S = 0.2
MIN_MESSAGES_PER_SECOND = 40
TICK_S = 0.02


def stamp_seconds(message: Odometry) -> float:
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


class WheelOdometryTest(NodeTestBase):
    def setUp(self):
        super().setUp()
        self.odometry = []
        self.transforms = []
        self.client_node.create_subscription(Odometry, "/wheel/odom", self.odometry.append, 50)
        self.client_node.create_subscription(TFMessage, "/tf", self.transforms.append, 50)
        odom_publisher = self.node._odometry._odom_publisher
        deadline = time.monotonic() + 5.0
        while odom_publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.01)
        self.spin_for(0.2)

    def feed(self, first_rpm: int, second_rpm: int) -> None:
        self.firmware.start_feedback(1, first_rpm)
        self.firmware.start_feedback(2, second_rpm)

    def feed_forward(self) -> None:
        self.feed(60, -60)

    def feed_spin(self) -> None:
        # With the default signs both motors turn the same way for the wheels to oppose.
        self.feed(-60, -60)

    def steady_rates(self, field) -> float:
        """Slope of a pose field over the steady part of what was received so far."""
        start = stamp_seconds(self.odometry[0]) + STEADY_AFTER_S
        steady = [message for message in self.odometry if stamp_seconds(message) >= start]
        self.assertGreater(len(steady), 5)
        return ((field(steady[-1]) - field(steady[0]))
                / (stamp_seconds(steady[-1]) - stamp_seconds(steady[0])))

    def message_count_after(self, seconds: float) -> int:
        self.spin_for(seconds)
        return len(self.odometry)

    @staticmethod
    def x(message): return message.pose.pose.position.x

    @staticmethod
    def y(message): return message.pose.pose.position.y

    @staticmethod
    def yaw(message):
        orientation = message.pose.pose.orientation
        return 2.0 * math.atan2(orientation.z, orientation.w)

    def test_publishes_nothing_without_feedback(self):
        self.spin_for(0.3)
        self.assertEqual(self.odometry, [])
        self.assertEqual(self.transforms, [])

    def test_straight_line_matches_the_wheel_speed(self):
        self.feed_forward()
        self.spin_for(1.0)
        self.assertAlmostEqual(self.steady_rates(self.x), FORWARD_SPEED_M_S,
                               delta=FORWARD_SPEED_M_S * 0.05)
        last = self.odometry[-1]
        self.assertAlmostEqual(last.twist.twist.linear.x, FORWARD_SPEED_M_S, delta=0.02)
        self.assertLess(abs(self.y(last)), 0.01)
        self.assertLess(abs(self.yaw(last)), 0.02)
        self.assertEqual(last.child_frame_id, "base_footprint")
        self.assertEqual(last.header.frame_id, "odom")
        self.assertAlmostEqual(self.x(last), FORWARD_SPEED_M_S, delta=FORWARD_SPEED_M_S * 0.15)

    def test_rate_and_stamps_are_steady(self):
        self.feed_forward()
        self.spin_for(1.0)
        self.assertGreaterEqual(len(self.odometry), MIN_MESSAGES_PER_SECOND)
        stamps = [stamp_seconds(message) for message in self.odometry]
        self.assertEqual(stamps, sorted(set(stamps)))

    def test_spin_in_place(self):
        self.feed_spin()
        self.spin_for(0.5)
        self.assertAlmostEqual(self.steady_rates(self.yaw), SPIN_RATE_RAD_S,
                               delta=SPIN_RATE_RAD_S * 0.05)
        self.assertLess(abs(self.x(self.odometry[-1])), 0.01)
        self.assertLess(abs(self.y(self.odometry[-1])), 0.01)

    def test_flipped_signs_still_drive_forward(self):
        self.set_parameter("left_sign", -1)
        self.set_parameter("right_sign", 1)
        self.feed(-60, 60)
        self.spin_for(0.6)
        self.assertAlmostEqual(self.steady_rates(self.x), FORWARD_SPEED_M_S,
                               delta=FORWARD_SPEED_M_S * 0.05)

    def test_swapped_motor_ids_still_drive_forward(self):
        self.set_parameter("left_motor_id", 2)
        self.feed(-60, 60)  # Motor 2 is the left wheel (sign +1), motor 1 the right (sign -1).
        self.spin_for(0.6)
        self.assertAlmostEqual(self.steady_rates(self.x), FORWARD_SPEED_M_S,
                               delta=FORWARD_SPEED_M_S * 0.05)

    def test_integrates_while_disabled(self):
        self.assertEqual(self.firmware.state, STATE_DISABLED)
        self.feed_forward()
        self.spin_for(1.0)
        self.assertEqual(self.firmware.state, STATE_DISABLED)
        self.assertGreater(self.x(self.odometry[-1]), 0.3)

    def test_publishes_at_rate_while_standing_still(self):
        self.feed(0, 0)
        self.spin_for(1.0)
        self.assertGreaterEqual(len(self.odometry), MIN_MESSAGES_PER_SECOND)
        for message in self.odometry:
            self.assertEqual((self.x(message), self.y(message), self.yaw(message)), (0.0, 0.0, 0.0))
        stamps = [stamp_seconds(message) for message in self.odometry]
        self.assertEqual(stamps, sorted(set(stamps)))

    def test_silent_wheel_stops_the_extrapolation_after_a_stale_period(self):
        self.feed_forward()
        self.spin_for(0.6)
        x_at_stop = self.x(self.odometry[-1])
        self.firmware.stop_feedback(2)
        self.spin_for(0.3)
        count_when_quiet = len(self.odometry)
        self.assertEqual(self.message_count_after(0.2), count_when_quiet)
        extrapolated_m = self.x(self.odometry[-1]) - x_at_stop
        self.assertLessEqual(extrapolated_m,
                             (FEEDBACK_STALE_S + 2 * TICK_S) * FORWARD_SPEED_M_S)
        x_paused = self.x(self.odometry[-1])
        self.firmware.start_feedback(2, -60)
        self.spin_for(0.5)
        self.assertGreater(self.x(self.odometry[-1]), x_paused)
        self.assertGreaterEqual(min(self.x(message) for message in self.odometry[-5:]),
                                x_at_stop)

    def test_silent_wheel_while_spinning_does_not_keep_turning(self):
        self.feed_spin()
        self.spin_for(0.4)
        yaw_at_stop = self.yaw(self.odometry[-1])
        self.firmware.stop_feedback(1)
        self.spin_for(0.3)
        count_when_quiet = len(self.odometry)
        self.assertEqual(self.message_count_after(0.2), count_when_quiet)
        turned_rad = self.yaw(self.odometry[-1]) - yaw_at_stop
        self.assertLessEqual(turned_rad, (FEEDBACK_STALE_S + 2 * TICK_S) * SPIN_RATE_RAD_S)

    def test_stops_on_disconnect_and_continues_from_the_same_pose(self):
        self.feed_forward()
        self.spin_for(0.6)
        x_before = self.x(self.odometry[-1])
        self.firmware.disconnect()
        self.spin_for(0.4)
        count_when_quiet = len(self.odometry)
        self.assertEqual(self.message_count_after(0.2), count_when_quiet)
        self.firmware.reconnect()
        self.spin_for(1.5)
        self.assertEqual(len(self.odometry), count_when_quiet)
        self.feed_forward()
        self.spin_for(0.5)
        self.assertGreater(len(self.odometry), count_when_quiet)
        self.assertGreater(self.x(self.odometry[count_when_quiet]), x_before - 1e-9)
        self.assertGreater(self.x(self.odometry[-1]), x_before + 0.1)

    def test_pose_keeps_integrating_while_enable_blocks(self):
        self.feed_forward()
        self.spin_for(0.5)
        self.assertTrue(self.call_enable(True).success)
        self.spin_for(0.2)
        gaps = [(stamp_seconds(after) - stamp_seconds(before), before, after)
                for before, after in zip(self.odometry, self.odometry[1:])]
        gap_s, before, after = max(gaps, key=lambda gap: gap[0])
        self.assertGreater(gap_s, ARMING_DELAY_S * 0.8)  # It really blocked.
        self.assertAlmostEqual((self.x(after) - self.x(before)) / gap_s, FORWARD_SPEED_M_S,
                               delta=FORWARD_SPEED_M_S * 0.2)

    def test_warns_about_motion_lost_to_a_late_control_timer(self):
        self.feed_forward()
        self.spin_for(0.5)
        x_before = self.x(self.odometry[-1])
        logger_class = type(self.node.get_logger())
        with mock.patch.object(logger_class, "warn", autospec=True) as warn:
            time.sleep(0.3)  # The executor is not spinning: the control timer is late.
            self.spin_for(0.3)
        messages = [call.args[1] for call in warn.call_args_list]
        self.assertTrue([message for message in messages if "dropped" in message], messages)
        self.assertGreater(self.x(self.odometry[-1]), x_before)  # It carries on afterwards.

    def test_tf_matches_odometry(self):
        self.feed_forward()
        self.spin_for(0.6)
        by_stamp = {(t.header.stamp.sec, t.header.stamp.nanosec): t
                    for message in self.transforms for t in message.transforms
                    if t.child_frame_id == "base_footprint"}
        self.assertGreater(len(by_stamp), 5)
        matched = 0
        for odometry in self.odometry:
            transform = by_stamp.get((odometry.header.stamp.sec, odometry.header.stamp.nanosec))
            if transform is None:
                continue
            matched += 1
            self.assertEqual(transform.header.frame_id, "odom")
            self.assertAlmostEqual(transform.transform.translation.x, self.x(odometry), delta=1e-6)
            self.assertAlmostEqual(transform.transform.translation.y, self.y(odometry), delta=1e-6)
            self.assertAlmostEqual(transform.transform.rotation.z,
                                   odometry.pose.pose.orientation.z, delta=1e-6)
            self.assertAlmostEqual(transform.transform.rotation.w,
                                   odometry.pose.pose.orientation.w, delta=1e-6)
        self.assertGreater(matched, 5)

    def test_publish_tf_false_keeps_odometry_but_drops_tf(self):
        self.set_parameter("publish_tf", False)
        self.feed_forward()
        self.spin_for(0.3)
        self.assertGreater(len(self.odometry), 5)
        self.assertEqual([t for message in self.transforms for t in message.transforms
                          if t.child_frame_id == "base_footprint"], [])
        self.set_parameter("publish_tf", True)
        self.spin_for(0.3)
        self.assertTrue([t for message in self.transforms for t in message.transforms
                         if t.child_frame_id == "base_footprint"])

    def test_rejects_non_bool_publish_tf(self):
        try:
            results = self.node.set_parameters([Parameter("publish_tf", value=1)])
        except rclpy.exceptions.ParameterException:
            return  # rclpy refuses the type itself before the node's callback.
        self.assertFalse(results[0].successful)

    def test_drive_ramps_while_feedback_flows(self):
        self.feed_forward()
        self.spin_for(0.15)
        self.assertTrue(self.call_enable(True).success)
        self.spin_for(0.5, forward_twist())
        first, second = self.firmware.velocities[-1]
        self.assertGreater(first, 10)
        self.assertEqual(second, -first)

    def test_failing_odometry_publisher_does_not_stop_the_drive(self):
        self.feed_forward()
        self.assertTrue(self.call_enable(True).success)
        with mock.patch.object(self.node._odometry._odom_publisher, "publish",
                               side_effect=RuntimeError("boom")):
            self.spin_for(0.5, forward_twist())
        first, second = self.firmware.velocities[-1]
        self.assertGreater(first, 10)
        self.assertEqual(second, -first)


CURRENT_RAW_FULL_SCALE = 32767
CURRENT_FULL_SCALE_AMPS = 33.0


class MotorStateTest(NodeTestBase):
    def setUp(self):
        super().setUp()
        self.motor_states = []
        self.client_node.create_subscription(JointState, "/wheel/motor_states",
                                             self.motor_states.append, 50)
        motor_state_publisher = self.node._motor_states._publisher
        deadline = time.monotonic() + 5.0
        while motor_state_publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.01)
        self.spin_for(0.2)

    def test_publishes_nothing_without_feedback(self):
        self.spin_for(0.3)
        self.assertEqual(self.motor_states, [])

    def test_reports_raw_speed_and_current_of_both_motors_while_disabled(self):
        self.firmware.start_feedback(1, 60, current_raw=CURRENT_RAW_FULL_SCALE // 33)
        self.firmware.start_feedback(2, -30, current_raw=-(CURRENT_RAW_FULL_SCALE // 66))
        self.spin_for(1.0)
        self.assertGreaterEqual(len(self.motor_states), MIN_MESSAGES_PER_SECOND // 2)
        last = self.motor_states[-1]
        self.assertEqual(list(last.name), ["motor_1", "motor_2"])
        self.assertAlmostEqual(last.velocity[0], 2.0 * math.pi, places=6)
        self.assertAlmostEqual(last.velocity[1], -math.pi, places=6)
        self.assertAlmostEqual(last.effort[0], (CURRENT_RAW_FULL_SCALE // 33) * CURRENT_FULL_SCALE_AMPS
                               / CURRENT_RAW_FULL_SCALE, places=6)
        self.assertLess(last.effort[1], 0.0)
        self.assertEqual(list(last.position), [0.0, 0.0])
        self.assertEqual(self.firmware.velocities, [])  # Publishing telemetry sends no motor command.

    def test_stamps_increase_and_stay_close_to_the_node_clock(self):
        self.firmware.start_feedback(1, 10)
        self.firmware.start_feedback(2, -10)
        self.spin_for(0.5)
        stamps = [message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
                  for message in self.motor_states]
        self.assertGreater(len(stamps), 5)
        self.assertEqual(stamps, sorted(stamps))
        now_seconds = self.node.get_clock().now().nanoseconds * 1e-9
        self.assertLess(abs(now_seconds - stamps[-1]), 0.5)

    def test_a_silent_motor_is_left_out_and_silence_of_both_stops_the_topic(self):
        self.firmware.start_feedback(1, 10)
        self.firmware.start_feedback(2, -10)
        self.spin_for(0.3)
        self.firmware.stop_feedback(1)
        self.spin_for(0.4)
        self.assertEqual(list(self.motor_states[-1].name), ["motor_2"])
        self.firmware.stop_feedback(2)
        self.spin_for(0.3)
        count_after_silence = len(self.motor_states)
        self.spin_for(0.3)
        self.assertEqual(len(self.motor_states), count_after_silence)

    def test_failing_motor_state_publisher_does_not_stop_the_drive(self):
        self.firmware.start_feedback(1, 60)
        self.firmware.start_feedback(2, -60)
        self.assertTrue(self.call_enable(True).success)
        with mock.patch.object(self.node._motor_states._publisher, "publish",
                               side_effect=RuntimeError("boom")):
            self.spin_for(0.5, forward_twist())
        first, second = self.firmware.velocities[-1]
        self.assertGreater(first, 10)
        self.assertEqual(second, -first)


def make_joy(buttons=(), axes=None) -> Joy:
    message = Joy()
    message.buttons = [1 if index in buttons else 0 for index in range(BUTTON_COUNT)]
    message.axes = [float((axes or {}).get(index, 0.0)) for index in range(AXIS_COUNT)]
    return message


def forward_twist() -> Twist:
    message = Twist()
    message.linear.x = 2.0
    return message


if __name__ == "__main__":
    unittest.main()
