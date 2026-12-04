"""Latest values reported by the board. Outlives a reconnect: LoggingBridge is recreated, this is not."""

from ddt_diff_drive.ddt_bridge import Feedback


class BridgeTelemetry:
    def __init__(self, outage_gap_s: float = float("inf")):
        # motor id -> (latest Feedback, time.monotonic() when it was received)
        self.feedbacks: dict[int, tuple[Feedback, float]] = {}
        self._outage_gap_s = outage_gap_s
        self._newest_received_at = None
        self._previous_poll_at = None
        self._current_poll_at = None
        # time.monotonic() of the feedback that ended the last silence of outage_gap_s or more
        # (both motors silent). The control timer may not run during a short silence, so the
        # gap is measured here, at every feedback. A gap counts only if the node was reading
        # the port during it: the wait for the port of the poll before the one that delivered
        # this feedback returned within half of outage_gap_s before this poll's wait returned.
        # If the node itself stalled, the frames that piled up are all read in one poll after
        # the stall, and that poll's wait returns late, so the gap says nothing about the
        # motors.
        self.last_outage_ended_at = None
        # motor id -> the last non-zero fault code it reported, kept after the fault clears, so
        # that a stop seen later can still name it (Issue #48).
        self.last_fault_codes: dict[int, int] = {}

    def forget_fault_codes(self) -> None:
        self.last_fault_codes = {}

    def note_poll(self, polled_at: float) -> None:
        """Call when the wait for the port returns, before reading it (not before the wait)."""
        self._previous_poll_at = self._current_poll_at
        self._current_poll_at = polled_at

    def reset_outage_tracking(self) -> None:
        """A new port: the time since the last feedback of the old one is not a silence."""
        self._newest_received_at = None
        self._previous_poll_at = None
        self._current_poll_at = None

    def _was_polling_during_gap(self) -> bool:
        if self._previous_poll_at is None or self._current_poll_at is None:
            return False
        return self._current_poll_at - self._previous_poll_at <= self._outage_gap_s / 2

    def record(self, feedback: Feedback, received_at: float) -> None:
        if (self._newest_received_at is not None
                and received_at - self._newest_received_at >= self._outage_gap_s
                and self._was_polling_during_gap()):
            self.last_outage_ended_at = received_at
        self._newest_received_at = received_at
        self.feedbacks[feedback.motor_id] = (feedback, received_at)
        if feedback.fault != 0:
            self.last_fault_codes = {**self.last_fault_codes, feedback.motor_id: feedback.fault}
