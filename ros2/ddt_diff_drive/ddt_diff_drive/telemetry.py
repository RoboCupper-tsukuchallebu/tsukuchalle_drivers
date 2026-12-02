"""Latest values reported by the board. Outlives a reconnect: LoggingBridge is recreated, this is not."""

from ddt_diff_drive.ddt_bridge import Feedback


class BridgeTelemetry:
    def __init__(self, outage_gap_s: float = float("inf")):
        # motor id -> (latest Feedback, time.monotonic() when it was received)
        self.feedbacks: dict[int, tuple[Feedback, float]] = {}
        self._outage_gap_s = outage_gap_s
        self._newest_received_at = None
        # time.monotonic() of the feedback that ended the last silence of outage_gap_s or more
        # (both motors silent). The control timer may not run during a short silence, so the
        # gap is measured here, at every feedback.
        self.last_outage_ended_at = None

    def record(self, feedback: Feedback, received_at: float) -> None:
        if (self._newest_received_at is not None
                and received_at - self._newest_received_at >= self._outage_gap_s):
            self.last_outage_ended_at = received_at
        self._newest_received_at = received_at
        self.feedbacks[feedback.motor_id] = (feedback, received_at)
