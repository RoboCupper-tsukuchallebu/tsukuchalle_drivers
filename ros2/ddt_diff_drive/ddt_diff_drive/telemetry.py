"""Latest values reported by the board. Outlives a reconnect: LoggingBridge is recreated, this is not."""

from ddt_diff_drive.ddt_bridge import Feedback


class BridgeTelemetry:
    def __init__(self):
        # motor id -> (latest Feedback, time.monotonic() when it was received)
        self.feedbacks: dict[int, tuple[Feedback, float]] = {}
        # motor id -> the last non-zero fault code it reported, kept after the fault clears, so
        # that a stop seen later can still name it (Issue #48).
        self.last_fault_codes: dict[int, int] = {}

    def forget_fault_codes(self) -> None:
        self.last_fault_codes = {}

    def record(self, feedback: Feedback, received_at: float) -> None:
        self.feedbacks[feedback.motor_id] = (feedback, received_at)
        if feedback.fault != 0:
            self.last_fault_codes = {**self.last_fault_codes, feedback.motor_id: feedback.fault}
