"""Publishes the automatic re-enable after a firmware stop on /diagnostics (Issue #48).

Read-only: the node hands over a ReenableReport; nothing here touches the serial port or the
motor commands. Published once a second, and at once when the node asks (an attempt, a re-enable).
"""

from collections.abc import Callable
from dataclasses import dataclass

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

DIAGNOSTICS_TOPIC = "/diagnostics"
DIAGNOSTICS_QOS_DEPTH = 10
DIAGNOSTICS_PERIOD_S = 1.0
REENABLE_DIAGNOSTIC_NAME = "ddt_diff_drive: automatic re-enable"


@dataclass(frozen=True)
class ReenableReport:
    firmware_state: str
    stop_reason: str
    is_retrying: bool  # A stop waits to be undone, or an automatic attempt is running.
    attempts_in_a_row: int  # Automatic ENABLEs since the last ACTIVE or a person's ENABLE.
    attempt_count: int  # Automatic ENABLEs since the node started.
    reenable_count: int  # Automatic attempts that reached ACTIVE since the node started.
    last_fault_codes: str


def build_reenable_status(report: ReenableReport, hardware_id: str) -> DiagnosticStatus:
    if report.is_retrying:
        level = DiagnosticStatus.WARN
        message = (f"re-enabling after {report.stop_reason} "
                   f"({report.attempts_in_a_row} attempts in a row)")
    else:
        level = DiagnosticStatus.OK
        message = f"firmware {report.firmware_state}"
    values = [
        ("firmware state", report.firmware_state),
        ("stop reason", report.stop_reason),
        ("attempts in a row", str(report.attempts_in_a_row)),
        ("attempts since start", str(report.attempt_count)),
        ("re-enables since start", str(report.reenable_count)),
        ("last fault codes", report.last_fault_codes),
    ]
    return DiagnosticStatus(level=level, name=REENABLE_DIAGNOSTIC_NAME, message=message,
                            hardware_id=hardware_id,
                            values=[KeyValue(key=key, value=value) for key, value in values])


class ReenableDiagnosticsPublisher:
    def __init__(self, node, read_report: Callable[[], ReenableReport],
                 read_hardware_id: Callable[[], str]):
        self._node = node
        self._read_report = read_report
        self._read_hardware_id = read_hardware_id
        self._publisher = node.create_publisher(DiagnosticArray, DIAGNOSTICS_TOPIC,
                                                DIAGNOSTICS_QOS_DEPTH)
        node.create_timer(DIAGNOSTICS_PERIOD_S, self.publish)

    def publish(self) -> None:
        """Never raises: it also runs inside the control timer."""
        try:
            message = DiagnosticArray()
            message.header.stamp = self._node.get_clock().now().to_msg()
            message.status = [build_reenable_status(self._read_report(),
                                                    self._read_hardware_id())]
            self._publisher.publish(message)
        except Exception as error:  # noqa: BLE001 - diagnostics must not stop the drive control
            self._node.get_logger().error(f"diagnostics publish failed: {error!r}",
                                          throttle_duration_sec=1.0)
