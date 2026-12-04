"""The /diagnostics status of the automatic re-enable after a firmware stop (Issue #48)."""

import unittest

from diagnostic_msgs.msg import DiagnosticStatus

from ddt_diff_drive.reenable_diagnostics import (
    REENABLE_DIAGNOSTIC_NAME,
    ReenableReport,
    build_reenable_status,
)

HARDWARE_ID = "/dev/ttyACM0"


def report(**changes) -> ReenableReport:
    values = {
        "firmware_state": "DISABLED",
        "stop_reason": "motor fault",
        "is_retrying": True,
        "attempts_in_a_row": 3,
        "attempt_count": 7,
        "reenable_count": 2,
        "last_fault_codes": "motor 2 fault 0x1E",
    }
    return ReenableReport(**{**values, **changes})


def values_of(status: DiagnosticStatus) -> dict:
    return {item.key: item.value for item in status.values}


class BuildReenableStatusTest(unittest.TestCase):
    def test_retrying_is_a_warning_that_names_the_stop_and_the_count(self):
        status = build_reenable_status(report(), HARDWARE_ID)

        self.assertEqual(status.level, DiagnosticStatus.WARN)
        self.assertEqual(status.name, REENABLE_DIAGNOSTIC_NAME)
        self.assertEqual(status.hardware_id, HARDWARE_ID)
        self.assertIn("motor fault", status.message)
        self.assertIn("3", status.message)

    def test_counts_and_codes_are_values(self):
        values = values_of(build_reenable_status(report(), HARDWARE_ID))

        self.assertEqual(values["attempts in a row"], "3")
        self.assertEqual(values["attempts since start"], "7")
        self.assertEqual(values["re-enables since start"], "2")
        self.assertEqual(values["last fault codes"], "motor 2 fault 0x1E")
        self.assertEqual(values["firmware state"], "DISABLED")
        self.assertEqual(values["stop reason"], "motor fault")

    def test_not_retrying_is_ok_and_keeps_the_counts(self):
        status = build_reenable_status(
            report(is_retrying=False, firmware_state="ACTIVE", stop_reason="none",
                   attempts_in_a_row=0), HARDWARE_ID)

        self.assertEqual(status.level, DiagnosticStatus.OK)
        self.assertEqual(values_of(status)["attempts since start"], "7")


if __name__ == "__main__":
    unittest.main()
