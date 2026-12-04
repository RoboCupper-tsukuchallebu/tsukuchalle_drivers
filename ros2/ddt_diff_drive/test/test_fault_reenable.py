"""Back-off and give-up rule of the automatic re-enable after a motor fault (Issue #48)."""

import unittest

from ddt_diff_drive.fault_reenable import (
    FaultReenablePolicy,
    FaultReenableState,
    after_active,
    after_attempt,
    after_attempt_failed,
    after_fault_stop,
    is_attempt_due,
    retry_delay_s,
)

POLICY = FaultReenablePolicy()


def quick_refault_cycle(state: FaultReenableState, now: float) -> FaultReenableState:
    """An attempt that reaches ACTIVE and faults again one second later."""
    state = after_attempt(state, now)
    state = after_active(state, now + 0.2)
    return after_fault_stop(state, now + 1.0, POLICY)


class RetryDelayTest(unittest.TestCase):
    def test_doubles_from_one_second_up_to_ten(self):
        delays = [retry_delay_s(POLICY, count) for count in range(7)]
        self.assertEqual(delays, [1.0, 2.0, 4.0, 8.0, 10.0, 10.0, 10.0])

    def test_provisional_numbers_of_the_issue(self):
        self.assertEqual(POLICY.first_delay_s, 1.0)
        self.assertEqual(POLICY.max_delay_s, 10.0)
        self.assertEqual(POLICY.max_quick_refaults, 5)
        self.assertEqual(POLICY.refault_window_s, 600.0)
        self.assertEqual(POLICY.quick_refault_s, 10.0)


class FaultReenableStateTest(unittest.TestCase):
    def test_nothing_is_due_without_a_fault(self):
        self.assertFalse(is_attempt_due(FaultReenableState(), 100.0))

    def test_first_fault_waits_the_first_delay(self):
        state = after_fault_stop(FaultReenableState(), 10.0, POLICY)
        self.assertFalse(is_attempt_due(state, 10.9))
        self.assertTrue(is_attempt_due(state, 11.0))
        self.assertEqual(state.quick_refault_times, ())

    def test_attempt_clears_the_due_time(self):
        state = after_fault_stop(FaultReenableState(), 10.0, POLICY)
        state = after_attempt(state, 11.0)
        self.assertFalse(is_attempt_due(state, 100.0))

    def test_quick_refaults_double_the_delay(self):
        state = after_fault_stop(FaultReenableState(), 0.0, POLICY)
        now = 1.0
        waits = []
        for _ in range(4):
            state = quick_refault_cycle(state, now)
            fault_at = now + 1.0
            waits.append(state.next_attempt_at - fault_at)
            now = state.next_attempt_at
        self.assertEqual(waits, [2.0, 4.0, 8.0, 10.0])
        self.assertFalse(state.has_given_up)

    def test_gives_up_at_the_fifth_quick_refault(self):
        state = after_fault_stop(FaultReenableState(), 0.0, POLICY)
        now = 1.0
        for _ in range(5):
            self.assertFalse(state.has_given_up)
            state = quick_refault_cycle(state, now)
            now = (state.next_attempt_at or now) + 0.0
        self.assertTrue(state.has_given_up)
        self.assertFalse(is_attempt_due(state, now + 1000.0))

    def test_attempt_that_never_reaches_active_counts_as_a_quick_refault(self):
        state = after_fault_stop(FaultReenableState(), 0.0, POLICY)
        state = after_attempt(state, 1.0)
        state = after_attempt_failed(state, 2.5, POLICY)
        self.assertEqual(len(state.quick_refault_times), 1)
        self.assertEqual(state.next_attempt_at, 2.5 + 2.0)

    def test_long_active_run_starts_the_count_again(self):
        state = after_fault_stop(FaultReenableState(), 0.0, POLICY)
        state = quick_refault_cycle(state, 1.0)
        state = quick_refault_cycle(state, state.next_attempt_at)
        self.assertEqual(len(state.quick_refault_times), 2)
        state = after_attempt(state, 20.0)
        state = after_active(state, 20.2)
        state = after_fault_stop(state, 20.2 + POLICY.quick_refault_s, POLICY)
        self.assertEqual(state.quick_refault_times, ())
        self.assertEqual(state.next_attempt_at, 20.2 + POLICY.quick_refault_s + 1.0)

    def test_quick_refaults_older_than_the_window_are_forgotten(self):
        state = after_fault_stop(FaultReenableState(), 0.0, POLICY)
        now = 1.0
        for _ in range(4):
            state = quick_refault_cycle(state, now)
            now = state.next_attempt_at
        state = quick_refault_cycle(state, now + POLICY.refault_window_s)
        self.assertFalse(state.has_given_up)
        self.assertEqual(len(state.quick_refault_times), 1)

    def test_fault_after_a_person_enable_is_not_a_quick_refault(self):
        # No attempt of this path was running: the fault is a first one.
        state = after_fault_stop(FaultReenableState(), 0.0, POLICY)
        state = quick_refault_cycle(state, 1.0)
        state = FaultReenableState()  # A person's enable resets the state.
        state = after_fault_stop(state, 50.0, POLICY)
        self.assertEqual(state.quick_refault_times, ())
        self.assertEqual(state.next_attempt_at, 51.0)

    def test_active_without_an_attempt_changes_nothing(self):
        state = FaultReenableState()
        self.assertEqual(after_active(state, 3.0), state)

    def test_active_is_noted_once(self):
        state = after_attempt(FaultReenableState(), 1.0)
        state = after_active(state, 1.2)
        self.assertEqual(after_active(state, 5.0).active_since, 1.2)


if __name__ == "__main__":
    unittest.main()
