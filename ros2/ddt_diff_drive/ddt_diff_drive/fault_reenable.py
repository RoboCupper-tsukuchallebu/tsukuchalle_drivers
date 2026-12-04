"""When to enable the motors again after the firmware stopped for a motor fault (Issue #48).

Pure: every function takes the time from the caller and returns a new state. The node decides
whether the other conditions hold (a person's enable in force, both motors report no fault).

A quick re-fault is an attempt of this path that never reached ACTIVE, or that faulted again
less than quick_refault_s after reaching ACTIVE. The wait before the next attempt doubles with
each quick re-fault in a row (1, 2, 4, 8, 10, 10 ... s). After max_quick_refaults of them within
refault_window_s the path gives up, so that a motor or wiring that is really broken does not get
current again and again; a person's enable starts it afresh.
"""

from dataclasses import dataclass, replace


@dataclass(frozen=True)
class FaultReenablePolicy:
    # Provisional numbers of Issue #48; the user may change them.
    first_delay_s: float = 1.0
    max_delay_s: float = 10.0
    quick_refault_s: float = 10.0
    refault_window_s: float = 600.0
    max_quick_refaults: int = 5


@dataclass(frozen=True)
class FaultReenableState:
    quick_refault_times: tuple[float, ...] = ()
    next_attempt_at: float | None = None  # None: no fault is waiting to be undone.
    attempt_started_at: float | None = None  # An attempt of this path is running.
    active_since: float | None = None  # The running attempt reached ACTIVE then.
    has_given_up: bool = False


def retry_delay_s(policy: FaultReenablePolicy, quick_refault_count: int) -> float:
    return min(policy.first_delay_s * 2 ** quick_refault_count, policy.max_delay_s)


def _is_quick_refault(state: FaultReenableState, now: float, policy: FaultReenablePolicy) -> bool:
    if state.attempt_started_at is None:
        return False  # The motors were running since a person's enable: a first fault.
    return state.active_since is None or now - state.active_since < policy.quick_refault_s


def after_fault_stop(state: FaultReenableState, now: float,
                     policy: FaultReenablePolicy) -> FaultReenableState:
    """The firmware stopped for a motor fault (seen once per stop)."""
    if _is_quick_refault(state, now, policy):
        recent = tuple(time for time in state.quick_refault_times
                       if now - time < policy.refault_window_s)
        quick_refault_times = recent + (now,)
    else:
        quick_refault_times = ()
    if len(quick_refault_times) >= policy.max_quick_refaults:
        return FaultReenableState(quick_refault_times=quick_refault_times, has_given_up=True)
    delay_s = retry_delay_s(policy, len(quick_refault_times))
    return FaultReenableState(quick_refault_times=quick_refault_times,
                              next_attempt_at=now + delay_s)


def after_attempt_failed(state: FaultReenableState, now: float,
                         policy: FaultReenablePolicy) -> FaultReenableState:
    """An attempt of this path did not reach ACTIVE in time."""
    return after_fault_stop(replace(state, active_since=None), now, policy)


def after_attempt(state: FaultReenableState, now: float) -> FaultReenableState:
    return replace(state, next_attempt_at=None, attempt_started_at=now, active_since=None)


def after_active(state: FaultReenableState, now: float) -> FaultReenableState:
    if state.attempt_started_at is None or state.active_since is not None:
        return state
    return replace(state, active_since=now)


def is_attempt_due(state: FaultReenableState, now: float) -> bool:
    return (not state.has_given_up and state.next_attempt_at is not None
            and now >= state.next_attempt_at)
