import pytest

from nuuops_sim.service.progress_timer import ProgressTimer

TIMEOUT_S = 10.0
MARGIN_MM = 100.0
DT_S = 1.0


def advance_for(timer: ProgressTimer, seconds: int, remaining_mm: float) -> None:
    for _ in range(seconds):
        timer.advance(DT_S, remaining_mm)


def test_expires_when_remaining_distance_never_shrinks() -> None:
    timer = ProgressTimer(TIMEOUT_S, MARGIN_MM)
    timer.restart(5000.0)

    advance_for(timer, 9, 5000.0)
    assert not timer.has_expired
    advance_for(timer, 1, 5000.0)

    assert timer.has_expired


def test_progress_by_a_full_margin_restarts_the_clock() -> None:
    timer = ProgressTimer(TIMEOUT_S, MARGIN_MM)
    timer.restart(5000.0)
    advance_for(timer, 9, 5000.0)

    advance_for(timer, 1, 4800.0)
    advance_for(timer, 9, 4800.0)

    assert not timer.has_expired


def test_creep_below_the_margin_does_not_keep_a_stuck_robot_alive() -> None:
    timer = ProgressTimer(TIMEOUT_S, MARGIN_MM)
    timer.restart(5000.0)

    for step in range(10):
        timer.advance(DT_S, 5000.0 - step * 5.0)

    assert timer.has_expired


def test_restart_clears_the_stalled_time() -> None:
    timer = ProgressTimer(TIMEOUT_S, MARGIN_MM)
    timer.restart(5000.0)
    advance_for(timer, 10, 5000.0)

    timer.restart(5000.0)

    assert not timer.has_expired


@pytest.mark.parametrize("remaining_mm", [5100.0, 6000.0])
def test_moving_away_counts_as_no_progress(remaining_mm: float) -> None:
    timer = ProgressTimer(TIMEOUT_S, MARGIN_MM)
    timer.restart(5000.0)

    advance_for(timer, 10, remaining_mm)

    assert timer.has_expired


def test_rebase_keeps_the_stalled_time() -> None:
    # A reroute gives a longer path. A robot that stays blocked must still fail on time.
    timer = ProgressTimer(TIMEOUT_S, MARGIN_MM)
    timer.restart(5000.0)
    advance_for(timer, 9, 5000.0)

    timer.rebase(7000.0)
    advance_for(timer, 1, 7000.0)

    assert timer.has_expired


def test_progress_on_the_rebased_path_restarts_the_clock() -> None:
    timer = ProgressTimer(TIMEOUT_S, MARGIN_MM)
    timer.restart(5000.0)
    advance_for(timer, 9, 5000.0)

    timer.rebase(7000.0)
    advance_for(timer, 1, 6800.0)
    advance_for(timer, 9, 6800.0)

    assert not timer.has_expired
