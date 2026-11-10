import pytest

from nuuops_sim.protocol.period_timer import PeriodTimer

TICK_S = 0.1


def _due_ticks(timer: PeriodTimer, tick_count: int) -> list[int]:
    return [tick for tick in range(1, tick_count + 1) if timer.advance(TICK_S)]


def test_period_is_due_on_the_tick_that_completes_it() -> None:
    # 50 ticks of 0.1 s sum to a little under 5 s. Without the tolerance the period slips a tick.
    assert _due_ticks(PeriodTimer(5.0), 100) == [50, 100]


def test_long_pause_gives_one_due_period_not_a_burst() -> None:
    timer = PeriodTimer(0.2)

    assert timer.advance(3.0)
    assert _due_ticks(timer, 4) == [2, 4]


def test_restart_starts_a_full_period_again() -> None:
    timer = PeriodTimer(0.3)
    timer.advance(0.2)

    timer.restart()

    assert _due_ticks(timer, 3) == [3]


@pytest.mark.parametrize("period_s", [0.0, -1.0])
def test_period_must_be_positive(period_s: float) -> None:
    with pytest.raises(ValueError, match="period_s"):
        PeriodTimer(period_s)
