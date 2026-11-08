import pytest

from nuuops_sim.runtime import SimClock


def test_ten_ticks_are_exact():
    clock = SimClock()
    for _ in range(10):
        clock.advance()
    assert clock.now_us() == 1_000_000
    assert clock.now_s() == 1.0
    assert clock.tick_count() == 10


def test_no_drift_over_an_hour():
    clock = SimClock()
    for _ in range(36000):
        last = clock.advance()
    assert last == 3_600_000_000
    assert clock.tick_us() == 100_000


def test_rejects_non_positive_tick():
    with pytest.raises(ValueError, match="positive"):
        SimClock(0)
