# 50 ticks of 0.1 s sum to 4.999999999999998, so a plain >= would slip a whole tick.
_TIME_EPSILON_S = 1e-9


class PeriodTimer:
    """Counts virtual time and says when a period is due.

    Every whole period is dropped at once, so a long pause gives one due period, not a burst.
    """

    def __init__(self, period_s: float) -> None:
        if period_s <= 0:
            msg = f"period_s must be positive, got {period_s}"
            raise ValueError(msg)
        self._period_s = period_s
        self._elapsed_s = 0.0

    def advance(self, dt_s: float) -> bool:
        """Add dt_s and return True when at least one period is due."""
        self._elapsed_s += dt_s
        if self._elapsed_s < self._period_s - _TIME_EPSILON_S:
            return False

        whole_periods = (self._elapsed_s + _TIME_EPSILON_S) // self._period_s
        self._elapsed_s = max(0.0, self._elapsed_s - whole_periods * self._period_s)
        return True

    def restart(self) -> None:
        self._elapsed_s = 0.0
