DEFAULT_TICK_US = 100_000
US_PER_SECOND = 1_000_000


class SimClock:
    """Virtual time in integer microseconds, so long runs never drift."""

    def __init__(self, tick_us: int = DEFAULT_TICK_US) -> None:
        if tick_us <= 0:
            msg = "tick_us must be positive"
            raise ValueError(msg)
        self._tick_us = tick_us
        self._tick_count = 0

    def advance(self) -> int:
        self._tick_count += 1
        return self.now_us()

    def now_us(self) -> int:
        return self._tick_count * self._tick_us

    def now_s(self) -> float:
        return self.now_us() / US_PER_SECOND

    def tick_count(self) -> int:
        return self._tick_count

    def tick_us(self) -> int:
        return self._tick_us
