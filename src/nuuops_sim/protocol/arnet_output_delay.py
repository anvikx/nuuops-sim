_US_PER_MS = 1_000
_US_PER_SECOND = 1_000_000


class ArnetOutputDelay:
    """The send clock of the ArNetworking server and its delay window, shared by all sessions.

    The clock counts the virtual time of the server steps, because a step has no stamp. A
    packet made between two steps gets the time of the last step.
    """

    def __init__(self) -> None:
        self._now_us = 0
        self._delay_us = 0
        self._delay_until_us = 0

    @property
    def now_us(self) -> int:
        return self._now_us

    def advance(self, dt_s: float) -> None:
        self._now_us += round(dt_s * _US_PER_SECOND)

    def start(self, delay_ms: int, duration_s: float) -> None:
        """Delay each packet made up to duration_s from now. A new call replaces the window."""
        if delay_ms <= 0 or duration_s <= 0:
            msg = f"delay_ms and duration_s must be positive, got {delay_ms} and {duration_s}"
            raise ValueError(msg)
        self._delay_us = delay_ms * _US_PER_MS
        self._delay_until_us = self._now_us + round(duration_s * _US_PER_SECOND)

    def due_us(self) -> int:
        """When a packet made now can go to the socket."""
        # Inclusive end: the packets of the tick that ends at the window end are still late.
        is_in_window = self._now_us <= self._delay_until_us
        return self._now_us + (self._delay_us if is_in_window else 0)
