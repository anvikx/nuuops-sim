from nuuops_sim.protocol.outbound_line import OutboundLine

_US_PER_MS = 1_000
_US_PER_SECOND = 1_000_000
# A reorder fault must not hold a line forever on a quiet connection. Every wait has a bound.
REORDER_HOLD_LIMIT_US = 1_000_000


class ArclOutbox:
    """Lines wait here until their virtual send time, then the connection faults act on them.

    Virtual time is the time of the last release_due call. Lines queued during a tick get
    that stamp, so a delay window is accurate to one tick.
    """

    def __init__(self) -> None:
        self._pending: list[OutboundLine] = []
        self._now_us = 0
        self._delay_us = 0
        self._delay_until_us = 0
        self._drop_remaining = 0
        self._reorder_remaining = 0
        self._held: list[OutboundLine] = []
        self._hold_started_us = 0

    def enqueue(self, session_id: str, text: str) -> None:
        delay_us = self._delay_us if self._now_us < self._delay_until_us else 0
        self._pending.append(OutboundLine(self._now_us + delay_us, session_id, text))

    def delay_output(self, delay_ms: int, duration_s: float) -> None:
        if delay_ms < 0 or duration_s < 0:
            msg = "delay_ms and duration_s must not be negative"
            raise ValueError(msg)
        self._delay_us = delay_ms * _US_PER_MS
        self._delay_until_us = self._now_us + round(duration_s * _US_PER_SECOND)

    def drop_next_lines(self, count: int) -> None:
        self._drop_remaining += self._checked_count(count)

    def reorder_next_lines(self, count: int) -> None:
        """Hold the next count due lines, then release them reversed.

        If fewer arrive, the held lines go out reversed once REORDER_HOLD_LIMIT_US of virtual
        time has passed since the first one was held, and the fault ends.
        """
        self._reorder_remaining += self._checked_count(count)

    def release_due(self, now_us: int) -> list[OutboundLine]:
        """Lines to write now, in wire order. Dropped lines are gone, held lines stay."""
        self._now_us = now_us
        due = [line for line in self._pending if line.due_us <= now_us]
        self._pending = [line for line in self._pending if line.due_us > now_us]
        # sort is stable, so lines with equal due time keep their queue order.
        due.sort(key=lambda line: line.due_us)

        released: list[OutboundLine] = []
        for line in due:
            released.extend(self._apply_faults(line))
        released.extend(self._release_expired_hold())
        return released

    def _checked_count(self, count: int) -> int:
        if count < 0:
            msg = "count must not be negative"
            raise ValueError(msg)
        return count

    def _apply_faults(self, line: OutboundLine) -> list[OutboundLine]:
        if self._drop_remaining > 0:
            self._drop_remaining -= 1
            return []
        if self._reorder_remaining == 0:
            return [line]

        return self._hold(line)

    def _hold(self, line: OutboundLine) -> list[OutboundLine]:
        if not self._held:
            self._hold_started_us = self._now_us
        self._held.append(line)
        self._reorder_remaining -= 1
        if self._reorder_remaining > 0:
            return []

        return self._take_held()

    def _release_expired_hold(self) -> list[OutboundLine]:
        if not self._held or self._now_us - self._hold_started_us < REORDER_HOLD_LIMIT_US:
            return []

        return self._take_held()

    def _take_held(self) -> list[OutboundLine]:
        released = self._held[::-1]
        self._held = []
        self._reorder_remaining = 0
        return released
