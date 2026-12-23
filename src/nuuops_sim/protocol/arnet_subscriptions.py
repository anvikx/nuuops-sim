from collections.abc import Callable

from nuuops_sim.protocol.period_timer import PeriodTimer

MS_PER_S = 1000.0
# Interval values of a client REQUEST.
INTERVAL_EVERY_STEP_MS = 0
INTERVAL_ON_CHANGE_MS = -1


class ArnetSubscriptions:
    """The periodic requests of one session, in virtual time.

    A request has one interval. A new REQUEST for the same command replaces the old one.

    * interval above 0: a reply each time that much virtual time passed. An interval shorter
      than a tick gives one reply for each tick, never a burst.
    * interval 0: a reply on each step.
    * interval -1: a reply only when the payload differs from the last one sent.
    * interval below -1: ignored.

    The first reply of a new request comes on the next step.
    """

    def __init__(self) -> None:
        # None is "each step". Insertion order is the send order.
        self._timers_by_command: dict[int, PeriodTimer | None] = {}
        self._is_first_reply_pending: set[int] = set()
        self._last_payload_by_command: dict[int, bytes | None] = {}
        self._last_timed_payload_by_command: dict[int, bytes] = {}
        self._repeat_remaining_by_command: dict[int, int] = {}

    def request(self, command: int, interval_ms: int) -> None:
        if interval_ms < INTERVAL_ON_CHANGE_MS:
            return

        self.stop(command)
        if interval_ms == INTERVAL_ON_CHANGE_MS:
            self._last_payload_by_command[command] = None
            return

        is_timed = interval_ms > INTERVAL_EVERY_STEP_MS
        self._timers_by_command[command] = PeriodTimer(interval_ms / MS_PER_S) if is_timed else None
        self._is_first_reply_pending.add(command)

    def stop(self, command: int) -> None:
        self._timers_by_command.pop(command, None)
        self._is_first_reply_pending.discard(command)
        self._last_payload_by_command.pop(command, None)
        self._last_timed_payload_by_command.pop(command, None)
        self._repeat_remaining_by_command.pop(command, None)

    def repeat_next(self, command: int, count: int) -> None:
        """Send the last timed payload of command again in place of its next count replies.

        A reply with no earlier timed reply to repeat is new and does not use the count.
        On-change replies are not changed: a repeat is never a change.
        """
        if count <= 0:
            msg = f"count must be positive, got {count}"
            raise ValueError(msg)
        self._repeat_remaining_by_command[command] = count

    def advance(self, dt_s: float, payload_of: Callable[[int], bytes]) -> list[tuple[int, bytes]]:
        """Returns (command, payload) for each reply due after dt_s more of virtual time."""
        replies = []
        for command, timer in self._timers_by_command.items():
            is_first = command in self._is_first_reply_pending
            self._is_first_reply_pending.discard(command)
            if is_first or timer is None or timer.advance(dt_s):
                replies.append((command, self._timed_payload(command, payload_of)))

        for command, last_payload in self._last_payload_by_command.items():
            payload = payload_of(command)
            if payload != last_payload:
                self._last_payload_by_command[command] = payload
                replies.append((command, payload))
        return replies

    def _timed_payload(self, command: int, payload_of: Callable[[int], bytes]) -> bytes:
        last_payload = self._last_timed_payload_by_command.get(command)
        if self._repeat_remaining_by_command.get(command, 0) > 0 and last_payload is not None:
            self._repeat_remaining_by_command[command] -= 1
            return last_payload

        payload = payload_of(command)
        self._last_timed_payload_by_command[command] = payload
        return payload
