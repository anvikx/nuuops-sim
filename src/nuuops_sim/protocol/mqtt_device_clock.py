import math
from collections.abc import Callable
from datetime import datetime

MS_PER_SECOND = 1000


class MqttDeviceClock:
    """The robot clock that stamps upd, in epoch ms.

    upd is wall time, like the robot: NuuOps compares it with the last upd on the same topic.
    NuuOps drops a message whose upd is not after that one, and free run sends many messages
    per wall ms, so each topic's stamp is at least the last one plus 1 ms.
    """

    def __init__(self, wall_clock: Callable[[], datetime]) -> None:
        self._wall_clock = wall_clock
        self._offset_ms = 0
        self._last_stamp_ms: dict[str, int] = {}

    def stamp_ms(self, topic: str) -> int:
        device_ms = math.floor(self._wall_clock().timestamp() * MS_PER_SECOND) + self._offset_ms
        last_ms = self._last_stamp_ms.get(topic)
        stamp_ms = device_ms if last_ms is None else max(device_ms, last_ms + 1)
        self._last_stamp_ms[topic] = stamp_ms
        return stamp_ms

    def step_back(self, step_ms: int) -> None:
        """Move the clock back. The per topic floor is cleared too, so the stamps really go
        back, as they do after an NTP correction on the robot.
        """
        if step_ms <= 0:
            msg = f"step_ms must be positive, got {step_ms}"
            raise ValueError(msg)
        self._offset_ms -= step_ms
        self._last_stamp_ms.clear()
