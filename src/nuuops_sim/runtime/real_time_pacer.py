import asyncio
import time
from collections.abc import Callable

from nuuops_sim.runtime.pacer import Pacer

US_PER_SECOND = 1_000_000


class RealTimePacer(Pacer):
    def __init__(self, wall_clock: Callable[[], float] = time.monotonic) -> None:
        self._wall_clock = wall_clock
        self._wall_anchor_s: float | None = None
        self._virtual_anchor_us = 0

    def start(self, virtual_now_us: int) -> None:
        self._wall_anchor_s = self._wall_clock()
        self._virtual_anchor_us = virtual_now_us

    async def wait_until(self, virtual_now_us: int) -> None:
        # Every path awaits, even with nothing to wait for. A tick slower than its period gave
        # delay <= 0 on every tick, run() never yielded, and the ARCL server never accepted.
        if self._wall_anchor_s is None:
            # First tick anchors wall time; there is nothing to wait for yet.
            self.start(virtual_now_us)
            await asyncio.sleep(0)
            return

        virtual_elapsed_s = (virtual_now_us - self._virtual_anchor_us) / US_PER_SECOND
        wall_elapsed_s = self._wall_clock() - self._wall_anchor_s
        delay_s = virtual_elapsed_s - wall_elapsed_s
        await asyncio.sleep(max(delay_s, 0.0))
