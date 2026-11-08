import asyncio

from nuuops_sim.runtime.pacer import Pacer


class FreeRunPacer(Pacer):
    async def wait_until(self, virtual_now_us: int) -> None:  # noqa: ARG002
        # Yield once so protocol tasks still get loop time.
        await asyncio.sleep(0)
