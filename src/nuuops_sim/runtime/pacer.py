from abc import ABC, abstractmethod


class Pacer(ABC):
    @abstractmethod
    async def wait_until(self, virtual_now_us: int) -> None:
        """Return when wall time allows the tick at virtual_now_us to run."""
