from abc import ABC, abstractmethod


class ArnetFaultTarget(ABC):
    """Faults on the ArNetworking connection. Only the scenario layer calls it."""

    @abstractmethod
    def repeat_scan_reply(self, laser_name: str, count: int) -> None:
        """Send the last scan payload again in place of the next count timed scan replies.

        Acts on each session that is open now. KeyError if the laser has no scan request.
        """

    @abstractmethod
    def delay_output(self, delay_ms: int, duration_s: float) -> None:
        """Hold each packet made in the next duration_s for delay_ms of virtual time."""
