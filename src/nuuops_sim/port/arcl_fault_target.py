from abc import ABC, abstractmethod


class ArclFaultTarget(ABC):
    """Faults on the ARCL connection. Only the scenario layer calls it."""

    @abstractmethod
    def drop_connection(self) -> None:
        """Close every client socket at once; clients must reconnect."""

    @abstractmethod
    def delay_output(self, delay_ms: int, duration_s: float) -> None:
        """Hold each outgoing line delay_ms before sending, for duration_s of virtual time."""

    @abstractmethod
    def drop_next_lines(self, count: int) -> None:
        """Never send the next count outgoing lines."""

    @abstractmethod
    def reorder_next_lines(self, count: int) -> None:
        """Send the next count outgoing lines in reverse order."""
