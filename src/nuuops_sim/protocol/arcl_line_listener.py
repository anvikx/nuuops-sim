from abc import ABC, abstractmethod


class ArclLineListener(ABC):
    """Sees each ARCL line at the moment it is written to a client socket.

    Scenario checks and the run log read the wire through this, so they see faults
    (dropped, delayed, reordered lines) exactly as the client does.
    """

    @abstractmethod
    def on_line_sent(self, stamp_us: int, session_id: str, line: str) -> None:
        """line has no line ending; must not block the tick loop."""
