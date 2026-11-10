from abc import abstractmethod

from nuuops_sim.protocol.arcl_line_listener import ArclLineListener
from nuuops_sim.scenario.check_outcome import CheckOutcome


class CheckEvaluator(ArclLineListener):
    """One scenario check. It reads the wire as a listener, so it sees ARCL connection faults."""

    @abstractmethod
    def evaluate(self, now_us: int) -> CheckOutcome | None:
        """None while undecided. Once decided, always returns the same outcome."""
