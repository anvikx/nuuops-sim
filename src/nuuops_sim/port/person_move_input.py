from abc import ABC, abstractmethod

from nuuops_sim.model import PersonMoveRequest


class PersonMoveInput(ABC):
    """Walk keys held in the sim window. The engine reads them, the obstacle layer acts.

    The keys walk the person only from claim_keys() until free_keys(). At all other times
    they belong to the robot.
    """

    @abstractmethod
    def sample(self) -> PersonMoveRequest:
        """Returns the keys held for the coming obstacle step, or no key while unclaimed.

        Call it once for each step while the keys are claimed.
        """

    @abstractmethod
    def release(self) -> None:
        """Drops every held key, so nothing moves until a new key press arrives."""

    @abstractmethod
    def claim_keys(self) -> None:
        """Gives the keys to the person. A key that is down now walks nobody until released."""

    @abstractmethod
    def free_keys(self) -> None:
        """Gives the keys to the robot. A key that is down now drives nothing until released."""
