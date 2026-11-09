from abc import ABC, abstractmethod


class NavigationFaultTarget(ABC):
    """Faults on navigation. Only the scenario layer calls it."""

    @abstractmethod
    def block_goal(self, goal_name: str) -> None:
        """Every later goto to goal_name fails; KeyError for an unknown goal."""

    @abstractmethod
    def fail_next_drive(self) -> None:
        """The next goto or gotoPoint fails as if no path exists."""

    @abstractmethod
    def raise_estop(self, hold_s: float) -> None:
        """Press the E-stop for hold_s of virtual time, then release it."""
