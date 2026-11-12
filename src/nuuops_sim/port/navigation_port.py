from abc import ABC, abstractmethod

from nuuops_sim.event import NavigationEventListener
from nuuops_sim.model import PatrolMode, Pose, RobotTask, Twist


class NavigationPort(ABC):
    """What protocol servers may ask the robot to do."""

    @abstractmethod
    def go_to_goal(self, goal_name: str) -> None:
        """Start a goal; raises KeyError for an unknown goal name."""

    @abstractmethod
    def go_to_point(self, target: Pose) -> None: ...

    @abstractmethod
    def patrol(self, route_name: str, mode: PatrolMode) -> None:
        """Start a route; raises KeyError for an unknown route name."""

    @abstractmethod
    def dock(self) -> None: ...

    @abstractmethod
    def undock(self) -> None: ...

    @abstractmethod
    def drive_velocity(self, twist: Twist) -> None:
        """Direct drive (ARCL ratioDrive); cancels the current goal."""

    @abstractmethod
    def do_task(self, task: RobotTask) -> None:
        """ARCL doTask; cancels the current goal. A refused task fails with an event."""

    @abstractmethod
    def stop(self) -> None:
        """Stop motion and keep the queue; does nothing when idle."""

    @abstractmethod
    def cancel(self) -> None:
        """Drop the current goal and the queue; does nothing when idle."""

    @abstractmethod
    def add_listener(self, listener: NavigationEventListener) -> None: ...
