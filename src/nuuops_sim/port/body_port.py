from abc import ABC, abstractmethod

from nuuops_sim.model import Odometry, Twist


class BodyPort(ABC):
    """Drive base. Only the navigation layer calls it."""

    @abstractmethod
    def command_velocity(self, twist: Twist) -> None:
        """Apply twist after limits; the watchdog stops the body if not renewed."""

    @abstractmethod
    def stop(self) -> None:
        """Zero the velocity; does nothing visible when already idle."""

    @abstractmethod
    def emergency_stop(self) -> None:
        """Zero the velocity at the emergency deceleration until the next command_velocity."""

    @abstractmethod
    def odometry(self) -> Odometry: ...
