from abc import ABC, abstractmethod

from nuuops_sim.model.robot_telemetry import RobotTelemetry


class TelemetryPort(ABC):
    """Read-only robot state for protocol servers."""

    @abstractmethod
    def snapshot(self) -> RobotTelemetry:
        """One consistent view of the robot at a single tick."""
