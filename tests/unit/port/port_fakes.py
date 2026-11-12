from collections.abc import Sequence

from nuuops_sim.event import NavigationEventListener
from nuuops_sim.model import (
    Detection,
    LaserScan,
    LocalizationEstimate,
    Odometry,
    PatrolMode,
    Pose,
    RobotTask,
    RobotTelemetry,
    Twist,
)
from nuuops_sim.port import BodyPort, NavigationPort, SensorPort, TelemetryPort


class FakeSensorPort(SensorPort):
    def __init__(
        self,
        scans: dict[str, LaserScan],
        estimate: LocalizationEstimate,
        seen: Sequence[Detection] = (),
    ) -> None:
        self._scans = scans
        self._estimate = estimate
        self._seen = seen

    def latest_scan(self, laser_name: str) -> LaserScan:
        return self._scans[laser_name]

    def localization(self) -> LocalizationEstimate:
        return self._estimate

    def detections(self) -> Sequence[Detection]:
        return self._seen


class FakeBodyPort(BodyPort):
    def __init__(self, odometry: Odometry) -> None:
        self._odometry = odometry
        self.commanded: list[Twist] = []
        self.stop_count = 0
        self.emergency_stop_count = 0

    def command_velocity(self, twist: Twist) -> None:
        self.commanded.append(twist)

    def stop(self) -> None:
        self.stop_count += 1

    def emergency_stop(self) -> None:
        self.emergency_stop_count += 1

    def odometry(self) -> Odometry:
        return self._odometry


class FakeNavigationPort(NavigationPort):
    """Records each call as (method_name, arguments)."""

    def __init__(self) -> None:
        self.calls: list[tuple[str, tuple[object, ...]]] = []
        self.listeners: list[NavigationEventListener] = []

    def go_to_goal(self, goal_name: str) -> None:
        self.calls.append(("go_to_goal", (goal_name,)))

    def go_to_point(self, target: Pose) -> None:
        self.calls.append(("go_to_point", (target,)))

    def patrol(self, route_name: str, mode: PatrolMode) -> None:
        self.calls.append(("patrol", (route_name, mode)))

    def dock(self) -> None:
        self.calls.append(("dock", ()))

    def undock(self) -> None:
        self.calls.append(("undock", ()))

    def drive_velocity(self, twist: Twist) -> None:
        self.calls.append(("drive_velocity", (twist,)))

    def stop(self) -> None:
        self.calls.append(("stop", ()))

    def cancel(self) -> None:
        self.calls.append(("cancel", ()))

    def do_task(self, task: RobotTask) -> None:
        self.calls.append(("do_task", (task,)))

    def add_listener(self, listener: NavigationEventListener) -> None:
        self.listeners.append(listener)


class FakeTelemetryPort(TelemetryPort):
    def __init__(self, telemetry: RobotTelemetry) -> None:
        self.telemetry = telemetry

    def snapshot(self) -> RobotTelemetry:
        return self.telemetry
