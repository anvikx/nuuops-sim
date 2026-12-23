import numpy as np

from nuuops_sim.model import LaserScan, LaserSpec, RangePoints
from nuuops_sim.port import RangeDevicePort, SensorPort
from nuuops_sim.service.ignored_sectors import is_ignored


class RangeDeviceReader(RangeDevicePort):
    """Turns each new laser scan into map points, once, with the pose of the scan tick.

    Tick step after the sensors. The robot pose changes only in the engine step, and the
    sensor step follows it in the same tick, so the localization pose read in step() is
    the pose the scan was measured from. The points of a scan are then kept until the
    next scan of that laser: a client that reads late gets the points where they were
    measured, not moved to the pose of a later tick.
    """

    def __init__(self, sensors: SensorPort, lasers: tuple[LaserSpec, ...]) -> None:
        self._sensors = sensors
        self._lasers = {laser.name: laser for laser in lasers}
        self._scan_by_device: dict[str, LaserScan] = {}
        self._points_by_device: dict[str, RangePoints] = {}

    def step(self, dt_s: float) -> None:  # noqa: ARG002
        for laser in self._lasers.values():
            self._refresh(laser)

    def device_names(self) -> tuple[str, ...]:
        return tuple(self._lasers)

    def current_points(self, device_name: str) -> RangePoints:
        if device_name not in self._lasers:
            msg = f"unknown range device {device_name!r}, known devices: {sorted(self._lasers)}"
            raise KeyError(msg)
        # Also refreshed here: a client can ask after the sensor prime and before tick 1.
        return self._refresh(self._lasers[device_name])

    def _refresh(self, laser: LaserSpec) -> RangePoints:
        scan = self._sensors.latest_scan(laser.name)
        # Compared by identity, not by stamp: the sensor prime can scan twice at stamp 0.
        if self._scan_by_device.get(laser.name) is scan:
            return self._points_by_device[laser.name]
        points = self._to_map_points(scan, laser)
        self._scan_by_device[laser.name] = scan
        self._points_by_device[laser.name] = points
        return points

    def _to_map_points(self, scan: LaserScan, laser: LaserSpec) -> RangePoints:
        # A beam with no return and a dropped beam both read max range.
        is_sent = (scan.ranges_mm < laser.max_range_mm) & ~is_ignored(scan.angles_deg, laser)
        # Scan angles already include the mount heading, only the mount position is added.
        # The LD-90 sends Laser_1 from the left side to the right, so the scan (angle up)
        # is reversed. The order of Laser_2 on the robot is not measured.
        angles_rad = np.radians(scan.angles_deg[is_sent][::-1])
        ranges_mm = scan.ranges_mm[is_sent][::-1]
        robot_points_mm = np.column_stack(
            [
                laser.mount_x_mm + ranges_mm * np.cos(angles_rad),
                laser.mount_y_mm + ranges_mm * np.sin(angles_rad),
            ]
        )
        pose = self._sensors.localization().pose
        return RangePoints.from_float_mm(laser.name, scan.stamp_us, pose.to_map_mm(robot_points_mm))
