import math

from nuuops_sim.model import RobotBodySpec
from nuuops_sim.port import SensorPort
from nuuops_sim.service.corridor_obstacle_finder import CorridorObstacleFinder
from nuuops_sim.service.stopping_distance_model import StoppingDistanceModel

NO_LIMIT_MM_S = math.inf


class ObstacleSpeedLimiter:
    """Highest linear speed whose stopping distance fits in the gap to the nearest laser hit.

    Shared by route following and keyboard driving: the LD-90 laser safety stops the robot
    the same way in both.
    """

    def __init__(
        self,
        body: RobotBodySpec,
        sensors: SensorPort,
        laser_names: tuple[str, ...],
        stopping: StoppingDistanceModel,
        *,
        side_clearance_mm: float = 0.0,
    ) -> None:
        lasers_by_name = {laser.name: laser for laser in body.lasers}
        unknown_names = [name for name in laser_names if name not in lasers_by_name]
        if unknown_names:
            msg = f"laser_names {unknown_names} are not in the body spec"
            raise ValueError(msg)
        self._sensors = sensors
        self._lasers = tuple(lasers_by_name[name] for name in laser_names)
        self._stopping = stopping
        self._finder = CorridorObstacleFinder(body, side_clearance_mm=side_clearance_mm)

    def max_speed_mm_s(self, bearing_deg: float) -> float:
        """bearing_deg is the travel direction in the robot frame, 0 is straight ahead."""
        try:
            nearest_obstacle_mm = self._nearest_obstacle_mm(bearing_deg)
        except RuntimeError:
            # Fail closed: before the first scan nobody knows the corridor is clear.
            return 0.0
        if nearest_obstacle_mm is None:
            return NO_LIMIT_MM_S
        return self._stopping.max_speed_mm_s(nearest_obstacle_mm)

    def travel_limit_mm(self, bearing_deg: float) -> float:
        """How far the robot can still drive toward bearing_deg before it must stand.

        0 before the first scan, to fail closed.
        """
        try:
            nearest_obstacle_mm = self._nearest_obstacle_mm(bearing_deg)
        except RuntimeError:
            return 0.0
        if nearest_obstacle_mm is None:
            return math.inf
        return max(0.0, nearest_obstacle_mm - self._stopping.stopping_distance_mm(0.0))

    def is_blocked(self, bearing_deg: float) -> bool:
        """A seen hit is too close to move toward bearing_deg. False before the first scan."""
        try:
            nearest_obstacle_mm = self._nearest_obstacle_mm(bearing_deg)
        except RuntimeError:
            return False
        if nearest_obstacle_mm is None:
            return False
        return nearest_obstacle_mm <= self._stopping.stopping_distance_mm(0.0)

    def _nearest_obstacle_mm(self, bearing_deg: float) -> float | None:
        gaps_mm = [
            gap_mm
            for laser in self._lasers
            if (
                gap_mm := self._finder.nearest_mm(
                    self._sensors.latest_scan(laser.name), laser, bearing_deg
                )
            )
            is not None
        ]
        return min(gaps_mm, default=None)
