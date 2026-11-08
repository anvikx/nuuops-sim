import math

from nuuops_sim.model import Pose, RobotBodySpec, Twist
from nuuops_sim.model.angle import wrap_deg
from nuuops_sim.port import SensorPort
from nuuops_sim.service.corridor_obstacle_finder import CorridorObstacleFinder
from nuuops_sim.service.path_cursor import PathCursor
from nuuops_sim.service.planned_path import PlannedPath
from nuuops_sim.service.stopping_distance_model import StoppingDistanceModel

DEFAULT_LOOKAHEAD_DISTANCE_MM = 600.0
DEFAULT_TURN_IN_PLACE_THRESHOLD_DEG = 45.0
HEADING_GAIN_PER_S = 2.0
NO_LIMIT_MM_S = math.inf


class PathFollower:
    """Pure pursuit toward a point `lookahead_distance_mm` ahead on the path.

    Pure pursuit because it is stateless and smooth on the corner points the planner gives.
    Above the turn threshold it turns in place first, because the LD-90 turns on the spot and
    a lookahead point behind the robot would give a wide arc into walls.

    Linear speed is capped so that the stopping distance (see StoppingDistanceModel) still fits
    in the gap to the nearest obstacle in the corridor. Plain braking, without clearance, slows
    the robot into the path end. Turning is allowed while blocked: a pivot does not close the gap,
    and without it a robot facing a blocked path could never line up with a way around.
    """

    def __init__(
        self,
        body: RobotBodySpec,
        sensors: SensorPort,
        laser_names: tuple[str, ...],
        stopping: StoppingDistanceModel,
        *,
        lookahead_distance_mm: float = DEFAULT_LOOKAHEAD_DISTANCE_MM,
        turn_in_place_threshold_deg: float = DEFAULT_TURN_IN_PLACE_THRESHOLD_DEG,
    ) -> None:
        if lookahead_distance_mm <= 0 or turn_in_place_threshold_deg <= 0:
            msg = "lookahead_distance_mm and turn_in_place_threshold_deg must be positive"
            raise ValueError(msg)
        lasers_by_name = {laser.name: laser for laser in body.lasers}
        unknown_names = [name for name in laser_names if name not in lasers_by_name]
        if unknown_names:
            msg = f"laser_names {unknown_names} are not in the body spec"
            raise ValueError(msg)
        self._body = body
        self._sensors = sensors
        self._lasers = tuple(lasers_by_name[name] for name in laser_names)
        self._stopping = stopping
        self._lookahead_distance_mm = lookahead_distance_mm
        self._turn_in_place_threshold_deg = turn_in_place_threshold_deg
        self._finder = CorridorObstacleFinder(body)

    def twist_toward(self, path: PlannedPath, pose: Pose) -> Twist:
        cursor = PathCursor(path)
        target_x_mm, target_y_mm = cursor.point_ahead_mm(
            pose.x_mm, pose.y_mm, self._lookahead_distance_mm
        )
        bearing_deg = math.degrees(math.atan2(target_y_mm - pose.y_mm, target_x_mm - pose.x_mm))
        heading_error_deg = wrap_deg(bearing_deg - pose.heading_deg)
        angular_deg_s = self._angular_deg_s(heading_error_deg)

        alignment = 1.0 - abs(heading_error_deg) / self._turn_in_place_threshold_deg
        if alignment <= 0.0:
            return Twist(0.0, angular_deg_s)

        linear_mm_s = min(
            self._body.max_linear_velocity_mm_s * alignment,
            self._braking_speed_mm_s(cursor.remaining_mm(pose.x_mm, pose.y_mm)),
            self._obstacle_speed_mm_s(heading_error_deg),
        )
        return Twist(linear_mm_s, angular_deg_s)

    def _angular_deg_s(self, heading_error_deg: float) -> float:
        limit_deg_s = self._body.max_angular_velocity_deg_s
        return max(-limit_deg_s, min(limit_deg_s, HEADING_GAIN_PER_S * heading_error_deg))

    def _braking_speed_mm_s(self, gap_mm: float) -> float:
        """Highest speed that still stops within gap_mm at the deceleration limit."""
        return math.sqrt(2.0 * self._stopping.linear_deceleration_mm_s2 * max(0.0, gap_mm))

    def _obstacle_speed_mm_s(self, bearing_deg: float) -> float:
        try:
            nearest_obstacle_mm = self._nearest_obstacle_mm(bearing_deg)
        except RuntimeError:
            # Fail closed: before the first scan nobody knows the corridor is clear.
            return 0.0
        if nearest_obstacle_mm is None:
            return NO_LIMIT_MM_S
        return self._stopping.max_speed_mm_s(nearest_obstacle_mm)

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
