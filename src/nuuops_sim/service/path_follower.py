import math

import numpy as np

from nuuops_sim.model import Pose, RobotBodySpec, Twist
from nuuops_sim.model.angle import wrap_deg
from nuuops_sim.port import SensorPort
from nuuops_sim.service.footprint_sweep import FootprintSweep
from nuuops_sim.service.laser_hit_mapper import LaserHitMapper
from nuuops_sim.service.obstacle_speed_limiter import ObstacleSpeedLimiter
from nuuops_sim.service.path_cursor import PathCursor
from nuuops_sim.service.planned_path import PlannedPath
from nuuops_sim.service.stopping_distance_model import StoppingDistanceModel

DEFAULT_LOOKAHEAD_DISTANCE_MM = 600.0
DEFAULT_TURN_IN_PLACE_THRESHOLD_DEG = 45.0
HEADING_GAIN_PER_S = 2.0
# Assumed: the ARAM local planner search is not published. An odd count keeps the straight arc.
CURVATURE_COUNT = 13


class PathFollower:
    """Pure pursuit toward a point `lookahead_distance_mm` ahead on the path.

    Pure pursuit because it is stateless and smooth on the corner points the planner gives.
    Above the turn threshold it turns in place first, because the LD-90 turns on the spot and
    a lookahead point behind the robot would give a wide arc into walls.

    Linear speed is capped so that the stopping distance (see StoppingDistanceModel) still fits
    in the gap to the nearest obstacle in the corridor ahead of the heading. Plain braking,
    without clearance, slows the robot into the path end, and into each turn ahead to the speed
    it takes that turn at. Turning is allowed while blocked: a
    pivot does not close the gap, and without it a robot facing a blocked path could never line
    up with a way around.

    Each drive arc must pass FootprintSweep. When the pure pursuit arc does not, the follower
    takes the clear arc whose curvature is nearest, at the speed of that arc: a straight arc
    beside an obstacle is not slowed by the turn it cannot take. When none is clear it stops and
    turns toward the path, and SecsToFail decides, as when the ARAM local planner finds no safe
    path.
    A turn in place must pass FootprintSweep as well, over the full heading error, or the
    robot stands. It starts only once the robot stands, because the sweep checks a turn on the
    spot.
    """

    # Five collaborators, and two tuning values that are keyword only with defaults.
    def __init__(  # noqa: PLR0913
        self,
        body: RobotBodySpec,
        sensors: SensorPort,
        laser_names: tuple[str, ...],
        stopping: StoppingDistanceModel,
        sweep: FootprintSweep,
        *,
        lookahead_distance_mm: float = DEFAULT_LOOKAHEAD_DISTANCE_MM,
        turn_in_place_threshold_deg: float = DEFAULT_TURN_IN_PLACE_THRESHOLD_DEG,
    ) -> None:
        if lookahead_distance_mm <= 0 or turn_in_place_threshold_deg <= 0:
            msg = "lookahead_distance_mm and turn_in_place_threshold_deg must be positive"
            raise ValueError(msg)
        self._body = body
        self._stopping = stopping
        self._limiter = ObstacleSpeedLimiter(body, sensors, laser_names, stopping)
        self._sweep = sweep
        self._hit_mapper = LaserHitMapper(
            sensors, tuple(laser for laser in body.lasers if laser.name in laser_names)
        )
        # 2 / lookahead is the pure pursuit curvature toward a lookahead point square to the side.
        # Tighter arcs are circles on the spot, which pass the sweep but never reach the path.
        max_curvature_per_mm = 2.0 / lookahead_distance_mm
        self._curvatures_per_mm = np.linspace(
            -max_curvature_per_mm, max_curvature_per_mm, CURVATURE_COUNT
        )
        self._lookahead_distance_mm = lookahead_distance_mm
        self._turn_in_place_threshold_deg = turn_in_place_threshold_deg

    def twist_toward(self, path: PlannedPath, pose: Pose, speed_mm_s: float) -> Twist:
        """speed_mm_s is the measured linear speed. The robot can only brake from it."""
        cursor = PathCursor(path)
        heading_error_deg = self._heading_error_deg(cursor, pose)
        angular_deg_s = self._angular_deg_s(heading_error_deg)
        if abs(heading_error_deg) >= self._turn_in_place_threshold_deg:
            return self._pivot(angular_deg_s, heading_error_deg, speed_mm_s)

        remaining_mm = cursor.remaining_mm(pose.x_mm, pose.y_mm)
        # Braking acts along the heading, so the stopping distance is checked there.
        speed_cap_mm_s = min(
            self._braking_speed_mm_s(remaining_mm),
            self._turns_speed_mm_s(cursor, pose),
            self._limiter.max_speed_mm_s(0.0),
        )
        # The robot stops at the path end or before the obstacle ahead, so the arc stops there.
        # But it brakes only at the deceleration limit, so the arc never ends before it can stand.
        planned_mm = min(
            self._lookahead_distance_mm, remaining_mm, self._limiter.travel_limit_mm(0.0)
        )
        arc_mm = max(planned_mm, self._braking_distance_mm(speed_mm_s))
        clear_arc = self._clear_arc(self._curvature_per_mm(angular_deg_s), speed_cap_mm_s, arc_mm)
        if clear_arc is None:
            return self._pivot(angular_deg_s, heading_error_deg, speed_mm_s)
        return clear_arc

    def is_blocked(self, path: PlannedPath, pose: Pose) -> bool:
        """The lasers see an obstacle inside the stopping distance toward the lookahead point."""
        return self._limiter.is_blocked(self._heading_error_deg(PathCursor(path), pose))

    def _clear_arc(
        self, preferred_per_mm: float, speed_cap_mm_s: float, arc_mm: float
    ) -> Twist | None:
        """The clear arc with the curvature nearest preferred_per_mm, at the speed it allows."""
        hits_mm = self._hit_mapper.robot_hits_mm()
        curvatures_per_mm = sorted(
            (preferred_per_mm, *self._curvatures_per_mm),
            key=lambda curvature_per_mm: abs(curvature_per_mm - preferred_per_mm),
        )
        for curvature_per_mm in curvatures_per_mm:
            linear_mm_s = min(speed_cap_mm_s, self._arc_speed_mm_s(float(curvature_per_mm)))
            if linear_mm_s <= 0.0:
                continue
            angular_deg_s = math.degrees(float(curvature_per_mm) * linear_mm_s)
            candidate = Twist(linear_mm_s, angular_deg_s)
            if self._sweep.is_clear(hits_mm, candidate, arc_mm):
                return candidate
        return None

    def _turn_in_place_rate_rad_s(self) -> float:
        """The turn rate at the turn in place threshold. Linear speed falls to 0 there."""
        return math.radians(HEADING_GAIN_PER_S * self._turn_in_place_threshold_deg)

    def _curvature_per_mm(self, angular_deg_s: float) -> float:
        """Curvature of the arc the follower drives at this turn rate, speed limits not applied.

        The speed falls in a straight line from the maximum at no turn to 0 at the turn in place
        rate, so the robot does not swing wide in sharp turns.
        """
        alignment = 1.0 - abs(math.radians(angular_deg_s)) / self._turn_in_place_rate_rad_s()
        return math.radians(angular_deg_s) / (self._body.max_linear_velocity_mm_s * alignment)

    def _arc_speed_mm_s(self, curvature_per_mm: float) -> float:
        """The speed _curvature_per_mm gives for this curvature, inside the turn rate limit."""
        max_linear_mm_s = self._body.max_linear_velocity_mm_s
        speed_mm_s = max_linear_mm_s / (
            1.0 + max_linear_mm_s * abs(curvature_per_mm) / self._turn_in_place_rate_rad_s()
        )
        if curvature_per_mm == 0.0:
            return speed_mm_s
        max_turn_rad_s = math.radians(self._body.max_angular_velocity_deg_s)
        return min(speed_mm_s, max_turn_rad_s / abs(curvature_per_mm))

    def _pivot(self, angular_deg_s: float, heading_error_deg: float, speed_mm_s: float) -> Twist:
        """Turn in place toward the path, or stand when the turn swings a corner into a hit.

        Previously it turned while the body still slid, which bent the slide off the arc the
        sweep had checked. Now it brakes straight first, along the last checked arc's heading.
        """
        if speed_mm_s > 0.0:
            return Twist(0.0, 0.0)
        if self._sweep.is_turn_clear(self._hit_mapper.robot_hits_mm(), heading_error_deg):
            return Twist(0.0, angular_deg_s)
        return Twist(0.0, 0.0)

    def _heading_error_deg(self, cursor: PathCursor, pose: Pose) -> float:
        """Turn from the heading to the lookahead point, in the robot frame."""
        target_x_mm, target_y_mm = cursor.point_ahead_mm(
            pose.x_mm, pose.y_mm, self._lookahead_distance_mm
        )
        bearing_deg = math.degrees(math.atan2(target_y_mm - pose.y_mm, target_x_mm - pose.x_mm))
        return wrap_deg(bearing_deg - pose.heading_deg)

    def _angular_deg_s(self, heading_error_deg: float) -> float:
        limit_deg_s = self._body.max_angular_velocity_deg_s
        return max(-limit_deg_s, min(limit_deg_s, HEADING_GAIN_PER_S * heading_error_deg))

    def _turns_speed_mm_s(self, cursor: PathCursor, pose: Pose) -> float:
        """Highest speed that still slows to the turn speed at each turn ahead.

        Previously the follower saw a turn only at the lookahead point, but the body brakes
        only at the deceleration limit. It came into a bend too fast for any arc but the
        straight one to clear the braking distance, and left the path. At a turn of the turn in
        place threshold the turn speed is 0, so it stops there as at the path end.
        """
        horizon_mm = self._braking_distance_mm(self._body.max_linear_velocity_mm_s)
        turns_deg = cursor.turns_ahead_deg(pose, self._lookahead_distance_mm, horizon_mm)
        return min(
            (
                math.hypot(self._aligned_speed_mm_s(turn_deg), self._braking_speed_mm_s(ahead_mm))
                for ahead_mm, turn_deg in turns_deg
            ),
            default=math.inf,
        )

    def _aligned_speed_mm_s(self, heading_error_deg: float) -> float:
        """The speed _arc_speed_mm_s gives at this heading error, 0 at the turn threshold."""
        turn_rad_s = abs(math.radians(self._angular_deg_s(heading_error_deg)))
        alignment = max(0.0, 1.0 - turn_rad_s / self._turn_in_place_rate_rad_s())
        return self._body.max_linear_velocity_mm_s * alignment

    def _braking_distance_mm(self, speed_mm_s: float) -> float:
        return speed_mm_s**2 / (2.0 * self._stopping.linear_deceleration_mm_s2)

    def _braking_speed_mm_s(self, gap_mm: float) -> float:
        """Highest speed that still stops within gap_mm at the deceleration limit."""
        return math.sqrt(2.0 * self._stopping.linear_deceleration_mm_s2 * max(0.0, gap_mm))
