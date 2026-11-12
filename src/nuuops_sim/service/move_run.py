import math

from nuuops_sim.model import MoveTask, Pose, Twist
from nuuops_sim.service.navigation_rules import NavigationRules
from nuuops_sim.service.obstacle_speed_limiter import ObstacleSpeedLimiter

# A float sum of ticks such as 0.1 ten times lands a hair off the hold time.
TIME_TOLERANCE_S = 1e-9
STRAIGHT_AHEAD_DEG = 0.0


class MoveRun:
    """A doTask move straight ahead. It brakes for an obstacle, it never goes around one.

    It fails when it stands blocked for the task fail time. The distance counts along the start
    heading, so a move of 1000 ends 1000 mm ahead of the start pose.
    """

    def __init__(
        self,
        rules: NavigationRules,
        limiter: ObstacleSpeedLimiter,
        linear_deceleration_mm_s2: float,
        task: MoveTask,
        start: Pose,
    ) -> None:
        self._rules = rules
        self._limiter = limiter
        self._deceleration_mm_s2 = linear_deceleration_mm_s2
        self.label = task.label
        self._distance_mm = task.distance_mm
        self._start = start
        self._blocked_s = 0.0

    @property
    def has_failed(self) -> bool:
        return self._blocked_s + TIME_TOLERANCE_S >= self._rules.task_blocked_fail_s

    def twist(self, pose: Pose, dt_s: float) -> Twist:
        if self.is_done(pose):
            return Twist(0.0, 0.0)

        obstacle_room_mm = self._limiter.travel_limit_mm(STRAIGHT_AHEAD_DEG)
        obstacle_speed_mm_s = self._stop_speed_mm_s(obstacle_room_mm, dt_s)
        if obstacle_speed_mm_s <= self._rules.rest_linear_mm_s:
            self._blocked_s += dt_s
            return Twist(0.0, 0.0)

        self._blocked_s = 0.0
        speed_mm_s = min(
            self._rules.task_move_speed_mm_s,
            self._stop_speed_mm_s(self._remaining_mm(pose), dt_s),
            obstacle_speed_mm_s,
        )
        return Twist(speed_mm_s, 0.0)

    def is_done(self, pose: Pose) -> bool:
        return self._remaining_mm(pose) <= self._rules.arrival_position_tolerance_mm

    def _stop_speed_mm_s(self, room_mm: float, dt_s: float) -> float:
        """Highest speed that drives one more tick and still stops inside room_mm.

        The command acts for a full tick before the next one can brake, so the plain braking
        curve sqrt(2 a d) overshoots by up to one tick of travel. This solves
        v dt + v^2 / 2a = room for v.
        """
        if math.isinf(room_mm):
            return math.inf

        deceleration_mm_s2 = self._deceleration_mm_s2
        root = math.sqrt(dt_s * dt_s + 2.0 * max(0.0, room_mm) / deceleration_mm_s2)
        return deceleration_mm_s2 * (root - dt_s)

    def _remaining_mm(self, pose: Pose) -> float:
        heading_rad = math.radians(self._start.heading_deg)
        travelled_mm = (pose.x_mm - self._start.x_mm) * math.cos(heading_rad) + (
            pose.y_mm - self._start.y_mm
        ) * math.sin(heading_rad)
        return self._distance_mm - travelled_mm
