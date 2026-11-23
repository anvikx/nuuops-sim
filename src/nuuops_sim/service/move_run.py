import math
from collections.abc import Callable

from nuuops_sim.model import MoveTask, Pose, Twist
from nuuops_sim.service.navigation_rules import NavigationRules
from nuuops_sim.service.tick_braking import tick_braking_speed

# A float sum of ticks such as 0.1 ten times lands a hair off the hold time.
TIME_TOLERANCE_S = 1e-9

type TravelRoom = Callable[[float], float]
"""Room left in the travel direction in mm, given the distance travelled so far."""


class MoveRun:
    """A doTask move straight ahead or straight back. It brakes for the room left, it never goes
    around an obstacle.

    It fails when it stands blocked for the task fail time. The distance counts along the start
    heading, so a move of -1000 ends 1000 mm behind the start pose.
    """

    def __init__(
        self,
        rules: NavigationRules,
        linear_deceleration_mm_s2: float,
        task: MoveTask,
        start: Pose,
        *,
        cruise_speed_mm_s: float,
        room: TravelRoom,
    ) -> None:
        self._rules = rules
        self._deceleration_mm_s2 = linear_deceleration_mm_s2
        self.label = task.label
        self._direction = math.copysign(1.0, task.distance_mm)
        self._distance_mm = abs(task.distance_mm)
        self._start = start
        self._cruise_speed_mm_s = cruise_speed_mm_s
        self._room = room
        self._blocked_s = 0.0

    @property
    def has_failed(self) -> bool:
        return self._blocked_s + TIME_TOLERANCE_S >= self._rules.task_blocked_fail_s

    def twist(self, pose: Pose, dt_s: float) -> Twist:
        if self.is_done(pose):
            return Twist(0.0, 0.0)

        travelled_mm = self._travelled_mm(pose)
        room_speed_mm_s = tick_braking_speed(
            self._room(travelled_mm), self._deceleration_mm_s2, dt_s
        )
        if room_speed_mm_s <= self._rules.rest_linear_mm_s:
            self._blocked_s += dt_s
            return Twist(0.0, 0.0)

        self._blocked_s = 0.0
        speed_mm_s = min(
            self._cruise_speed_mm_s,
            tick_braking_speed(self._distance_mm - travelled_mm, self._deceleration_mm_s2, dt_s),
            room_speed_mm_s,
        )
        return Twist(self._direction * speed_mm_s, 0.0)

    def is_done(self, pose: Pose) -> bool:
        return (
            self._distance_mm - self._travelled_mm(pose)
            <= self._rules.arrival_position_tolerance_mm
        )

    def _travelled_mm(self, pose: Pose) -> float:
        """Distance driven along the start heading in the travel direction."""
        heading_rad = math.radians(self._start.heading_deg)
        along_mm = (pose.x_mm - self._start.x_mm) * math.cos(heading_rad) + (
            pose.y_mm - self._start.y_mm
        ) * math.sin(heading_rad)
        return self._direction * along_mm
