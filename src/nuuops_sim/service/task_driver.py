from typing import assert_never

from nuuops_sim.model import DeltaHeadingTask, MoveTask, Pose, RobotTask, SetHeadingTask, wrap_deg
from nuuops_sim.service.heading_aligner import HeadingAligner
from nuuops_sim.service.move_run import MoveRun
from nuuops_sim.service.navigation_rules import NavigationRules
from nuuops_sim.service.obstacle_speed_limiter import ObstacleSpeedLimiter
from nuuops_sim.service.turn_run import TurnRun

type TaskRun = MoveRun | TurnRun


class TaskDriver:
    """Starts the run of a doTask task.

    The limiter holds the task list clearances, which differ from the path planning ones.
    """

    def __init__(
        self,
        rules: NavigationRules,
        limiter: ObstacleSpeedLimiter,
        linear_deceleration_mm_s2: float,
    ) -> None:
        self._rules = rules
        self._limiter = limiter
        self._deceleration_mm_s2 = linear_deceleration_mm_s2
        self._aligner = HeadingAligner(rules)

    def start(self, task: RobotTask, pose: Pose) -> TaskRun:
        match task:
            case MoveTask():
                return MoveRun(self._rules, self._limiter, self._deceleration_mm_s2, task, pose)
            case SetHeadingTask(label=label, heading_deg=heading_deg):
                return self._turn(label, wrap_deg(heading_deg - pose.heading_deg), pose)
            case DeltaHeadingTask(label=label, delta_deg=delta_deg):
                return self._turn(label, delta_deg, pose)
            case _:
                assert_never(task)

    def _turn(self, label: str, turn_deg: float, pose: Pose) -> TurnRun:
        tolerance_deg = self._rules.arrival_heading_tolerance_deg
        return TurnRun(self._aligner, tolerance_deg, label, turn_deg, pose.heading_deg)
