from typing import assert_never

from numpy.random import Generator  # noqa: TID251 (type only, the stream is injected)

from nuuops_sim.model import DeltaHeadingTask, MoveTask, Pose, RobotTask, SetHeadingTask, wrap_deg
from nuuops_sim.service.move_run import MoveRun
from nuuops_sim.service.navigation_rules import NavigationRules
from nuuops_sim.service.obstacle_speed_limiter import ObstacleSpeedLimiter
from nuuops_sim.service.turn_run import TurnRun

type TaskRun = MoveRun | TurnRun


class TaskDriver:
    """Starts the run of a doTask task.

    The limiter holds the task list clearances, which differ from the path planning ones. A
    turn ends at a random error inside the heading tolerance, drawn uniform. The uniform shape
    is assumed: no robot reading gives the spread.
    """

    def __init__(
        self,
        rules: NavigationRules,
        limiter: ObstacleSpeedLimiter,
        linear_deceleration_mm_s2: float,
        random_stream: Generator,
    ) -> None:
        self._rules = rules
        self._limiter = limiter
        self._deceleration_mm_s2 = linear_deceleration_mm_s2
        self._random_stream = random_stream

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
        end_error_deg = float(self._random_stream.uniform(-tolerance_deg, tolerance_deg))
        # Example: tolerance 2, error +1.5. The turn aims 1.5 past the target and is done
        # within 0.5 of that aim, so it ends between +1 and +2.
        settle_band_deg = tolerance_deg - abs(end_error_deg)
        return TurnRun(
            self._rules, label, turn_deg + end_error_deg, settle_band_deg, pose.heading_deg
        )
