from typing import assert_never

from numpy.random import Generator  # noqa: TID251 (type only, the stream is injected)

from nuuops_sim.model import DeltaHeadingTask, MoveTask, Pose, RobotTask, SetHeadingTask, wrap_deg
from nuuops_sim.service.map_reverse_room import MapReverseRoom
from nuuops_sim.service.move_run import MoveRun
from nuuops_sim.service.navigation_rules import NavigationRules
from nuuops_sim.service.obstacle_speed_limiter import ObstacleSpeedLimiter
from nuuops_sim.service.turn_run import TurnRun

STRAIGHT_AHEAD_DEG = 0.0

type TaskRun = MoveRun | TurnRun


class TaskDriver:
    """Starts the run of a doTask task.

    The limiter holds the task list clearances, which differ from the path planning ones. A
    move back has no laser stop, the lasers face forward: the static map stops it. A
    turn ends at a random error inside the heading tolerance, drawn uniform. The uniform shape
    is assumed: no robot reading gives the spread.
    """

    def __init__(
        self,
        rules: NavigationRules,
        limiter: ObstacleSpeedLimiter,
        reverse_room: MapReverseRoom,
        linear_deceleration_mm_s2: float,
        random_stream: Generator,
    ) -> None:
        self._rules = rules
        self._limiter = limiter
        self._reverse_room = reverse_room
        self._deceleration_mm_s2 = linear_deceleration_mm_s2
        self._random_stream = random_stream

    def start(self, task: RobotTask, pose: Pose) -> TaskRun:
        match task:
            case MoveTask(distance_mm=distance_mm) if distance_mm > 0:
                return self._move_ahead(task, pose)
            case MoveTask():
                return self._move_back(task, pose)
            case SetHeadingTask(label=label, heading_deg=heading_deg):
                return self._turn(label, wrap_deg(heading_deg - pose.heading_deg), pose)
            case DeltaHeadingTask(label=label, delta_deg=delta_deg):
                return self._turn(label, delta_deg, pose)
            case _:
                assert_never(task)

    def _move_ahead(self, task: MoveTask, start: Pose) -> MoveRun:
        return MoveRun(
            self._rules,
            self._deceleration_mm_s2,
            task,
            start,
            cruise_speed_mm_s=self._rules.task_move_speed_mm_s,
            room=self._laser_room_mm,
        )

    def _laser_room_mm(self, _travelled_mm: float) -> float:
        # The lasers see ahead, so each tick reads the room again and a new obstacle counts.
        return self._limiter.travel_limit_mm(STRAIGHT_AHEAD_DEG)

    def _move_back(self, task: MoveTask, start: Pose) -> MoveRun:
        # The map does not change and the move is straight, so the room is read once.
        start_room_mm = self._reverse_room.room_mm(start)
        return MoveRun(
            self._rules,
            self._deceleration_mm_s2,
            task,
            start,
            cruise_speed_mm_s=self._rules.task_reverse_speed_mm_s,
            room=lambda travelled_mm: start_room_mm - travelled_mm,
        )

    def _turn(self, label: str, turn_deg: float, pose: Pose) -> TurnRun:
        tolerance_deg = self._rules.arrival_heading_tolerance_deg
        end_error_deg = float(self._random_stream.uniform(-tolerance_deg, tolerance_deg))
        # Example: tolerance 2, error +1.5. The turn aims 1.5 past the target and is done
        # within 0.5 of that aim, so it ends between +1 and +2.
        settle_band_deg = tolerance_deg - abs(end_error_deg)
        return TurnRun(
            self._rules, label, turn_deg + end_error_deg, settle_band_deg, pose.heading_deg
        )
