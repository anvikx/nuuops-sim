import logging
from collections.abc import Sequence

from nuuops_sim.config import ScheduledObstacle
from nuuops_sim.model import DuplicateObstacleError, ObstaclePlan
from nuuops_sim.port import ObstacleTarget
from nuuops_sim.scenario.virtual_time import US_PER_SECOND

_LOG = logging.getLogger(__name__)


class ObstacleScheduler:
    """Adds the scenario obstacles at at_s and removes them at until_s, on virtual time.

    Arrivals come before departures, so an obstacle whose stay is shorter than one tick is
    added and removed in the same tick, not left in for the rest of the run. The control API
    shares the id space: an id it already uses blocks the arrival, and the run goes on.
    """

    def __init__(self, scheduled: Sequence[ScheduledObstacle], target: ObstacleTarget) -> None:
        # sorted() is stable: obstacles with the same time keep their file order.
        self._arrivals = sorted(
            ((obstacle.at_s, obstacle) for obstacle in scheduled), key=lambda due: due[0]
        )
        self._departures = sorted(
            (
                (obstacle.until_s, obstacle)
                for obstacle in scheduled
                if obstacle.until_s is not None
            ),
            key=lambda due: due[0],
        )
        self._target = target
        self._added_plans: dict[str, ObstaclePlan] = {}

    def apply_due(self, now_us: int) -> None:
        for obstacle in _take_due(self._arrivals, now_us):
            self._add(obstacle)
        for obstacle in _take_due(self._departures, now_us):
            self._remove(obstacle)

    def _add(self, obstacle: ScheduledObstacle) -> None:
        plan = obstacle.body.to_plan()
        try:
            self._target.add(plan)
        except DuplicateObstacleError:
            _LOG.warning("scenario obstacle %r not added, the id is in use", obstacle.body.id)
            return
        self._added_plans[obstacle.body.id] = plan

    def _remove(self, obstacle: ScheduledObstacle) -> None:
        obstacle_id = obstacle.body.id
        added_plan = self._added_plans.pop(obstacle_id, None)
        if added_plan is None:
            return

        # The control API can remove the obstacle and add a new one with the same id. That
        # one belongs to the API, so remove only the plan object the scheduler added.
        if self._target.plan_of(obstacle_id) is not added_plan:
            _LOG.info("scenario obstacle %r already removed through the control API", obstacle_id)
            return
        self._target.remove(obstacle_id)


def _take_due(
    pending: list[tuple[float, ScheduledObstacle]], now_us: int
) -> list[ScheduledObstacle]:
    due: list[ScheduledObstacle] = []
    while pending and round(pending[0][0] * US_PER_SECOND) <= now_us:
        due.append(pending.pop(0)[1])
    return due
