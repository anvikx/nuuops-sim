from nuuops_sim.api import LogPage, RunStatus
from nuuops_sim.config import FaultBody
from nuuops_sim.model import DuplicateObstacleError, ObstaclePlan, PersonPlan, UnknownObstacleError
from nuuops_sim.port import ObstacleTarget


class FakeControlTarget(ObstacleTarget):
    """Both targets of the router in one fake, so a test reads every call in one place."""

    def __init__(self) -> None:
        self.obstacles: dict[str, ObstaclePlan] = {}
        self.is_paused = False
        self.calls: list[str] = []
        self.faults: list[FaultBody] = []
        self.log_requests: list[tuple[int, int]] = []
        self.failure: Exception | None = None

    def status(self) -> RunStatus:
        if self.failure is not None:
            raise self.failure
        return RunStatus("demo", "free_run", self.is_paused, 7, 700_000, ())

    def pause(self) -> None:
        self.calls.append("pause")
        self.is_paused = True

    def resume(self) -> None:
        self.calls.append("resume")
        self.is_paused = False

    def step_once(self) -> None:
        self.calls.append("step")

    def stop(self) -> None:
        self.calls.append("stop")

    def queue_fault(self, body: FaultBody) -> None:
        self.faults.append(body)

    def read_log(self, after_line: int, max_records: int) -> LogPage:
        self.log_requests.append((after_line, max_records))
        return LogPage(({"type": "tick"},), after_line + 1)

    def add(self, plan: ObstaclePlan) -> None:
        obstacle_id = plan.person_id if isinstance(plan, PersonPlan) else plan.obstacle_id
        if obstacle_id in self.obstacles:
            raise DuplicateObstacleError(obstacle_id)
        self.obstacles[obstacle_id] = plan

    def plan_of(self, obstacle_id: str) -> ObstaclePlan | None:
        return self.obstacles.get(obstacle_id)

    def remove(self, obstacle_id: str) -> None:
        if self.obstacles.pop(obstacle_id, None) is None:
            raise UnknownObstacleError(obstacle_id)
