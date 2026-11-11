import logging

import pytest

from nuuops_sim.config import BoxObstacle, PoseSpec, ScheduledObstacle
from nuuops_sim.model import (
    BoxPlacement,
    DuplicateObstacleError,
    ObstaclePlan,
    UnknownObstacleError,
)
from nuuops_sim.port import ObstacleTarget
from nuuops_sim.scenario.obstacle_scheduler import ObstacleScheduler

US_PER_S = 1_000_000


class RecordingTarget(ObstacleTarget):
    def __init__(self) -> None:
        self.plans: dict[str, ObstaclePlan] = {}
        self.calls: list[str] = []

    @property
    def ids(self) -> list[str]:
        return list(self.plans)

    def add(self, plan: ObstaclePlan) -> None:
        assert isinstance(plan, BoxPlacement)
        obstacle_id = plan.obstacle_id
        if obstacle_id in self.plans:
            raise DuplicateObstacleError(obstacle_id)
        self.plans[obstacle_id] = plan
        self.calls.append(f"add {obstacle_id}")

    def plan_of(self, obstacle_id: str) -> ObstaclePlan | None:
        return self.plans.get(obstacle_id)

    def remove(self, obstacle_id: str) -> None:
        if self.plans.pop(obstacle_id, None) is None:
            raise UnknownObstacleError(obstacle_id)
        self.calls.append(f"remove {obstacle_id}")


def box(obstacle_id: str, at_s: float, until_s: float | None = None) -> ScheduledObstacle:
    body = BoxObstacle(
        type="box",
        id=obstacle_id,
        pose=PoseSpec(x_mm=0, y_mm=0, heading_deg=0),
        length_mm=1000,
        width_mm=500,
    )
    return ScheduledObstacle(at_s=at_s, body=body, until_s=until_s)


def run_to(scheduler: ObstacleScheduler, seconds: float) -> None:
    scheduler.apply_due(round(seconds * US_PER_S))


def test_obstacle_arrives_at_at_s_and_leaves_at_until_s():
    target = RecordingTarget()
    scheduler = ObstacleScheduler([box("late", 2.0), box("early", 1.0, until_s=3.0)], target)

    run_to(scheduler, 0.9)
    assert target.ids == []
    run_to(scheduler, 2.0)
    assert target.ids == ["early", "late"]
    run_to(scheduler, 3.0)
    assert target.ids == ["late"]


def test_stay_shorter_than_a_tick_adds_then_removes():
    target = RecordingTarget()
    scheduler = ObstacleScheduler([box("blip", 1.0, until_s=1.05)], target)

    run_to(scheduler, 1.1)

    assert target.calls == ["add blip", "remove blip"]


def test_id_taken_through_the_api_skips_the_arrival_and_keeps_that_obstacle(caplog):
    target = RecordingTarget()
    target.add(box("box-1", 0.0).body.to_plan())
    scheduler = ObstacleScheduler([box("box-1", 1.0, until_s=2.0)], target)

    with caplog.at_level(logging.WARNING):
        run_to(scheduler, 5.0)

    assert target.ids == ["box-1"]
    assert "box-1" in caplog.text


def test_obstacle_removed_through_the_api_before_until_s_is_not_an_error():
    target = RecordingTarget()
    scheduler = ObstacleScheduler([box("box-1", 1.0, until_s=2.0)], target)
    run_to(scheduler, 1.0)
    target.remove("box-1")

    run_to(scheduler, 2.0)

    assert target.ids == []


def test_until_s_keeps_an_obstacle_the_api_added_again_with_the_same_id():
    target = RecordingTarget()
    scheduler = ObstacleScheduler([box("box-1", 1.0, until_s=2.0)], target)
    run_to(scheduler, 1.0)
    target.remove("box-1")
    target.add(box("box-1", 0.0).body.to_plan())

    run_to(scheduler, 2.0)

    assert target.ids == ["box-1"]


@pytest.mark.parametrize("seconds", [10.0, 100.0])
def test_each_obstacle_arrives_once(seconds):
    target = RecordingTarget()
    scheduler = ObstacleScheduler([box("box-1", 1.0)], target)

    run_to(scheduler, 1.0)
    run_to(scheduler, seconds)

    assert target.calls == ["add box-1"]
