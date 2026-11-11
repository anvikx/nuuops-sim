from dataclasses import replace

import numpy as np
import pytest

from nuuops_sim.model import (
    BoxPlacement,
    CartPlan,
    DuplicateObstacleError,
    PersonPlan,
    Pose,
    RectangleShape,
    UnknownObstacleError,
    WorldModel,
)
from nuuops_sim.runtime.seed_source import SeedSource
from nuuops_sim.service import ObstacleSet, PeopleModel, WanderGoalPicker

DT_S = 0.1
NO_WALLS = np.empty((0, 4), dtype=np.float64)
OPEN_WORLD = WorldModel(
    line_segments_mm=NO_WALLS,
    points_mm=np.empty((0, 2), dtype=np.float64),
    goals=(),
    docks=(),
    forbidden_areas=(),
    routes=(),
    min_corner_mm=(0.0, 0.0),
    max_corner_mm=(10000.0, 10000.0),
)
WALKER = PersonPlan("walker", 1000.0, 2000.0, 9000.0, 2000.0)
# Long side across the walker's line, so it blocks the way to the goal.
BOX = BoxPlacement("box", Pose(4000.0, 2000.0, 90.0), RectangleShape(3000.0, 400.0))
CART = CartPlan("cart", ((0.0, 0.0), (5000.0, 0.0)), 1000.0, RectangleShape(1200.0, 600.0))


def build(people=()):
    seeds = SeedSource(1)
    picker = WanderGoalPicker(OPEN_WORLD, 250.0, seeds.random_for("wander"))
    return ObstacleSet(PeopleModel(people, NO_WALLS, seeds.random_for("people"), 250.0, picker))


def ids(obstacles: ObstacleSet) -> list[str]:
    return [pose.obstacle_id for pose in obstacles.obstacle_poses()]


def test_each_type_can_be_added_and_removed():
    obstacles = build()

    for plan in (WALKER, BOX, CART):
        obstacles.add(plan)
    assert ids(obstacles) == ["walker", "box", "cart"]

    for obstacle_id in ("box", "walker", "cart"):
        obstacles.remove(obstacle_id)
    assert ids(obstacles) == []


@pytest.mark.parametrize("plan", [WALKER, BOX, CART])
def test_plan_of_gives_back_the_added_plan_object(plan):
    # The scheduler compares by identity to tell its own obstacle from one the API re-added.
    obstacles = build()
    obstacles.add(plan)

    assert obstacles.plan_of(plan_id(plan)) is plan
    obstacles.remove(plan_id(plan))
    assert obstacles.plan_of(plan_id(plan)) is None


@pytest.mark.parametrize("second", [WALKER, BOX, CART])
@pytest.mark.parametrize("first", [WALKER, BOX, CART])
def test_one_id_space_across_types(first, second):
    obstacles = build()
    obstacles.add(first)

    with pytest.raises(DuplicateObstacleError):
        obstacles.add(with_id(second, plan_id(first)))


def plan_id(plan) -> str:
    return plan.person_id if isinstance(plan, PersonPlan) else plan.obstacle_id


def with_id(plan, obstacle_id):
    if isinstance(plan, PersonPlan):
        return replace(plan, person_id=obstacle_id)
    return replace(plan, obstacle_id=obstacle_id)


def test_removing_an_unknown_id_fails():
    with pytest.raises(UnknownObstacleError):
        build().remove("nothing")


def test_step_moves_people_and_carts_but_not_boxes():
    obstacles = build([WALKER])
    obstacles.add(BOX)
    obstacles.add(CART)
    before = {pose.obstacle_id: pose for pose in obstacles.obstacle_poses()}

    obstacles.step(DT_S)

    after = {pose.obstacle_id: pose for pose in obstacles.obstacle_poses()}
    assert after["walker"].x_mm > before["walker"].x_mm
    assert after["cart"].x_mm == pytest.approx(before["cart"].x_mm + 100.0)
    assert after["box"] == before["box"]


def run_walker(obstacles: ObstacleSet, steps: int) -> float:
    for _ in range(steps):
        obstacles.step(DT_S)
    return obstacles.obstacle_poses()[0].x_mm


def test_people_do_not_walk_through_a_box_and_walk_on_when_it_goes():
    free = build([WALKER])
    blocked = build([WALKER])
    blocked.add(BOX)
    cleared = build([WALKER])
    cleared.add(BOX)
    cleared.remove("box")

    box_near_side_x_mm = BOX.centre.x_mm - BOX.shape.width_mm / 2
    assert run_walker(blocked, 60) < box_near_side_x_mm
    assert run_walker(free, 60) > box_near_side_x_mm
    assert run_walker(cleared, 60) > box_near_side_x_mm
