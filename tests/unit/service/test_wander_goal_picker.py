import dataclasses
import math

import numpy as np
import pytest

from nuuops_sim.model import ForbiddenArea, WorldModel
from nuuops_sim.runtime.seed_source import SeedSource
from nuuops_sim.service import OccupancyGrid, WanderGoalPicker
from nuuops_sim.service.wander_goal_picker import MAX_LEG_MM, MIN_LEG_MM

RADIUS_MM = 250.0
PICK_COUNT = 200
NO_POINTS = np.empty((0, 2), dtype=np.float64)
ROOM_WALLS = [
    [0, 0, 20000, 0],
    [20000, 0, 20000, 20000],
    [20000, 20000, 0, 20000],
    [0, 20000, 0, 0],
]
# Splits the room at x = 10000.
MIDDLE_WALL = [10000, 0, 10000, 20000]


def world_of(walls):
    return WorldModel(
        line_segments_mm=np.array(walls, dtype=np.float64),
        points_mm=NO_POINTS,
        goals=(),
        docks=(),
        forbidden_areas=(),
        routes=(),
        min_corner_mm=(0.0, 0.0),
        max_corner_mm=(20000.0, 20000.0),
    )


def picker_of(walls, seed=1):
    return WanderGoalPicker(world_of(walls), RADIUS_MM, SeedSource(seed).random_for("wander"))


def picks(picker, x_mm, y_mm):
    return [picker.pick(x_mm, y_mm) for _ in range(PICK_COUNT)]


def test_goals_are_a_leg_away_and_have_room_to_stand():
    standing_room = OccupancyGrid(world_of(ROOM_WALLS), RADIUS_MM)

    for goal in picks(picker_of(ROOM_WALLS), 10000.0, 10000.0):
        assert goal is not None
        assert MIN_LEG_MM <= math.dist(goal, (10000.0, 10000.0)) <= MAX_LEG_MM
        assert not standing_room.is_blocked(*goal)


@pytest.mark.parametrize("gap_to_wall_mm", [400.0, 100.0])
def test_goal_is_never_behind_a_wall(gap_to_wall_mm):
    # pysocialforce walks straight at the goal, so a goal behind the wall would trap the
    # person. 100 mm is closer than the person radius, as when people push them to the wall.
    picker = picker_of([*ROOM_WALLS, MIDDLE_WALL])

    goals = picks(picker, 10000.0 - gap_to_wall_mm, 10000.0)

    assert all(goal is not None and goal[0] < 10000.0 - RADIUS_MM for goal in goals)


def test_person_next_to_a_wall_can_still_walk_away_from_it():
    picker = picker_of([*ROOM_WALLS, MIDDLE_WALL])

    assert all(goal is not None for goal in picks(picker, 9900.0, 10000.0))


def test_goals_can_be_in_a_forbidden_area():
    # Forbidden areas are a rule for the robot. People do not know them.
    area = ForbiddenArea(
        "Stairs", ((12000.0, 0.0), (20000.0, 0.0), (20000.0, 20000.0), (12000.0, 20000.0))
    )
    world = dataclasses.replace(world_of(ROOM_WALLS), forbidden_areas=(area,))
    picker = WanderGoalPicker(world, RADIUS_MM, SeedSource(1).random_for("wander"))

    assert any(area.contains(*goal) for goal in picks(picker, 10000.0, 10000.0))


def test_no_goal_when_no_leg_fits():
    # 1200 mm inside, less 250 mm room on each side: no walk of MIN_LEG_MM fits.
    closet = [[0, 0, 1200, 0], [1200, 0, 1200, 1200], [1200, 1200, 0, 1200], [0, 1200, 0, 0]]

    assert picker_of(closet).pick(600.0, 600.0) is None


def test_same_seed_gives_the_same_goals():
    assert picks(picker_of(ROOM_WALLS, 3), 10000.0, 10000.0) == picks(
        picker_of(ROOM_WALLS, 3), 10000.0, 10000.0
    )
