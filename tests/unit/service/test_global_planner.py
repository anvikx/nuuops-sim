import time
from pathlib import Path

import numpy as np
import pytest

from nuuops_sim.importer import AriaMapImporter
from nuuops_sim.model import ForbiddenArea, Pose, WorldModel
from nuuops_sim.service import GlobalPlanner, NoPathError, OccupancyGrid

MAP_PATH = Path(__file__).parents[3] / "maps" / "robomo.map"
FOOTPRINT_RADIUS_MM = 300.0
CELL_SIZE_MM = 100.0
PLANNING_BUDGET_S = 0.1
NO_POINTS = np.empty((0, 2), dtype=np.float64)


@pytest.fixture(scope="module")
def world():
    return AriaMapImporter().load(MAP_PATH)


@pytest.fixture(scope="module")
def grid(world):
    return OccupancyGrid(world, FOOTPRINT_RADIUS_MM)


def synthetic_world(walls, forbidden=()):
    return WorldModel(
        line_segments_mm=np.array(walls, dtype=np.float64),
        points_mm=NO_POINTS,
        goals=(),
        docks=(),
        forbidden_areas=tuple(forbidden),
        routes=(),
        min_corner_mm=(0.0, 0.0),
        max_corner_mm=(10000.0, 10000.0),
    )


def test_forbidden_cell_is_blocked_and_free_cell_is_not():
    area = ForbiddenArea("zone", ((4000.0, 4000.0), (6000.0, 4000.0), (6000.0, 6000.0)))
    world = synthetic_world([[0, 0, 10000, 0]], [area])
    grid = OccupancyGrid(world, 0.0)
    assert grid.is_blocked(5000.0, 4500.0)
    assert not grid.is_blocked(2000.0, 5000.0)


def test_wall_is_inflated_by_radius():
    far_wall = [0, 5000, 10000, 5000]
    grid = OccupancyGrid(synthetic_world([[0, 0, 10000, 0], far_wall]), 450.0)
    assert grid.is_blocked(5000.0, 400.0)
    assert not grid.is_blocked(5000.0, 600.0)


def test_outside_grid_is_blocked():
    grid = OccupancyGrid(synthetic_world([[0, 0, 10000, 0]]), 0.0)
    assert grid.is_blocked(-50000.0, 0.0)
    assert grid.is_blocked(0.0, 90000.0)


def test_map_without_walls_covers_its_header_box():
    grid = OccupancyGrid(synthetic_world(np.empty((0, 4))), 0.0)

    assert not grid.is_blocked(5000.0, 5000.0)
    assert grid.is_blocked(-50000.0, 0.0)


def test_cell_and_world_round_trip(grid):
    row_index, column_index = grid.to_cell(5000.0, 3000.0)
    x_mm, y_mm = grid.to_world(row_index, column_index)
    assert abs(x_mm - 5000.0) <= CELL_SIZE_MM / 2
    assert abs(y_mm - 3000.0) <= CELL_SIZE_MM / 2
    assert grid.to_cell(x_mm, y_mm) == (row_index, column_index)


def test_cost_array_is_read_only(grid):
    assert not grid.cost.flags.writeable
    assert np.isinf(grid.cost).any()


def test_grid_covers_forbidden_areas_past_header_box(world, grid):
    for area in world.forbidden_areas:
        for x_mm, y_mm in area.corners_mm:
            row_index, column_index = grid.to_cell(x_mm, y_mm)
            assert 0 <= row_index < grid.shape[0]
            assert 0 <= column_index < grid.shape[1]


def test_negative_radius_is_rejected(world):
    with pytest.raises(ValueError, match="inflation_radius_mm"):
        OccupancyGrid(world, -1.0)


def test_non_positive_cell_size_is_rejected(world):
    with pytest.raises(ValueError, match="cell_size_mm"):
        OccupancyGrid(world, 0.0, cell_size_mm=0.0)


def test_path_between_real_goals_is_free_and_fast(world, grid):
    planner = GlobalPlanner(grid)
    start = world.goal("Stage").pose
    goal = world.goal("Lab Entrance").pose
    began_s = time.perf_counter()
    path = planner.plan(start, goal)
    elapsed_s = time.perf_counter() - began_s
    assert elapsed_s < PLANNING_BUDGET_S
    assert path.length_mm >= start.distance_to(goal)
    assert len(path.waypoints_mm) >= 2
    for x_mm, y_mm in path.waypoints_mm:
        assert not grid.is_blocked(x_mm, y_mm)
        assert not any(area.contains(x_mm, y_mm) for area in world.forbidden_areas)


def test_straight_corridor_collapses_to_two_waypoints():
    world = synthetic_world([[0, 0, 10000, 0], [0, 4000, 10000, 4000]])
    path = GlobalPlanner(OccupancyGrid(world, 0.0)).plan(
        Pose(500.0, 2000.0, 0.0), Pose(9500.0, 2000.0, 0.0)
    )
    assert len(path.waypoints_mm) == 2
    assert path.length_mm == pytest.approx(9000.0)


def test_goal_inside_wall_raises(world, grid):
    x1, y1, x2, y2 = world.line_segments_mm[0]
    wall_pose = Pose((x1 + x2) / 2, (y1 + y2) / 2, 0.0)
    with pytest.raises(NoPathError, match="goal"):
        GlobalPlanner(grid).plan(world.goal("Stage").pose, wall_pose)


def test_blocked_start_raises(world, grid):
    x1, y1, *_ = world.line_segments_mm[0]
    with pytest.raises(NoPathError, match="start"):
        GlobalPlanner(grid).plan(Pose(x1, y1, 0.0), world.goal("Stage").pose)


def test_sealed_goal_raises():
    box = [
        [8000, 8000, 9000, 8000],
        [9000, 8000, 9000, 9000],
        [9000, 9000, 8000, 9000],
        [8000, 9000, 8000, 8000],
        [0, 0, 10000, 0],
    ]
    planner = GlobalPlanner(OccupancyGrid(synthetic_world(box), 0.0))
    with pytest.raises(NoPathError, match="no free route"):
        planner.plan(Pose(2000.0, 2000.0, 0.0), Pose(8500.0, 8500.0, 0.0))


def test_later_forbidden_area_keeps_earlier_one_blocked():
    # The bounding box of the second triangle covers part of the first square. Marking
    # the second area must not clear the cells the first area already blocked.
    square = ForbiddenArea(
        "square", ((4000.0, 4000.0), (6000.0, 4000.0), (6000.0, 6000.0), (4000.0, 6000.0))
    )
    triangle = ForbiddenArea("triangle", ((5000.0, 5000.0), (8000.0, 5000.0), (8000.0, 8000.0)))
    grid = OccupancyGrid(synthetic_world([[0, 0, 10000, 0]], [square, triangle]), 0.0)
    assert grid.is_blocked(5500.0, 5800.0)


CORRIDOR_WALLS = [[0, 0, 10000, 0], [0, 4000, 10000, 4000]]
HIT_RADIUS_MM = 300.0


def hits_across_corridor(x_mm):
    return np.array([[x_mm, float(y_mm)] for y_mm in range(0, 4001, 50)])


def test_cost_with_hits_blocks_cells_near_hits_and_keeps_the_static_cost():
    grid = OccupancyGrid(synthetic_world(CORRIDOR_WALLS), HIT_RADIUS_MM)
    static_cost = grid.cost.copy()

    cost = grid.cost_with_hits(np.array([[5000.0, 2000.0]]), 500.0, 2000.0)

    row_index, column_index = grid.to_cell(5000.0, 2000.0)
    assert np.isinf(cost[row_index, column_index])
    assert np.isfinite(static_cost[row_index, column_index])
    assert np.array_equal(grid.cost, static_cost)


def test_cost_with_hits_keeps_the_robot_own_cells_free():
    grid = OccupancyGrid(synthetic_world(CORRIDOR_WALLS), HIT_RADIUS_MM)

    cost = grid.cost_with_hits(np.array([[5000.0, 2000.0]]), 5000.0, 2000.0)

    row_index, column_index = grid.to_cell(5000.0, 2000.0)
    assert np.isfinite(cost[row_index, column_index])


def test_cost_with_hits_drops_hits_off_the_grid():
    grid = OccupancyGrid(synthetic_world(CORRIDOR_WALLS), HIT_RADIUS_MM)

    cost = grid.cost_with_hits(np.array([[-90000.0, -90000.0]]), 500.0, 2000.0)

    assert np.array_equal(cost, grid.cost)


def test_plan_around_hits_fails_when_hits_seal_the_corridor():
    planner = GlobalPlanner(OccupancyGrid(synthetic_world(CORRIDOR_WALLS), HIT_RADIUS_MM))
    start = Pose(500.0, 2000.0, 0.0)
    goal = Pose(9500.0, 2000.0, 0.0)

    assert planner.plan(start, goal).length_mm == pytest.approx(9000.0)
    with pytest.raises(NoPathError):
        planner.plan_around_hits(start, goal, hits_across_corridor(5000.0))


def test_plan_around_hits_with_no_hits_equals_the_static_plan():
    planner = GlobalPlanner(OccupancyGrid(synthetic_world(CORRIDOR_WALLS), HIT_RADIUS_MM))
    start = Pose(500.0, 2000.0, 0.0)
    goal = Pose(9500.0, 2000.0, 0.0)

    path = planner.plan_around_hits(start, goal, np.empty((0, 2)))

    assert path.length_mm == pytest.approx(planner.plan(start, goal).length_mm)
