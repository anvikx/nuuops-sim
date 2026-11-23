"""Room behind the robot on the static map, for a doTask move with a negative distance.

The LD-90 lasers face forward, so the map is the only thing that keeps a reverse move out of
a wall.
"""

import math

import numpy as np
import pytest
from corridor_scene import CORRIDOR_END_X_MM, CORRIDOR_START_X_MM, START, corridor_world
from sensing_helpers import make_laser

from nuuops_sim.model import MAP_POINT_CELL_MM, Pose, RobotBodySpec, WorldModel
from nuuops_sim.service import MapReverseRoom

SPEC = RobotBodySpec(
    696.0, 500.0, 500.0, 210.0, 140.0, 250.0, 270.0, 300.0, 150.0, 1300.0, (make_laser(),)
)
HALF_LENGTH_MM = SPEC.footprint_length_mm / 2
END_CLEARANCE_MM = 200.0
SIDE_CLEARANCE_MM = 50.0
STRIP_HALF_WIDTH_MM = SPEC.footprint_width_mm / 2 + SIDE_CLEARANCE_MM
ORIGIN = Pose(0.0, 0.0, 0.0)
TOLERANCE_MM = 1e-6


def _world(segments_mm=None, points_mm=None) -> WorldModel:
    return WorldModel(
        line_segments_mm=np.empty((0, 4)) if segments_mm is None else np.array(segments_mm),
        points_mm=np.empty((0, 2)) if points_mm is None else np.array(points_mm),
        goals=(),
        docks=(),
        forbidden_areas=(),
        routes=(),
        min_corner_mm=(-5000.0, -5000.0),
        max_corner_mm=(5000.0, 5000.0),
    )


def _room_mm(world: WorldModel, pose: Pose) -> float:
    finder = MapReverseRoom(
        world, SPEC, end_clearance_mm=END_CLEARANCE_MM, side_clearance_mm=SIDE_CLEARANCE_MM
    )
    return finder.room_mm(pose)


def test_room_ends_the_clearance_before_the_wall_behind() -> None:
    room_mm = _room_mm(corridor_world(), START)

    expected_mm = START.x_mm - HALF_LENGTH_MM - CORRIDOR_START_X_MM - END_CLEARANCE_MM
    assert abs(room_mm - expected_mm) < TOLERANCE_MM


def test_behind_follows_the_heading() -> None:
    # Facing map west, the robot backs toward the east end wall.
    room_mm = _room_mm(corridor_world(), Pose(START.x_mm, START.y_mm, 180.0))

    expected_mm = CORRIDOR_END_X_MM - START.x_mm - HALF_LENGTH_MM - END_CLEARANCE_MM
    assert abs(room_mm - expected_mm) < TOLERANCE_MM


def test_empty_map_gives_no_limit() -> None:
    assert math.isinf(_room_mm(_world(), ORIGIN))


def test_wall_ahead_does_not_limit_the_room() -> None:
    assert math.isinf(_room_mm(_world(segments_mm=[[1000.0, -2000.0, 1000.0, 2000.0]]), ORIGIN))


def test_point_cell_behind_at_a_slant_heading() -> None:
    # The point sits 1000 mm straight behind a robot facing 45 degrees.
    heading_rad = math.radians(45.0)
    point_mm = [-1000.0 * math.cos(heading_rad), -1000.0 * math.sin(heading_rad)]

    room_mm = _room_mm(_world(points_mm=[point_mm]), Pose(0.0, 0.0, 45.0))

    expected_mm = 1000.0 - MAP_POINT_CELL_MM / 2 - HALF_LENGTH_MM - END_CLEARANCE_MM
    assert abs(room_mm - expected_mm) < TOLERANCE_MM


@pytest.mark.parametrize(
    "aside_mm",
    [
        STRIP_HALF_WIDTH_MM + MAP_POINT_CELL_MM / 2 + 1.0,
        -(STRIP_HALF_WIDTH_MM + MAP_POINT_CELL_MM / 2 + 1.0),
    ],
)
def test_point_cell_beside_the_strip_is_clear(aside_mm: float) -> None:
    assert math.isinf(_room_mm(_world(points_mm=[[-1000.0, aside_mm]]), ORIGIN))


def test_point_cell_edge_inside_the_strip_counts() -> None:
    # The centre is outside the strip, but half the cell reaches into it.
    aside_mm = STRIP_HALF_WIDTH_MM + MAP_POINT_CELL_MM / 2 - 1.0

    assert not math.isinf(_room_mm(_world(points_mm=[[-1000.0, aside_mm]]), ORIGIN))


def test_slant_wall_counts_its_nearest_part_inside_the_strip() -> None:
    # The wall crosses the strip edges at x -850 (y -300) and x -1150 (y +300).
    world = _world(segments_mm=[[-500.0, -1000.0, -1500.0, 1000.0]])

    room_mm = _room_mm(world, ORIGIN)

    nearest_x_mm = -500.0 - 1000.0 * (1000.0 - STRIP_HALF_WIDTH_MM) / 2000.0
    expected_mm = -nearest_x_mm - HALF_LENGTH_MM - END_CLEARANCE_MM
    assert abs(room_mm - expected_mm) < TOLERANCE_MM


def test_wall_alongside_inside_the_side_clearance_leaves_no_room() -> None:
    # Same as the forward laser strip: a hit beside the body is already too close.
    aside_mm = SPEC.footprint_width_mm / 2 + SIDE_CLEARANCE_MM / 2
    world = _world(segments_mm=[[-3000.0, aside_mm, 3000.0, aside_mm]])

    assert _room_mm(world, ORIGIN) == 0.0


def test_wall_inside_the_end_clearance_leaves_no_room() -> None:
    wall_x_mm = -(HALF_LENGTH_MM + END_CLEARANCE_MM / 2)
    world = _world(segments_mm=[[wall_x_mm, -1000.0, wall_x_mm, 1000.0]])

    assert _room_mm(world, ORIGIN) == 0.0
