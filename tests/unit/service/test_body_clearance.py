import dataclasses

import numpy as np
import pytest

from nuuops_sim.model import (
    CircleShape,
    ForbiddenArea,
    ObstaclePose,
    OutlineShape,
    RectangleShape,
    WorldModel,
)
from nuuops_sim.service import BodyClearance

BODY_RADIUS_MM = 250.0
WALL_X_MM = 4000.0
# One wall across the map at x = 4000 mm.
WALLED_WORLD = WorldModel(
    line_segments_mm=np.array([[WALL_X_MM, 0.0, WALL_X_MM, 10000.0]]),
    points_mm=np.empty((0, 2), dtype=np.float64),
    goals=(),
    docks=(),
    forbidden_areas=(),
    routes=(),
    min_corner_mm=(0.0, 0.0),
    max_corner_mm=(10000.0, 10000.0),
)
# The wall crosses this area, so it has open floor and a wall inside it.
AREA_ACROSS_THE_WALL = ForbiddenArea(
    "Stairs", ((1000.0, 1000.0), (6000.0, 1000.0), (6000.0, 9000.0), (1000.0, 9000.0))
)
PILLAR = ObstaclePose("pillar", 2000.0, 5000.0, 0.0, CircleShape(300.0))
# Long side along map Y.
CRATE = ObstaclePose("crate", 2000.0, 5000.0, 90.0, RectangleShape(1000.0, 400.0))


@pytest.fixture
def clearance():
    return BodyClearance(WALLED_WORLD, BODY_RADIUS_MM)


def test_open_floor_has_room(clearance):
    assert clearance.has_room(2000.0, 5000.0, ())


def test_no_room_when_the_body_would_reach_into_a_wall(clearance):
    assert not clearance.has_room(WALL_X_MM - 100.0, 5000.0, ())
    assert not clearance.has_room(WALL_X_MM + 100.0, 5000.0, ())


def test_a_person_can_enter_a_forbidden_area_but_not_a_wall_in_it():
    # Forbidden areas are a rule for the robot. People do not know them.
    world = dataclasses.replace(WALLED_WORLD, forbidden_areas=(AREA_ACROSS_THE_WALL,))
    clearance = BodyClearance(world, BODY_RADIUS_MM)

    assert clearance.is_step_clear((500.0, 5000.0), (2000.0, 5000.0), ())
    assert not clearance.is_step_clear((2000.0, 5000.0), (WALL_X_MM, 5000.0), ())


def test_no_room_off_the_map(clearance):
    # Fail closed: nothing is known about the floor there.
    assert not clearance.has_room(-500.0, 5000.0, ())


@pytest.mark.parametrize(
    ("x_mm", "is_touching"),
    [(2549.0, True), (2551.0, False)],
)
def test_body_touches_a_circle_inside_the_sum_of_the_radii(clearance, x_mm, is_touching):
    assert clearance.touches(x_mm, 5000.0, PILLAR) is is_touching
    assert clearance.has_room(x_mm, 5000.0, (PILLAR,)) is not is_touching


@pytest.mark.parametrize(
    ("x_mm", "y_mm", "is_touching"),
    [
        # Beside the long side, 200 mm from the centre line.
        (2449.0, 5000.0, True),
        (2451.0, 5000.0, False),
        # Past the short side, 500 mm from the centre.
        (2000.0, 5749.0, True),
        (2000.0, 5751.0, False),
        # Diagonal from the corner at (2200, 5500): 3-4-5 triangle, 245 mm and 255 mm away.
        (2347.0, 5696.0, True),
        (2353.0, 5704.0, False),
        # Inside the crate.
        (2000.0, 5000.0, True),
    ],
)
def test_body_touches_a_turned_rectangle_at_its_edge(clearance, x_mm, y_mm, is_touching):
    assert clearance.touches(x_mm, y_mm, CRATE) is is_touching


def test_a_step_over_an_obstacle_is_not_clear_when_both_ends_are(clearance):
    start_mm = (1000.0, 5000.0)
    end_mm = (3000.0, 5000.0)
    assert clearance.has_room(*start_mm, (PILLAR,))
    assert clearance.has_room(*end_mm, (PILLAR,))

    assert not clearance.is_step_clear(start_mm, end_mm, (PILLAR,))
    assert clearance.is_step_clear(start_mm, end_mm, ())


def test_a_step_into_a_wall_is_not_clear(clearance):
    assert not clearance.is_step_clear((3000.0, 5000.0), (WALL_X_MM - 100.0, 5000.0), ())


@pytest.mark.parametrize("obstacle", [PILLAR, CRATE], ids=["circle", "rectangle"])
def test_a_body_can_walk_off_an_obstacle_that_moved_onto_it(clearance, obstacle):
    # A cart gives way to nothing and the robot can drive into the body. If every step
    # from an overlap was refused, the body would be held for as long as the overlap lasts.
    start_mm = (2100.0, 5000.0)
    assert clearance.touches(*start_mm, obstacle)

    assert clearance.is_step_clear(start_mm, (2140.0, 5000.0), (obstacle,))
    assert not clearance.is_step_clear(start_mm, (2060.0, 5000.0), (obstacle,))


def test_leaving_one_obstacle_does_not_open_the_way_into_the_next(clearance):
    start_mm = (2100.0, 5000.0)
    post = ObstaclePose("post", 2420.0, 5000.0, 0.0, CircleShape(50.0))

    assert not clearance.is_step_clear(start_mm, (2140.0, 5000.0), (PILLAR, post))


def test_an_uneven_outline_counts_as_the_circle_around_it(clearance):
    uneven = ObstaclePose("uneven", 2000.0, 5000.0, 0.0, OutlineShape((50.0, 100.0, 60.0)))

    assert clearance.touches(2349.0, 5000.0, uneven)
    assert not clearance.touches(2351.0, 5000.0, uneven)
