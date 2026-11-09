import dataclasses

import numpy as np
import pytest

from nuuops_sim.model import Goal, Pose, Route, WorldModel


def make_world(line_segments_mm=None, points_mm=None):
    return WorldModel(
        line_segments_mm=np.zeros((2, 4)) if line_segments_mm is None else line_segments_mm,
        points_mm=np.zeros((3, 2)) if points_mm is None else points_mm,
        goals=(Goal("A", Pose(1, 2, 3)), Goal("B", Pose(4, 5, 6))),
        docks=(),
        forbidden_areas=(),
        routes=(),
        min_corner_mm=(0.0, 0.0),
        max_corner_mm=(10.0, 10.0),
    )


def test_goal_lookup_and_names():
    world = make_world()
    assert world.goal("B").pose == Pose(4, 5, 6)
    assert world.goal_names() == ("A", "B")


def test_unknown_goal_names_the_goal_and_known_ones():
    with pytest.raises(KeyError, match=r"unknown goal 'Z'.*'A'"):
        make_world().goal("Z")


def test_arrays_are_read_only_even_for_the_callers_array():
    source = np.zeros((2, 4))
    world = make_world(line_segments_mm=source)
    with pytest.raises(ValueError, match="read-only"):
        world.line_segments_mm[0, 0] = 1.0
    with pytest.raises(ValueError, match="read-only"):
        world.points_mm[0, 0] = 1.0
    source[0, 0] = 9.0
    assert world.line_segments_mm[0, 0] == 0.0


def test_bad_shapes_rejected():
    with pytest.raises(ValueError, match="line_segments_mm"):
        make_world(line_segments_mm=np.zeros((2, 3)))
    with pytest.raises(ValueError, match="points_mm"):
        make_world(points_mm=np.zeros(4))


def test_fields_are_immutable():
    with pytest.raises(dataclasses.FrozenInstanceError):
        make_world().goals = ()


def test_route_lookup_and_unknown_route_names_the_known_ones():
    route = Route("loop", ("A", "B"))
    world = dataclasses.replace(make_world(), routes=(route,))

    assert world.route("loop") is route
    with pytest.raises(KeyError, match=r"unknown route 'Z'.*'loop'"):
        world.route("Z")
