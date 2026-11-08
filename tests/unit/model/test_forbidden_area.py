import dataclasses

import pytest

from nuuops_sim.model import ForbiddenArea

# L shape, concave: the notch (top right) must be outside.
L_SHAPE_CORNERS = ((0, 0), (200, 0), (200, 100), (100, 100), (100, 200), (0, 200))


def test_square_inside_and_outside():
    area = ForbiddenArea("square", ((0, 0), (100, 0), (100, 100), (0, 100)))
    assert area.contains(50, 50)
    assert not area.contains(150, 50)
    assert not area.contains(50, -1)


def test_border_and_corner_count_as_inside():
    area = ForbiddenArea("square", ((0, 0), (100, 0), (100, 100), (0, 100)))
    assert area.contains(0, 50)
    assert area.contains(50, 100)
    assert area.contains(100, 100)


def test_concave_notch_is_outside():
    area = ForbiddenArea("l_shape", L_SHAPE_CORNERS)
    assert area.contains(50, 150)
    assert area.contains(150, 50)
    assert not area.contains(150, 150)


def test_too_few_corners_rejected():
    with pytest.raises(ValueError, match="at least 3"):
        ForbiddenArea("bad", ((0, 0), (1, 1)))


def test_immutable():
    area = ForbiddenArea("square", ((0, 0), (1, 0), (1, 1)))
    with pytest.raises(dataclasses.FrozenInstanceError):
        area.name = "x"
