import pytest

from nuuops_sim.model import CircleShape, Pose, RectangleShape


@pytest.mark.parametrize(("length_mm", "width_mm"), [(0, 1), (1, 0), (-1, 1)])
def test_non_positive_side_rejected(length_mm, width_mm):
    with pytest.raises(ValueError, match="length_mm and width_mm"):
        RectangleShape(length_mm, width_mm)


@pytest.mark.parametrize("radius_mm", [0, -1])
def test_non_positive_radius_rejected(radius_mm):
    with pytest.raises(ValueError, match="radius_mm"):
        CircleShape(radius_mm)


def test_corners_turn_with_the_heading():
    # Length 4 along the heading, width 2 across it. At 90 deg the length points along y.
    corners = RectangleShape(4.0, 2.0).corners_mm(Pose(10.0, 20.0, 90.0))

    assert [(round(x, 9), round(y, 9)) for x, y in corners] == [
        (9.0, 22.0),
        (9.0, 18.0),
        (11.0, 18.0),
        (11.0, 22.0),
    ]
