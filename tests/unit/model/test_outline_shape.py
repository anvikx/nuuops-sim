import pytest

from nuuops_sim.model import OutlineShape


def test_outer_radius_is_the_farthest_point():
    assert OutlineShape((60.0, 80.0, 70.0)).outer_radius_mm == 80.0


def test_equal_outlines_are_equal():
    # The engine makes a new object when a shape differs from the last one.
    assert OutlineShape((60.0, 80.0, 70.0)) == OutlineShape((60.0, 80.0, 70.0))


@pytest.mark.parametrize("radii_mm", [(60.0, 80.0), (60.0, 0.0, 70.0), (60.0, -1.0, 70.0)])
def test_an_outline_without_an_area_is_rejected(radii_mm):
    with pytest.raises(ValueError, match="radii_mm"):
        OutlineShape(radii_mm)
