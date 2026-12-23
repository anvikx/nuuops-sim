import dataclasses

import numpy as np
import pytest

from nuuops_sim.model import RangePoints


def test_from_float_mm_rounds_half_to_even_once():
    # np.rint is the one rounding step of the scan path. A second rounding in a protocol
    # encoder would move points that are already whole millimetres.
    points = RangePoints.from_float_mm("Laser_1", 7, np.array([[0.5, 1.5], [-0.5, 2.4]]))

    assert points.points_mm.tolist() == [[0, 2], [0, 2]]
    assert points.points_mm.dtype == np.int64
    assert points.device_name == "Laser_1"
    assert points.stamp_us == 7


def test_points_are_read_only_and_detached_from_the_source():
    source = np.array([[1, 2]], dtype=np.int64)
    points = RangePoints("Laser_1", 0, source)

    with pytest.raises(ValueError, match="read-only"):
        points.points_mm[0, 0] = 9
    source[0, 0] = 9
    assert points.points_mm[0, 0] == 1


def test_a_scan_with_no_point_is_valid():
    points = RangePoints.from_float_mm("Laser_1", 0, np.empty((0, 2)))

    assert points.points_mm.shape == (0, 2)


@pytest.mark.parametrize("shape", [(4,), (2, 3), (1, 2, 2)])
def test_a_wrong_shape_is_refused(shape):
    with pytest.raises(ValueError, match="shape"):
        RangePoints.from_float_mm("Laser_1", 0, np.zeros(shape))


def test_fields_are_immutable():
    points = RangePoints.from_float_mm("Laser_1", 0, np.empty((0, 2)))

    with pytest.raises(dataclasses.FrozenInstanceError):
        points.stamp_us = 1
