import dataclasses

import numpy as np
import pytest

from nuuops_sim.model import LaserScan


def test_arrays_read_only_and_detached_from_source():
    angles = np.array([0.0, 1.0])
    ranges = np.array([100.0, 200.0])
    scan = LaserScan("front", 5, angles, ranges)
    with pytest.raises(ValueError, match="read-only"):
        scan.ranges_mm[0] = 1.0
    with pytest.raises(ValueError, match="read-only"):
        scan.angles_deg[0] = 1.0
    ranges[0] = 7.0
    assert scan.ranges_mm[0] == 100.0


def test_shape_mismatch_rejected():
    with pytest.raises(ValueError, match="differ"):
        LaserScan("front", 0, np.zeros(2), np.zeros(3))


def test_fields_immutable():
    scan = LaserScan("front", 0, np.zeros(1), np.zeros(1))
    with pytest.raises(dataclasses.FrozenInstanceError):
        scan.stamp_us = 1
