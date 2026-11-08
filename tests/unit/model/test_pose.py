import dataclasses

import pytest

from nuuops_sim.model import Pose


def test_theta_is_normalized_on_construction():
    assert Pose(0, 0, 270).heading_deg == pytest.approx(-90)
    assert Pose(0, 0, -180).heading_deg == pytest.approx(180)


def test_distance_to_is_euclidean_and_symmetric():
    start = Pose(0, 0, 0)
    target = Pose(3000, 4000, 90)
    assert start.distance_to(target) == pytest.approx(5000)
    assert target.distance_to(start) == pytest.approx(5000)


def test_pose_is_immutable():
    with pytest.raises(dataclasses.FrozenInstanceError):
        Pose(0, 0, 0).x_mm = 1
