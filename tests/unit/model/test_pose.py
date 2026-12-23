import dataclasses

import numpy as np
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


def test_to_map_mm_turns_then_moves_the_points():
    # A point 1 m ahead of a robot that faces +y is 1 m up the y axis of the map.
    pose = Pose(5000, 2000, 90)

    map_points_mm = pose.to_map_mm(np.array([[1000.0, 0.0]]))

    assert map_points_mm == pytest.approx(np.array([[5000.0, 3000.0]]))


def test_to_map_mm_keeps_the_point_order():
    pose = Pose(100, 200, 180)

    map_points_mm = pose.to_map_mm(np.array([[10.0, 0.0], [0.0, 10.0]]))

    assert map_points_mm == pytest.approx(np.array([[90.0, 200.0], [100.0, 190.0]]))


def test_to_map_mm_of_no_points_keeps_the_shape():
    assert Pose(5000, 2000, 90).to_map_mm(np.empty((0, 2))).shape == (0, 2)
