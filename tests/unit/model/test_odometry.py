import dataclasses

import pytest

from nuuops_sim.model import Odometry, Pose, Twist


def test_odometry_keeps_total_distance_and_is_immutable():
    odometry = Odometry(Pose(1, 2, 3), Twist(4, 5), 600.0)
    assert odometry.distance_mm == 600.0
    assert odometry.pose == Pose(1, 2, 3)
    with pytest.raises(dataclasses.FrozenInstanceError):
        odometry.distance_mm = 0
