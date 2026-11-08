import dataclasses

import pytest

from nuuops_sim.model import Dock, Goal, Pose


@pytest.mark.parametrize("value_class", [Goal, Dock])
def test_named_pose_is_immutable(value_class):
    item = value_class("A", Pose(1, 2, 3))
    assert item.pose.heading_deg == 3
    with pytest.raises(dataclasses.FrozenInstanceError):
        item.name = "B"
