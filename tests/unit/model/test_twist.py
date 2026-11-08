import dataclasses

import pytest

from nuuops_sim.model import Twist


def test_twist_is_immutable_and_comparable():
    twist = Twist(100.0, 5.0)
    assert twist == Twist(100.0, 5.0)
    with pytest.raises(dataclasses.FrozenInstanceError):
        twist.linear_mm_s = 1
