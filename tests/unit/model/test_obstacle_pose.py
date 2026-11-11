import dataclasses

import pytest

from nuuops_sim.model import CircleShape, ObstaclePose


def test_immutable():
    with pytest.raises(dataclasses.FrozenInstanceError):
        ObstaclePose("o", 0, 0, 0, CircleShape(1)).x_mm = 2
