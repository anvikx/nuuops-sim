import dataclasses

import pytest

from nuuops_sim.model import ObstaclePose


@pytest.mark.parametrize("radius", [0, -1])
def test_non_positive_radius_rejected(radius):
    with pytest.raises(ValueError, match="radius_mm"):
        ObstaclePose("o", 0, 0, radius)


def test_immutable():
    with pytest.raises(dataclasses.FrozenInstanceError):
        ObstaclePose("o", 0, 0, 1).x_mm = 2
