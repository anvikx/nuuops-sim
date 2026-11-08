import dataclasses

import pytest

from nuuops_sim.model import Person


@pytest.mark.parametrize("radius", [0, -1])
def test_non_positive_radius_rejected(radius):
    with pytest.raises(ValueError, match="radius_mm"):
        Person("p", 0, 0, 0, 0, radius)


def test_immutable():
    with pytest.raises(dataclasses.FrozenInstanceError):
        Person("p", 0, 0, 1, 1, 200).velocity_x_mm_s = 2
