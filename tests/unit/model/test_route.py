import dataclasses

import pytest

from nuuops_sim.model import Route


def test_route_is_immutable():
    route = Route("r", ("a", "b"))
    assert route.goal_names == ("a", "b")
    with pytest.raises(dataclasses.FrozenInstanceError):
        route.name = "x"
