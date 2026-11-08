import pytest
from engine_helpers import CENTRE_LASER, SECOND_LASER, make_body, make_world

from nuuops_sim.engine import IRSimEngine
from nuuops_sim.model import Pose


@pytest.fixture
def engine() -> IRSimEngine:
    engine = IRSimEngine()
    engine.reset(make_world(), make_body(CENTRE_LASER, SECOND_LASER), Pose(0.0, 0.0, 0.0))
    return engine
