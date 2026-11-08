from collections.abc import Callable

import pytest
from contract_world import make_body, make_walled_room

from nuuops_sim.engine import IRSimEngine
from nuuops_sim.model import Pose
from nuuops_sim.port import SimEnginePort

START_POSE = Pose(0.0, 0.0, 0.0)

# One entry per adapter. A new engine adds one line here and inherits every contract test.
ENGINE_ADAPTERS: dict[str, Callable[[], SimEnginePort]] = {
    "irsim": IRSimEngine,
}


@pytest.fixture(params=ENGINE_ADAPTERS.values(), ids=ENGINE_ADAPTERS.keys())
def engine_factory(request: pytest.FixtureRequest) -> Callable[[], SimEnginePort]:
    factory: Callable[[], SimEnginePort] = request.param
    return factory


@pytest.fixture
def engine(engine_factory: Callable[[], SimEnginePort]) -> SimEnginePort:
    ready_engine = engine_factory()
    ready_engine.reset(make_walled_room(), make_body(), START_POSE)
    return ready_engine
