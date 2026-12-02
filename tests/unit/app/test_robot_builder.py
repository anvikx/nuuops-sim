from pathlib import Path

from nuuops_sim.app.robot_builder import RobotBuilder
from nuuops_sim.config import RobotProfileLoader
from nuuops_sim.engine import RenderMode
from nuuops_sim.importer.aria_map_importer import AriaMapImporter
from nuuops_sim.importer.map_config_reader import MapConfigReader
from nuuops_sim.model import Pose
from nuuops_sim.runtime import SeedSource, SimClock

REPO = Path(__file__).resolve().parents[3]
MAP_PATH = REPO / "maps/robomo.map"
PROFILE_PATH = REPO / "profiles/ld90-nuusku.yaml"
SEED = 1
TRAIL_S = 300.0
# Idle drain is 0.0028 percent per second, so this takes the battery from 94.7 percent
# below the 30 percent refill level of the shipped profile.
LONG_IDLE_S = 30_000.0


def test_built_battery_refills_at_the_profile_level() -> None:
    profile = RobotProfileLoader().load(PROFILE_PATH, MapConfigReader().read(MAP_PATH))
    world = AriaMapImporter().load(MAP_PATH)
    builder = RobotBuilder(SeedSource(SEED), SimClock(), RenderMode.HEADLESS, TRAIL_S, None)
    parts = builder.build(world, profile, Pose(10320.0, 4273.0, 0.0))

    parts.battery.step(LONG_IDLE_S, 0.0)

    assert parts.battery.state_of_charge_percent == 100.0
