from pathlib import Path

import pytest

from nuuops_sim.config import RobotProfileLoader
from nuuops_sim.importer import MapConfigReader

PROFILE_PATH = Path("profiles/ld90-nuusku.yaml")
MAP_PATH = Path("maps/robomo.map")
MAP_CONFIG = MapConfigReader().read(MAP_PATH)


def parse_ignore(text: str) -> list[tuple[float, float]]:
    pairs = (part.split(":") for part in text.split(","))
    return [(float(start), float(end)) for start, end in pairs]


@pytest.mark.parametrize("laser_name", ["Laser_1", "Laser_2"])
def test_profile_ignored_sectors_equal_the_map_laser_ignore(laser_name):
    profile = RobotProfileLoader().load(PROFILE_PATH, MAP_CONFIG)
    laser = next(item for item in profile.lasers if item.name == laser_name)

    assert laser.ignored_sectors_deg == parse_ignore(MAP_CONFIG[(laser_name, "LaserIgnore")])
