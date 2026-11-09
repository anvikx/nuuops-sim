from pathlib import Path

import pytest

from nuuops_sim.config import RobotProfileLoader
from nuuops_sim.importer import MapConfigReader
from nuuops_sim.service import rules_from_profile

MAP_PATH = Path(__file__).parents[3] / "maps" / "robomo.map"
PROFILE_PATH = Path(__file__).parents[3] / "profiles" / "ld90-nuusku.yaml"

# Values of maps/robomo.map Path Planning Settings, read by hand from the map file.
MAP_SECONDS_TO_FAIL_S = 15.0
MAP_REPLAN_ATTEMPTS = 2
MAP_GOAL_OCCUPIED_FAIL_MM = 1000.0
MAP_GOAL_DISTANCE_TOL_MM = 100.0
MAP_GOAL_ANGLE_TOL_DEG = 2.0
MAP_WIDTH_MM = 500.0


@pytest.fixture(scope="module")
def profile():
    return RobotProfileLoader().load(PROFILE_PATH, MapConfigReader().read(MAP_PATH))


def test_rules_carry_the_map_fail_and_tolerance_values(profile) -> None:
    rules = rules_from_profile(profile)

    assert rules.seconds_to_fail_s == MAP_SECONDS_TO_FAIL_S
    assert rules.replan_attempt_limit == MAP_REPLAN_ATTEMPTS
    assert rules.goal_occupied_fail_distance_mm == MAP_GOAL_OCCUPIED_FAIL_MM
    assert rules.arrival_position_tolerance_mm == MAP_GOAL_DISTANCE_TOL_MM
    assert rules.arrival_heading_tolerance_deg == MAP_GOAL_ANGLE_TOL_DEG


def test_goal_occupied_radius_is_half_the_footprint_width(profile) -> None:
    assert rules_from_profile(profile).goal_occupied_radius_mm == MAP_WIDTH_MM / 2


def test_drive_timeout_is_the_watchdog_timeout(profile) -> None:
    assert rules_from_profile(profile).drive_command_timeout_s == profile.watchdog_timeout_s.value
