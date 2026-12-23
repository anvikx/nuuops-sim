from pathlib import Path

import pytest
import yaml

from nuuops_sim.config import ConfigLoadError, RobotProfileLoader, UnknownProfileValueError
from nuuops_sim.importer import MapConfigReader

PROFILE_PATH = Path("profiles/ld90-nuusku.yaml")
MAP_PATH = Path("maps/robomo.map")
MAP_CONFIG = MapConfigReader().read(MAP_PATH)


def _profile_text() -> str:
    return PROFILE_PATH.read_text(encoding="utf-8")


def _write(tmp_path: Path, content: str) -> Path:
    path = tmp_path / "profile.yaml"
    path.write_text(content, encoding="utf-8")
    return path


def _mutated(tmp_path: Path, mutate) -> Path:
    document = yaml.safe_load(_profile_text())
    mutate(document)
    return _write(tmp_path, yaml.safe_dump(document))


def test_shipped_profile_loads_with_robot_values() -> None:
    profile = RobotProfileLoader().load(PROFILE_PATH, MAP_CONFIG)

    assert profile.max_reverse_velocity_mm_s.value == 210
    assert profile.max_reverse_velocity_mm_s.source == "from_robot"
    assert profile.wheel_base_mm.value is None
    assert profile.idle_temperature_deg_c.value == 34
    assert profile.idle_temperature_deg_c.source == "from_robot"
    assert profile.drive_temperature_rise_deg_c.source == "assumed"
    assert profile.temperature_time_constant_s.source == "assumed"
    assert profile.wheel_base_mm.source == "unknown"
    assert [laser.name for laser in profile.lasers] == ["Laser_1", "Laser_2"]


def test_battery_refill_level_is_the_assumed_30_percent() -> None:
    # Sim only: the robot docks itself at AutoDockStateOfCharge instead.
    profile = RobotProfileLoader().load(PROFILE_PATH, MAP_CONFIG)

    assert profile.battery_refill_percent is not None
    assert profile.battery_refill_percent.value == 30
    assert profile.battery_refill_percent.source == "assumed"


def test_profile_without_refill_level_keeps_the_drain(tmp_path: Path) -> None:
    path = _mutated(tmp_path, lambda document: document.pop("battery_refill_percent"))

    assert RobotProfileLoader().load(path, MAP_CONFIG).battery_refill_percent is None


def test_task_move_values_come_from_the_robot_task_list() -> None:
    profile = RobotProfileLoader().load(PROFILE_PATH, MAP_CONFIG)

    task_values = (
        (profile.task_move_speed_mm_s, 400),
        (profile.task_front_clearance_mm, 200),
        (profile.task_side_clearance_mm, 50),
        (profile.task_blocked_fail_s, 2),
    )
    for sourced, expected in task_values:
        assert sourced.value == expected
        assert sourced.source == "from_robot"


def test_task_reverse_speed_is_assumed_as_the_reverse_limit() -> None:
    # No reverse move was read on the robot. Until it is, the task backs up at TransNegVelMax.
    profile = RobotProfileLoader().load(PROFILE_PATH, MAP_CONFIG)

    assert profile.task_reverse_speed_mm_s.value == profile.max_reverse_velocity_mm_s.value
    assert profile.task_reverse_speed_mm_s.source == "assumed"


def test_watchdog_timeout_is_the_assumed_half_second() -> None:
    profile = RobotProfileLoader().load(PROFILE_PATH, MAP_CONFIG)

    assert profile.watchdog_timeout_s.value == 0.5
    assert profile.watchdog_timeout_s.source == "assumed"


def test_body_spec_carries_the_map_decelerations(tmp_path: Path) -> None:
    def fill(document) -> None:
        for laser in document["lasers"]:
            laser["beam_count"] = {"value": 541, "source": "from_record"}
            laser["max_range_mm"] = {"value": 30000, "source": "from_record"}
            laser["scan_rate_hz"] = {"value": 25, "source": "from_record"}

    profile = RobotProfileLoader().load(_mutated(tmp_path, fill), MAP_CONFIG)

    body = profile.to_body_spec()
    assert body.linear_deceleration_mm_s2 == 300
    assert body.angular_deceleration_deg_s2 == float(
        MAP_CONFIG[("Path Planning Settings", "GoalRotDecel")]
    )
    assert body.emergency_deceleration_mm_s2 == 1300


def test_negative_speed_is_rejected_with_field_name(tmp_path: Path) -> None:
    path = _mutated(tmp_path, lambda doc: doc["max_reverse_velocity_mm_s"].update(value=-5))

    with pytest.raises(ConfigLoadError, match="max_reverse_velocity_mm_s"):
        RobotProfileLoader().load(path, MAP_CONFIG)


def test_unknown_key_is_rejected_with_key_name(tmp_path: Path) -> None:
    path = _mutated(tmp_path, lambda doc: doc.update(max_speed=1))

    with pytest.raises(ConfigLoadError, match="max_speed"):
        RobotProfileLoader().load(path, MAP_CONFIG)


def test_missing_field_is_rejected_with_field_name(tmp_path: Path) -> None:
    path = _mutated(tmp_path, lambda doc: doc.pop("footprint_width_mm"))

    with pytest.raises(ConfigLoadError, match="footprint_width_mm"):
        RobotProfileLoader().load(path, MAP_CONFIG)


def test_known_source_with_null_value_is_rejected(tmp_path: Path) -> None:
    path = _mutated(tmp_path, lambda doc: doc["wheel_base_mm"].update(source="from_robot"))

    with pytest.raises(ConfigLoadError, match="needs a value"):
        RobotProfileLoader().load(path, MAP_CONFIG)


def test_value_with_unknown_source_is_rejected(tmp_path: Path) -> None:
    path = _mutated(tmp_path, lambda doc: doc["max_reverse_velocity_mm_s"].update(source="unknown"))

    with pytest.raises(ConfigLoadError, match="needs value null"):
        RobotProfileLoader().load(path, MAP_CONFIG)


def test_source_outside_closed_set_is_rejected(tmp_path: Path) -> None:
    path = _mutated(tmp_path, lambda doc: doc["max_reverse_velocity_mm_s"].update(source="guessed"))

    with pytest.raises(ConfigLoadError, match="max_reverse_velocity_mm_s"):
        RobotProfileLoader().load(path, MAP_CONFIG)


def test_unreadable_and_non_mapping_files_are_rejected(tmp_path: Path) -> None:
    with pytest.raises(ConfigLoadError, match="cannot read"):
        RobotProfileLoader().load(tmp_path / "missing.yaml", MAP_CONFIG)
    with pytest.raises(ConfigLoadError, match="cannot read"):
        RobotProfileLoader().load(_write(tmp_path, "a: [unclosed"), MAP_CONFIG)
    with pytest.raises(ConfigLoadError, match="mapping"):
        RobotProfileLoader().load(_write(tmp_path, "- 1\n- 2\n"), MAP_CONFIG)


def test_shipped_lasers_convert_to_laser_specs() -> None:
    profile = RobotProfileLoader().load(PROFILE_PATH, MAP_CONFIG)

    beam_counts = [laser.beam_count for laser in profile.laser_specs()]

    assert beam_counts == [541, 47]


def test_laser_2_beam_step_is_the_step_read_on_the_robot() -> None:
    # A live read on the robot showed about 2.7 degrees between Laser_2 points. A finer step
    # would give the floor laser more points per obstacle than the robot sends.
    profile = RobotProfileLoader().load(PROFILE_PATH, MAP_CONFIG)

    laser_2 = profile.laser_specs()[1]
    step_deg = laser_2.fov_deg / (laser_2.beam_count - 1)

    assert laser_2.name == "Laser_2"
    assert 2.6 <= step_deg <= 2.8


def test_lasers_cannot_become_specs_while_values_are_unknown(tmp_path: Path) -> None:
    def forget_beam_count(document) -> None:
        document["lasers"][0]["beam_count"] = {"value": None, "source": "unknown"}

    profile = RobotProfileLoader().load(_mutated(tmp_path, forget_beam_count), MAP_CONFIG)

    with pytest.raises(UnknownProfileValueError, match=r"lasers\[Laser_1\]\.beam_count"):
        profile.laser_specs()


def test_fully_known_lasers_convert_to_laser_specs(tmp_path: Path) -> None:
    def fill(document) -> None:
        for laser in document["lasers"]:
            laser["beam_count"] = {"value": 541, "source": "from_record"}
            laser["max_range_mm"] = {"value": 30000, "source": "from_record"}
            laser["scan_rate_hz"] = {"value": 25, "source": "from_record"}

    profile = RobotProfileLoader().load(_mutated(tmp_path, fill), MAP_CONFIG)

    first, second = profile.laser_specs()
    assert (first.name, first.mount_x_mm, first.fov_deg, first.beam_count) == (
        "Laser_1",
        267,
        270,
        541,
    )
    assert second.name == "Laser_2"


def test_map_entries_take_the_value_under_their_own_parent() -> None:
    profile = RobotProfileLoader().load(PROFILE_PATH, MAP_CONFIG)

    assert profile.max_linear_velocity_mm_s.value == 1000
    assert profile.max_linear_velocity_mm_s.source == "map"
    assert profile.max_angular_velocity_deg_s.value == 120
    # Docking says 50. Path Planning Settings says 100. Reading by name alone would mix them.
    assert profile.front_clearance_mm.value == 100
    assert MAP_CONFIG[("Docking", "FrontClearance")] == "50"
    assert profile.docking_linear_velocity_mm_s.value == 100
    assert profile.replan_attempt_limit.require("replan_attempt_limit") == 2
    assert profile.slow_down_localization_score_threshold.value == 0.6
    assert profile.localization_pass_score.value == 0.1
    assert profile.localization_pass_score.source == "map"
    assert profile.plan_free_space_mm.value == 1000


def test_footprint_length_is_front_plus_rear_length_of_the_map() -> None:
    profile = RobotProfileLoader().load(PROFILE_PATH, MAP_CONFIG)

    front_mm = float(MAP_CONFIG[("General", "LengthFront")])
    rear_mm = float(MAP_CONFIG[("General", "LengthRear")])
    assert profile.footprint_length_mm.value == front_mm + rear_mm


def test_laser_mounts_come_from_the_map() -> None:
    profile = RobotProfileLoader().load(PROFILE_PATH, MAP_CONFIG)

    assert [laser.mount_x_mm.value for laser in profile.lasers] == [267, 267]
    assert profile.lasers[0].mount_x_mm.parameter == "Laser_1/LaserX"


def test_missing_map_parameter_fails_with_its_name() -> None:
    config = {key: value for key, value in MAP_CONFIG.items() if key[1] != "GoalAngleTol"}

    with pytest.raises(ConfigLoadError, match="Path Planning Settings/GoalAngleTol"):
        RobotProfileLoader().load(PROFILE_PATH, config)


def test_non_numeric_map_value_fails_with_its_name() -> None:
    config = {**MAP_CONFIG, ("Path Planning Settings", "MaxSpeed"): "fast"}

    with pytest.raises(ConfigLoadError, match=r"Path Planning Settings/MaxSpeed.*not a number"):
        RobotProfileLoader().load(PROFILE_PATH, config)


def test_planner_settings_come_from_the_map() -> None:
    profile = RobotProfileLoader().load(PROFILE_PATH, MAP_CONFIG)

    assert profile.plan_resolution_mm.value == 70
    assert profile.use_radius_for_plan.value is False
    assert profile.side_clearance_at_slow_speed_mm.value == 50
    assert profile.side_clearance_at_fast_speed_mm.value == 75


def test_map_bool_on_a_number_field_is_rejected() -> None:
    # Pydantic would read "true" as 1.0 mm/s. A flag must never pass as a number.
    config = {**MAP_CONFIG, ("Path Planning Settings", "MaxSpeed"): "true"}

    with pytest.raises(ConfigLoadError, match="input_value=True, input_type=bool"):
        RobotProfileLoader().load(PROFILE_PATH, config)


def test_map_number_on_a_bool_field_is_rejected() -> None:
    config = {**MAP_CONFIG, ("Path Planning Settings", "UseRadiusForPlan"): "1"}

    with pytest.raises(ConfigLoadError, match="use_radius_for_plan"):
        RobotProfileLoader().load(PROFILE_PATH, config)


def test_value_given_with_source_map_is_rejected(tmp_path: Path) -> None:
    path = _mutated(tmp_path, lambda doc: doc["front_clearance_mm"].update(value=100))

    with pytest.raises(ConfigLoadError, match=r"Path Planning Settings/FrontClearance.*value"):
        RobotProfileLoader().load(path, MAP_CONFIG)


def test_source_map_without_parameter_is_rejected(tmp_path: Path) -> None:
    path = _mutated(tmp_path, lambda doc: doc["front_clearance_mm"].pop("parameter"))

    with pytest.raises(ConfigLoadError, match="needs a parameter"):
        RobotProfileLoader().load(path, MAP_CONFIG)


def test_parameter_on_a_non_map_source_is_rejected(tmp_path: Path) -> None:
    path = _mutated(
        tmp_path, lambda doc: doc["max_reverse_velocity_mm_s"].update(parameter="Robot config/X")
    )

    with pytest.raises(ConfigLoadError, match="must not name a map parameter"):
        RobotProfileLoader().load(path, MAP_CONFIG)
