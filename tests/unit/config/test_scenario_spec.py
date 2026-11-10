from pathlib import Path

import pytest
import yaml

from nuuops_sim.config import (
    BlindLaserFault,
    ConfigLoadError,
    DelayOutputFault,
    ScenarioLoader,
)
from nuuops_sim.model import Pose

SCENARIO_DIR = Path("scenarios")
MAP_PATH = Path("maps/robomo.map")


def _mutated(tmp_path: Path, mutate) -> Path:
    document = yaml.safe_load((SCENARIO_DIR / "stop-interrupts-goto.yaml").read_text())
    mutate(document)
    path = tmp_path / "scenario.yaml"
    path.write_text(yaml.safe_dump(document), encoding="utf-8")
    return path


def test_goto_arrive_loads() -> None:
    spec = ScenarioLoader().load(SCENARIO_DIR / "goto-arrive.yaml")

    assert spec.name == "goto-arrive"
    assert spec.seed == 1
    assert spec.checks[0].lines == ("Going to Stage", "Arrived at Stage")


def test_stop_interrupts_goto_loads_people_and_faults() -> None:
    spec = ScenarioLoader().load(SCENARIO_DIR / "stop-interrupts-goto.yaml")

    assert spec.people[0].id == "person-1"
    assert spec.people[0].group is None
    assert spec.faults[0].at_s == 5
    assert spec.faults[0].body.type == "force_localization_score"


@pytest.mark.parametrize(
    ("file_name", "goal_name"),
    [("goto-arrive.yaml", "Stage"), ("stop-interrupts-goto.yaml", "Lab Entrance")],
)
def test_shipped_checks_name_goals_that_exist_in_the_map(file_name: str, goal_name: str) -> None:
    spec = ScenarioLoader().load(SCENARIO_DIR / file_name)
    map_text = MAP_PATH.read_text(errors="ignore")

    assert all(goal_name in line for line in spec.checks[0].lines)
    assert f'"" ICON "{goal_name}"' in map_text


def test_start_pose_converts_to_model_pose() -> None:
    spec = ScenarioLoader().load(SCENARIO_DIR / "goto-arrive.yaml")

    assert spec.to_pose() == Pose(x_mm=5892, y_mm=-2549, heading_deg=88.013863)


def test_unknown_fault_type_is_rejected(tmp_path: Path) -> None:
    path = _mutated(tmp_path, lambda doc: doc["faults"][0]["body"].update(type="explode"))

    with pytest.raises(ConfigLoadError, match="explode"):
        ScenarioLoader().load(path)


def test_fault_with_missing_parameter_names_the_field(tmp_path: Path) -> None:
    path = _mutated(tmp_path, lambda doc: doc["faults"][0]["body"].pop("hold_s"))

    with pytest.raises(ConfigLoadError, match="hold_s"):
        ScenarioLoader().load(path)


def test_every_fault_type_parses(tmp_path: Path) -> None:
    bodies = [
        {"type": "drop_connection"},
        {"type": "delay_output", "delay_ms": 500, "duration_s": 2},
        {"type": "drop_next_lines", "count": 2},
        {"type": "reorder_next_lines", "count": 2},
        {"type": "force_localization_score", "score": 0.1, "hold_s": 1},
        {"type": "blind_laser", "laser_name": "Laser_1", "hold_s": 1},
        {"type": "block_goal", "goal_name": "Stage"},
        {"type": "fail_next_drive"},
        {"type": "raise_estop", "hold_s": 1},
        {"type": "stall_telemetry", "hold_s": 12},
        {"type": "step_back_clock", "step_ms": 500},
    ]
    path = _mutated(
        tmp_path,
        lambda doc: doc.update(
            faults=[{"at_s": index, "body": b} for index, b in enumerate(bodies)]
        ),
    )

    spec = ScenarioLoader().load(path)

    assert [fault.body.type for fault in spec.faults] == [b["type"] for b in bodies]
    assert isinstance(spec.faults[1].body, DelayOutputFault)
    assert isinstance(spec.faults[5].body, BlindLaserFault)


def test_unknown_scenario_key_is_rejected(tmp_path: Path) -> None:
    path = _mutated(tmp_path, lambda doc: doc.update(speed=3))

    with pytest.raises(ConfigLoadError, match="speed"):
        ScenarioLoader().load(path)


def test_negative_fault_time_is_rejected(tmp_path: Path) -> None:
    path = _mutated(tmp_path, lambda doc: doc["faults"][0].update(at_s=-1))

    with pytest.raises(ConfigLoadError, match="at_s"):
        ScenarioLoader().load(path)


def test_unknown_check_type_is_rejected(tmp_path: Path) -> None:
    path = _mutated(tmp_path, lambda doc: doc["checks"][0].update(type="other"))

    with pytest.raises(ConfigLoadError, match="type"):
        ScenarioLoader().load(path)
