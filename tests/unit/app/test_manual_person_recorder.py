import json
from pathlib import Path
from unittest.mock import MagicMock

from nuuops_sim.app.manual_person_recorder import MANUAL_PERSON_RECORD_TYPE, ManualPersonRecorder
from nuuops_sim.log.run_log_writer import RunLogWriter
from nuuops_sim.model import ManualPersonState, PersonMoveRequest, Pose
from nuuops_sim.port import SimEnginePort
from nuuops_sim.runtime import SimClock
from nuuops_sim.service import ManualPerson

TICK_S = 0.1
ROBOT_POSE = Pose(1000.0, 2000.0, 90.0)
PERSON = ManualPersonState(
    person_id="person-clicked-1",
    x_mm=2500.0,
    y_mm=2000.0,
    heading_deg=180.0,
    leg_centres_mm=((2500.0, 1880.0), (2500.0, 2120.0)),
    move_request=PersonMoveRequest(-1, 0),
)


class Rig:
    def __init__(self, tmp_path: Path) -> None:
        self.person = MagicMock(spec=ManualPerson)
        self.person.state.return_value = PERSON
        self.person.is_touching_robot.return_value = False
        engine = MagicMock(spec=SimEnginePort)
        engine.true_pose.return_value = ROBOT_POSE
        self.clock = SimClock()
        self._log_path = tmp_path / "run.jsonl"
        self._run_log = RunLogWriter(self._log_path)
        self._run_log.open({})
        self.recorder = ManualPersonRecorder(self.person, engine, self.clock, self._run_log)

    def tick(self) -> None:
        self.clock.advance()
        self.recorder.step(TICK_S)

    def records(self) -> list[dict[str, object]]:
        self._run_log.close()
        lines = self._log_path.read_text().splitlines()
        records = [json.loads(line) for line in lines]
        return [record for record in records if record["type"] == MANUAL_PERSON_RECORD_TYPE]


def test_no_record_before_a_person_is_placed(tmp_path: Path) -> None:
    rig = Rig(tmp_path)
    rig.person.state.return_value = None

    rig.tick()

    assert rig.records() == []


def test_each_tick_records_the_person_and_the_robot(tmp_path: Path) -> None:
    # The evaluation compares the perception track with these values, tick for tick.
    rig = Rig(tmp_path)

    rig.tick()
    rig.tick()

    first, second = rig.records()
    assert first["payload"] == {
        "tick_count": 1,
        "person_id": "person-clicked-1",
        "x_mm": 2500.0,
        "y_mm": 2000.0,
        "heading_deg": 180.0,
        "leg_centres_mm": [[2500.0, 1880.0], [2500.0, 2120.0]],
        "move_x_sign": -1,
        "move_y_sign": 0,
        "robot_x_mm": 1000.0,
        "robot_y_mm": 2000.0,
        "robot_heading_deg": 90.0,
        "is_touching_robot": False,
    }
    assert second["payload"]["tick_count"] == 2


def test_robot_contact_is_flagged_in_each_record_of_the_contact(tmp_path: Path) -> None:
    # The evaluation needs each tick of a contact, not only the first one.
    rig = Rig(tmp_path)

    rig.tick()
    rig.person.is_touching_robot.return_value = True
    rig.tick()
    rig.tick()

    flags = [record["payload"]["is_touching_robot"] for record in rig.records()]
    assert flags == [False, True, True]
