import logging
from unittest.mock import MagicMock

import pytest

from nuuops_sim.app.robot_contact_check import ROBOT_CONTACT_CHECK_NAME, RobotContactCheck
from nuuops_sim.model import ManualPersonState, PersonMoveRequest
from nuuops_sim.port.arcl_fault_target import ArclFaultTarget
from nuuops_sim.port.navigation_fault_target import NavigationFaultTarget
from nuuops_sim.port.sensor_fault_target import SensorFaultTarget
from nuuops_sim.runtime import SimClock
from nuuops_sim.scenario.fault_targets import FaultTargets
from nuuops_sim.scenario.scenario_runner import ScenarioRunner
from nuuops_sim.service import ManualPerson

TICK_S = 0.1
TICK_US = 100_000
LOGGER_NAME = "nuuops_sim.app.robot_contact_check"
PERSON = ManualPersonState(
    person_id="person-clicked-1",
    x_mm=2500.0,
    y_mm=2000.0,
    heading_deg=180.0,
    leg_centres_mm=((2500.0, 1880.0), (2500.0, 2120.0)),
    move_request=PersonMoveRequest(0, 0),
)


class Rig:
    def __init__(self) -> None:
        self.person = MagicMock(spec=ManualPerson)
        self.person.state.return_value = PERSON
        self.person.is_touching_robot.return_value = False
        targets = FaultTargets(
            MagicMock(spec=ArclFaultTarget),
            MagicMock(spec=SensorFaultTarget),
            MagicMock(spec=NavigationFaultTarget),
        )
        self.runner = ScenarioRunner("demo", [], targets, [])
        self._clock = SimClock()
        self._check = RobotContactCheck(self.person, self._clock, self.runner)

    def tick(self, is_touching: bool) -> None:  # noqa: FBT001
        self.person.is_touching_robot.return_value = is_touching
        self._clock.advance()
        self._check.step(TICK_S)

    def remove_person(self) -> None:
        self.person.state.return_value = None

    def place_person(self) -> None:
        self.person.state.return_value = PERSON


def test_a_run_with_no_contact_has_no_failure(caplog: pytest.LogCaptureFixture) -> None:
    rig = Rig()

    with caplog.at_level(logging.ERROR, logger=LOGGER_NAME):
        rig.tick(is_touching=False)

    assert rig.runner.result().outcomes == ()
    assert caplog.records == []


def test_robot_contact_fails_the_run_and_is_logged_once(caplog: pytest.LogCaptureFixture) -> None:
    # A robot that touches the person is a failed rehearsal, so the exit code must show it.
    # One error for each contact keeps the log readable when the contact lasts many ticks.
    rig = Rig()

    with caplog.at_level(logging.ERROR, logger=LOGGER_NAME):
        rig.tick(is_touching=False)
        rig.tick(is_touching=True)
        rig.tick(is_touching=True)

    result = rig.runner.result()
    (outcome,) = result.outcomes
    assert (outcome.check_name, outcome.is_passed) == (ROBOT_CONTACT_CHECK_NAME, False)
    assert outcome.reason == "the robot touched person person-clicked-1 at tick 2"
    assert outcome.decided_at_us == 2 * TICK_US
    assert result.exit_code() == 1
    assert [record.getMessage() for record in caplog.records] == [
        "rehearsal failed: the robot touches person person-clicked-1 at tick 2"
    ]


def test_a_second_contact_is_logged_again_and_the_first_one_stays_the_cause(
    caplog: pytest.LogCaptureFixture,
) -> None:
    rig = Rig()

    with caplog.at_level(logging.ERROR, logger=LOGGER_NAME):
        for is_touching in (True, False, True):
            rig.tick(is_touching)

    (outcome,) = rig.runner.result().outcomes
    assert outcome.decided_at_us == 1 * TICK_US
    assert len(caplog.records) == 2


def test_the_failure_stays_after_the_person_is_removed(caplog: pytest.LogCaptureFixture) -> None:
    # The tester must not clear a failed rehearsal with a removal of the person. The next
    # placed person starts clean in the log, so its contact is logged again.
    rig = Rig()

    with caplog.at_level(logging.ERROR, logger=LOGGER_NAME):
        rig.tick(is_touching=True)
        rig.remove_person()
        rig.tick(is_touching=False)
        rig.place_person()
        rig.tick(is_touching=True)

    assert rig.runner.result().exit_code() == 1
    assert len(caplog.records) == 2
