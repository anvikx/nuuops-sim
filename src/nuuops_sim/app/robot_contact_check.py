import logging

from nuuops_sim.runtime import SimClock
from nuuops_sim.scenario.scenario_runner import ScenarioRunner
from nuuops_sim.service import ManualPerson

ROBOT_CONTACT_CHECK_NAME = "no_robot_contact_with_person"

_LOG = logging.getLogger(__name__)


class RobotContactCheck:
    """Fails the run when the robot touches the key-walked person.

    The check runs after the robot step. The person checks the robot footprint before its
    own step, so it never walks into the robot. A contact found here thus comes from the
    robot step: the robot drove or turned into the person. That is a failed rehearsal.

    The run goes on after a contact, so the tester sees what the robot does next. The first
    tick of each contact logs an error.
    """

    def __init__(self, person: ManualPerson, clock: SimClock, runner: ScenarioRunner) -> None:
        self._person = person
        self._clock = clock
        self._runner = runner
        self._was_touching_robot = False

    def step(self, _dt_s: float) -> None:
        state = self._person.state()
        if state is None or not self._person.is_touching_robot():
            self._was_touching_robot = False
            return
        if self._was_touching_robot:
            return

        self._was_touching_robot = True
        tick_count = self._clock.tick_count()
        _LOG.error(
            "rehearsal failed: the robot touches person %s at tick %d",
            state.person_id,
            tick_count,
        )
        self._runner.report_failure(
            ROBOT_CONTACT_CHECK_NAME,
            f"the robot touched person {state.person_id} at tick {tick_count}",
            self._clock.now_us(),
        )
