from nuuops_sim.log.run_log_writer import RunLogWriter
from nuuops_sim.port import SimEnginePort
from nuuops_sim.runtime import SimClock
from nuuops_sim.service import ManualPerson

MANUAL_PERSON_RECORD_TYPE = "manual_person"


class ManualPersonRecorder:
    """Writes the ground truth of the key-walked person to the run log, once for each tick.

    The record is for the evaluation of a rehearsal. It never goes to a client: the
    perception must find the person from the laser scan.

    The recorder runs after the robot step, so the contact flag of a record includes a
    robot that drove into the standing person in that tick.
    """

    def __init__(
        self, person: ManualPerson, engine: SimEnginePort, clock: SimClock, run_log: RunLogWriter
    ) -> None:
        self._person = person
        self._engine = engine
        self._clock = clock
        self._run_log = run_log

    def step(self, _dt_s: float) -> None:
        state = self._person.state()
        if state is None:
            return

        robot_pose = self._engine.true_pose()
        self._run_log.write(
            MANUAL_PERSON_RECORD_TYPE,
            self._clock.now_us(),
            {
                "tick_count": self._clock.tick_count(),
                "person_id": state.person_id,
                "x_mm": state.x_mm,
                "y_mm": state.y_mm,
                "heading_deg": state.heading_deg,
                "leg_centres_mm": [list(centre_mm) for centre_mm in state.leg_centres_mm],
                "move_x_sign": state.move_request.x_sign,
                "move_y_sign": state.move_request.y_sign,
                "robot_x_mm": robot_pose.x_mm,
                "robot_y_mm": robot_pose.y_mm,
                "robot_heading_deg": robot_pose.heading_deg,
                "is_touching_robot": self._person.is_touching_robot(),
            },
        )
