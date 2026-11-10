from nuuops_sim.model.twist import Twist
from nuuops_sim.protocol.mqtt_topics import LOCALIZATION_SCORE_TOPIC, POSE_TOPIC, STATUS_TOPIC
from nuuops_sim.protocol.period_timer import PeriodTimer

# Assumed until recorded from the robot broker: a peer measured about 5 Hz status at all times
# and about 7.7 Hz pose only while the robot moves.
_ASSUMED_STATUS_PERIOD_S = 0.2
_ASSUMED_POSE_PERIOD_S = 0.13
_STANDING_STILL = Twist(0.0, 0.0)


class MqttTopicSchedule:
    """Says which telemetry topics are due on virtual time: status always, pose while the robot
    moves, and the localization score once a client asks for it.
    """

    def __init__(self) -> None:
        self._status_timer = PeriodTimer(_ASSUMED_STATUS_PERIOD_S)
        self._pose_timer = PeriodTimer(_ASSUMED_POSE_PERIOD_S)
        self._score_timer: PeriodTimer | None = None
        self._was_moving = False

    def request_score(self, period_s: float) -> None:
        # Assumed: the last request wins.
        self._score_timer = PeriodTimer(period_s)

    def advance(self, dt_s: float, velocity: Twist) -> list[str]:
        """Move every timer on by dt_s and return the topics that are due now."""
        due_topics: list[str] = []
        if self._status_timer.advance(dt_s):
            due_topics.append(STATUS_TOPIC)
        if self._advance_pose(dt_s, velocity):
            due_topics.append(POSE_TOPIC)
        if self._score_timer is not None and self._score_timer.advance(dt_s):
            due_topics.append(LOCALIZATION_SCORE_TOPIC)
        return due_topics

    def _advance_pose(self, dt_s: float, velocity: Twist) -> bool:
        is_moving = velocity != _STANDING_STILL
        was_moving, self._was_moving = self._was_moving, is_moving
        # Assumed: a move also ends with a pose, so NuuOps shows where the robot came to rest.
        if not is_moving:
            return was_moving

        # A move starts with a pose, not one period later.
        if not was_moving:
            self._pose_timer.restart()
            return True
        return self._pose_timer.advance(dt_s)
