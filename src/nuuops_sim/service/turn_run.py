import math

from nuuops_sim.model import Pose, Twist, wrap_deg
from nuuops_sim.service.navigation_rules import NavigationRules
from nuuops_sim.service.tick_braking import tick_braking_speed


class TurnRun:
    """A doTask turn on the spot. It counts the angle turned, so a 450 degree turn ends at 450.

    A real robot does not stop on the exact heading. The task driver draws an end error and
    adds it to turn_deg, and the turn brakes to stop on that aim. It is done inside
    settle_band_deg of the aim, which keeps the end inside the heading tolerance. Like the goto
    heading alignment, it checks no obstacle.
    """

    def __init__(
        self,
        rules: NavigationRules,
        label: str,
        turn_deg: float,
        settle_band_deg: float,
        start_heading_deg: float,
    ) -> None:
        self._rules = rules
        self.label = label
        self._remaining_deg = turn_deg
        self._settle_band_deg = settle_band_deg
        self._last_heading_deg = start_heading_deg

    @property
    def has_failed(self) -> bool:
        return False

    def twist(self, pose: Pose, dt_s: float) -> Twist:
        # No stop at the band edge: that ends every short aim at the edge of the tolerance.
        # It brakes onto the aim, and the controller ends the turn once the robot is at rest.
        self._track(pose)
        braking_deg_s = tick_braking_speed(
            abs(self._remaining_deg), self._rules.turn_deceleration_deg_s2, dt_s
        )
        turn_deg_s = min(self._rules.max_turn_deg_s, braking_deg_s)
        return Twist(0.0, math.copysign(turn_deg_s, self._remaining_deg))

    def is_done(self, pose: Pose) -> bool:
        self._track(pose)
        return abs(self._remaining_deg) <= self._settle_band_deg

    def _track(self, pose: Pose) -> None:
        # One tick turns far less than 180 degrees, so the wrapped change is the real change.
        self._remaining_deg -= wrap_deg(pose.heading_deg - self._last_heading_deg)
        self._last_heading_deg = pose.heading_deg
