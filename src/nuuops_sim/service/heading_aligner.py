import math

from nuuops_sim.model import Twist, wrap_deg
from nuuops_sim.service.navigation_rules import NavigationRules
from nuuops_sim.service.path_follower import HEADING_GAIN_PER_S


class HeadingAligner:
    """Turns on the spot toward a heading, slow enough to stop on it."""

    def __init__(self, rules: NavigationRules) -> None:
        self._max_turn_deg_s = rules.max_turn_deg_s
        self._turn_deceleration_deg_s2 = rules.turn_deceleration_deg_s2

    def error_deg(self, current_heading_deg: float, target_heading_deg: float) -> float:
        return wrap_deg(target_heading_deg - current_heading_deg)

    def twist_for(self, error_deg: float) -> Twist:
        gap_deg = abs(error_deg)
        # sqrt(a * gap) is the speed whose braking distance is half the gap. The margin
        # absorbs the one tick the body needs before it follows a lower command.
        braking_deg_s = math.sqrt(self._turn_deceleration_deg_s2 * gap_deg)
        turn_deg_s = min(self._max_turn_deg_s, braking_deg_s, HEADING_GAIN_PER_S * gap_deg)
        return Twist(0.0, math.copysign(turn_deg_s, error_deg))
