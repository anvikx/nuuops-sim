from nuuops_sim.model import Pose, Twist, wrap_deg
from nuuops_sim.service.heading_aligner import HeadingAligner


class TurnRun:
    """A doTask turn on the spot. It counts the angle turned, so a 450 degree turn ends at 450.

    The robot ends 1 to 2 degrees short of the target, so the turn stops inside the heading
    tolerance. Like the goto heading alignment, it checks no obstacle.
    """

    def __init__(
        self,
        aligner: HeadingAligner,
        tolerance_deg: float,
        label: str,
        turn_deg: float,
        start_heading_deg: float,
    ) -> None:
        self._aligner = aligner
        self._tolerance_deg = tolerance_deg
        self.label = label
        self._remaining_deg = turn_deg
        self._last_heading_deg = start_heading_deg

    @property
    def has_failed(self) -> bool:
        return False

    def twist(self, pose: Pose, _dt_s: float) -> Twist:
        if self.is_done(pose):
            return Twist(0.0, 0.0)
        return self._aligner.twist_for(self._remaining_deg)

    def is_done(self, pose: Pose) -> bool:
        self._track(pose)
        return abs(self._remaining_deg) <= self._tolerance_deg

    def _track(self, pose: Pose) -> None:
        # One tick turns far less than 180 degrees, so the wrapped change is the real change.
        self._remaining_deg -= wrap_deg(pose.heading_deg - self._last_heading_deg)
        self._last_heading_deg = pose.heading_deg
