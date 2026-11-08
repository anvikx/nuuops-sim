from dataclasses import dataclass

from nuuops_sim.model.pose import Pose

MIN_SCORE = 0.0
MAX_SCORE = 1.0


@dataclass(frozen=True, slots=True)
class LocalizationEstimate:
    pose: Pose
    score: float
    position_uncertainty_mm: float
    heading_uncertainty_deg: float

    def __post_init__(self) -> None:
        if not MIN_SCORE <= self.score <= MAX_SCORE:
            msg = f"score must be in [0, 1], got {self.score}"
            raise ValueError(msg)
        if self.position_uncertainty_mm < 0:
            msg = f"position_uncertainty_mm must be >= 0, got {self.position_uncertainty_mm}"
            raise ValueError(msg)
        if self.heading_uncertainty_deg < 0:
            msg = f"heading_uncertainty_deg must be >= 0, got {self.heading_uncertainty_deg}"
            raise ValueError(msg)
