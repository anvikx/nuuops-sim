from dataclasses import dataclass

from nuuops_sim.model.person_move_request import PersonMoveRequest


@dataclass(frozen=True, slots=True)
class ManualPersonState:
    """Ground truth of the key-walked person for the run log. It never goes on a sensor wire."""

    person_id: str
    x_mm: float
    y_mm: float
    heading_deg: float
    leg_centres_mm: tuple[tuple[float, float], tuple[float, float]]
    move_request: PersonMoveRequest
