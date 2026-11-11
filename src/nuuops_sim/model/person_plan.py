from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class PersonPlan:
    person_id: str
    start_x_mm: float
    start_y_mm: float
    goal_x_mm: float
    goal_y_mm: float
    group_id: str | None = None
