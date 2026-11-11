from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class PersonPlan:
    """A person who walks to the goal, or wanders when the plan has no goal.

    A wanderer picks each next point itself, so it cannot be in a group: the group force
    would only pull members toward each other while each walks to its own point.
    """

    person_id: str
    start_x_mm: float
    start_y_mm: float
    goal_x_mm: float | None = None
    goal_y_mm: float | None = None
    group_id: str | None = None

    def __post_init__(self) -> None:
        if (self.goal_x_mm is None) != (self.goal_y_mm is None):
            msg = "goal_x_mm and goal_y_mm must both be set or both be left out"
            raise ValueError(msg)
        if self.goal_mm is None and self.group_id is not None:
            msg = f"a person without a goal wanders alone, remove group {self.group_id!r}"
            raise ValueError(msg)

    @property
    def goal_mm(self) -> tuple[float, float] | None:
        if self.goal_x_mm is None or self.goal_y_mm is None:
            return None
        return self.goal_x_mm, self.goal_y_mm
