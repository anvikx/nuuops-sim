from typing import Self

from pydantic import BaseModel, Field, model_validator

from nuuops_sim.config.point_spec import PointSpec
from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG
from nuuops_sim.model.person_plan import PersonPlan


class PersonSpec(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    id: str = Field(min_length=1)
    start: PointSpec
    # None: the person wanders to random points it can see.
    goal: PointSpec | None = None
    group: str | None = None

    @model_validator(mode="after")
    def _check_plan(self) -> Self:
        # PersonPlan holds the rules, such as no group for a wanderer. Build it here so that
        # a bad body fails validation, not the tick that adds the person.
        self.to_plan()
        return self

    def to_plan(self) -> PersonPlan:
        return PersonPlan(
            person_id=self.id,
            start_x_mm=self.start.x_mm,
            start_y_mm=self.start.y_mm,
            goal_x_mm=None if self.goal is None else self.goal.x_mm,
            goal_y_mm=None if self.goal is None else self.goal.y_mm,
            group_id=self.group,
        )
