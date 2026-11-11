from pydantic import BaseModel, Field

from nuuops_sim.config.point_spec import PointSpec
from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG
from nuuops_sim.model.person_plan import PersonPlan


class PersonSpec(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    id: str = Field(min_length=1)
    start: PointSpec
    goal: PointSpec
    group: str | None = None

    def to_plan(self) -> PersonPlan:
        return PersonPlan(
            person_id=self.id,
            start_x_mm=self.start.x_mm,
            start_y_mm=self.start.y_mm,
            goal_x_mm=self.goal.x_mm,
            goal_y_mm=self.goal.y_mm,
            group_id=self.group,
        )
