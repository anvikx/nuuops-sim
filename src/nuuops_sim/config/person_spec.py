from pydantic import BaseModel, Field

from nuuops_sim.config.point_spec import PointSpec
from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG


class PersonSpec(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    id: str = Field(min_length=1)
    start: PointSpec
    goal: PointSpec
    group: str | None = None
