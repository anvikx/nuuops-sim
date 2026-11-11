from typing import Self

from pydantic import BaseModel, Field, model_validator

from nuuops_sim.config.obstacle_body import ObstacleBody
from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG


class ScheduledObstacle(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    at_s: float = Field(ge=0)
    body: ObstacleBody
    # When the obstacle leaves. None keeps it to the end of the run.
    until_s: float | None = None

    @model_validator(mode="after")
    def _check_until_after_at(self) -> Self:
        if self.until_s is not None and self.until_s <= self.at_s:
            msg = f"until_s must be after at_s, got at_s {self.at_s} and until_s {self.until_s}"
            raise ValueError(msg)
        return self
