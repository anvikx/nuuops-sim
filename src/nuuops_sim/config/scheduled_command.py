from pydantic import BaseModel, Field

from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG


class ScheduledCommand(BaseModel):
    """An ARCL line the scenario sends itself, for self tests that run without NuuOps."""

    model_config = STRICT_MODEL_CONFIG

    at_s: float = Field(ge=0)
    line: str = Field(min_length=1)
