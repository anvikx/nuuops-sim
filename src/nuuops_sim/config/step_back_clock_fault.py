from typing import Literal

from pydantic import BaseModel, Field

from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG


class StepBackClockFault(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    type: Literal["step_back_clock"]
    step_ms: int = Field(gt=0)
