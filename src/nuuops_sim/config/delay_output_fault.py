from typing import Literal

from pydantic import BaseModel, Field

from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG


class DelayOutputFault(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    type: Literal["delay_output"]
    delay_ms: int = Field(gt=0)
    duration_s: float = Field(gt=0)
