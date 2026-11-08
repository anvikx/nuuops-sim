from typing import Literal

from pydantic import BaseModel, Field

from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG


class RaiseEstopFault(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    type: Literal["raise_estop"]
    hold_s: float = Field(gt=0)
