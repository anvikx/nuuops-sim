from typing import Literal

from pydantic import BaseModel, Field

from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG


class BlindLaserFault(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    type: Literal["blind_laser"]
    laser_name: str = Field(min_length=1)
    hold_s: float = Field(gt=0)
