from typing import Literal

from pydantic import BaseModel, Field

from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG


class ForceLocalizationScoreFault(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    type: Literal["force_localization_score"]
    score: float = Field(ge=0, le=1)
    hold_s: float = Field(gt=0)
