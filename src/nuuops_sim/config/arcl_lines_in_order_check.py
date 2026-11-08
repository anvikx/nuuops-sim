from typing import Literal

from pydantic import BaseModel, Field

from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG


class ArclLinesInOrderCheck(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    type: Literal["arcl_lines_in_order"]
    lines: tuple[str, ...] = Field(min_length=1)
    within_s: float = Field(gt=0)
