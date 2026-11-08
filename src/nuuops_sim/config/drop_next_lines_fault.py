from typing import Literal

from pydantic import BaseModel, Field

from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG


class DropNextLinesFault(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    type: Literal["drop_next_lines"]
    count: int = Field(gt=0)
