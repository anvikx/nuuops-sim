from typing import Literal

from pydantic import BaseModel, Field

from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG


class BlockGoalFault(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    type: Literal["block_goal"]
    goal_name: str = Field(min_length=1)
