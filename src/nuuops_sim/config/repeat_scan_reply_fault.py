from typing import Literal

from pydantic import BaseModel, Field

from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG


class RepeatScanReplyFault(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    type: Literal["repeat_scan_reply"]
    laser_name: str = Field(min_length=1)
    count: int = Field(gt=0)
