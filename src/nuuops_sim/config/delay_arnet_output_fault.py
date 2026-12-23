from typing import Literal

from pydantic import BaseModel, Field

from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG

# The longest gap between two scan packets in the LD-90 capture of 2026-12-22 is 967 ms.
# Ten times that is enough for a test, and it bounds how long a packet can wait.
MAX_ARNET_DELAY_MS = 10_000


class DelayArnetOutputFault(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    type: Literal["delay_arnet_output"]
    delay_ms: int = Field(gt=0, le=MAX_ARNET_DELAY_MS)
    duration_s: float = Field(gt=0)
