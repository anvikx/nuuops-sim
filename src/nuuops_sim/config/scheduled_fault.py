from pydantic import BaseModel, Field

from nuuops_sim.config.fault_body import FaultBody
from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG


class ScheduledFault(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    at_s: float = Field(ge=0)
    body: FaultBody
