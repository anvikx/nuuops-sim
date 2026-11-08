from pydantic import BaseModel

from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG


class PointSpec(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    x_mm: float
    y_mm: float
