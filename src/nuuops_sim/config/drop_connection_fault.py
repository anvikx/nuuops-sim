from typing import Literal

from pydantic import BaseModel

from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG


class DropConnectionFault(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    type: Literal["drop_connection"]
