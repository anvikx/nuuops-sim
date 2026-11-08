from pydantic import BaseModel

from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG
from nuuops_sim.model.pose import Pose


class PoseSpec(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    x_mm: float
    y_mm: float
    heading_deg: float

    def to_pose(self) -> Pose:
        return Pose(x_mm=self.x_mm, y_mm=self.y_mm, heading_deg=self.heading_deg)
