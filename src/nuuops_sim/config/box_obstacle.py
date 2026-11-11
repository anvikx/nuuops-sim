from typing import Literal

from pydantic import BaseModel, Field

from nuuops_sim.config.pose_spec import PoseSpec
from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG
from nuuops_sim.model.box_placement import BoxPlacement
from nuuops_sim.model.rectangle_shape import RectangleShape


class BoxObstacle(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    type: Literal["box"]
    id: str = Field(min_length=1)
    # The centre of the box. length_mm lies along heading_deg.
    pose: PoseSpec
    length_mm: float = Field(gt=0)
    width_mm: float = Field(gt=0)

    def to_plan(self) -> BoxPlacement:
        return BoxPlacement(
            self.id, self.pose.to_pose(), RectangleShape(self.length_mm, self.width_mm)
        )
