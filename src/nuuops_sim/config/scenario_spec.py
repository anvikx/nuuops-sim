from collections import Counter
from typing import Self

from pydantic import BaseModel, Field, model_validator

from nuuops_sim.config.arcl_lines_in_order_check import ArclLinesInOrderCheck
from nuuops_sim.config.person_spec import PersonSpec
from nuuops_sim.config.pose_spec import PoseSpec
from nuuops_sim.config.scheduled_command import ScheduledCommand
from nuuops_sim.config.scheduled_fault import ScheduledFault
from nuuops_sim.config.scheduled_obstacle import ScheduledObstacle
from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG
from nuuops_sim.model.pose import Pose


class ScenarioSpec(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    name: str = Field(min_length=1)
    seed: int
    map_name: str = Field(min_length=1)
    robot_profile_name: str = Field(min_length=1)
    start_pose: PoseSpec
    people: tuple[PersonSpec, ...] = ()
    obstacles: tuple[ScheduledObstacle, ...] = ()
    faults: tuple[ScheduledFault, ...] = ()
    commands: tuple[ScheduledCommand, ...] = ()
    # One check type for now. Widen to a discriminated union when a second exists.
    checks: tuple[ArclLinesInOrderCheck, ...] = ()

    @model_validator(mode="after")
    def _check_unique_ids(self) -> Self:
        # People and obstacles share one id space, the id that a removal names.
        ids = [person.id for person in self.people]
        ids.extend(obstacle.body.id for obstacle in self.obstacles)
        repeated = sorted(obstacle_id for obstacle_id, count in Counter(ids).items() if count > 1)
        if repeated:
            msg = f"people and obstacles need unique ids, repeated: {', '.join(repeated)}"
            raise ValueError(msg)
        return self

    def to_pose(self) -> Pose:
        return self.start_pose.to_pose()
