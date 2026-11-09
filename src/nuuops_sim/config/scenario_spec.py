from pydantic import BaseModel, Field

from nuuops_sim.config.arcl_lines_in_order_check import ArclLinesInOrderCheck
from nuuops_sim.config.person_spec import PersonSpec
from nuuops_sim.config.pose_spec import PoseSpec
from nuuops_sim.config.scheduled_command import ScheduledCommand
from nuuops_sim.config.scheduled_fault import ScheduledFault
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
    faults: tuple[ScheduledFault, ...] = ()
    commands: tuple[ScheduledCommand, ...] = ()
    # ponytail: one check type for now, widen to a discriminated union when a second exists.
    checks: tuple[ArclLinesInOrderCheck, ...] = ()

    def to_pose(self) -> Pose:
        return self.start_pose.to_pose()
