from dataclasses import dataclass

from irsim.env import EnvBase
from irsim.world import ObjectBase


@dataclass(frozen=True, slots=True)
class IRSimScene:
    irsim_environment: EnvBase
    robot: ObjectBase
