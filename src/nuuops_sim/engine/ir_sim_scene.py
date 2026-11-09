from dataclasses import dataclass

from irsim.env import EnvBase
from irsim.world import ObjectBase
from matplotlib.lines import Line2D


@dataclass(frozen=True, slots=True)
class IRSimScene:
    irsim_environment: EnvBase
    robot: ObjectBase
    # Only in the window. Headless there is nothing to draw on.
    planned_path_line: Line2D | None = None
