from dataclasses import dataclass

from irsim.env import EnvBase
from irsim.world import ObjectBase
from matplotlib.figure import Figure
from matplotlib.lines import Line2D

from nuuops_sim.port import MapRayCastPort


@dataclass(frozen=True, slots=True)
class IRSimScene:
    irsim_environment: EnvBase
    robot: ObjectBase
    trail_state_count: int
    # Both only in the window. Headless there is nothing to draw on.
    planned_path_line: Line2D | None = None
    window: Figure | None = None
    # When set, IR-SIM scans skip the map and the engine adds these ranges to each scan.
    map_ray_caster: MapRayCastPort | None = None
