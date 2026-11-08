"""gotoPoint <x_mm> <y_mm> <heading_deg> (ArclBridge.java:259-269)."""

from dataclasses import dataclass

from nuuops_sim.model.pose import Pose


@dataclass(frozen=True, slots=True)
class GotoPointCommand:
    command_text: str
    target: Pose
