from dataclasses import dataclass

from nuuops_sim.engine.placement_kind import PlacementKind


@dataclass(frozen=True, slots=True)
class Placement:
    """One obstacle placed with the mouse: its kind and the map points clicked for it."""

    kind: PlacementKind
    points_mm: tuple[tuple[float, float], ...]
