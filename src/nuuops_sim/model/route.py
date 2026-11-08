from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class Route:
    name: str
    goal_names: tuple[str, ...]
