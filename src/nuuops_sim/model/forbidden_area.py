from dataclasses import dataclass

MIN_CORNERS = 3


def _on_segment(
    point: tuple[float, float],
    start: tuple[float, float],
    end: tuple[float, float],
) -> bool:
    cross = (end[0] - start[0]) * (point[1] - start[1]) - (end[1] - start[1]) * (
        point[0] - start[0]
    )
    if cross != 0:
        return False
    in_x = min(start[0], end[0]) <= point[0] <= max(start[0], end[0])
    in_y = min(start[1], end[1]) <= point[1] <= max(start[1], end[1])
    return in_x and in_y


def _crosses_ray(
    point: tuple[float, float],
    start: tuple[float, float],
    end: tuple[float, float],
) -> bool:
    if (start[1] > point[1]) == (end[1] > point[1]):
        return False
    edge_x_at_point_y = start[0] + (point[1] - start[1]) * (end[0] - start[0]) / (end[1] - start[1])
    return point[0] < edge_x_at_point_y


@dataclass(frozen=True, slots=True)
class ForbiddenArea:
    name: str
    corners_mm: tuple[tuple[float, float], ...]

    def __post_init__(self) -> None:
        if len(self.corners_mm) < MIN_CORNERS:
            msg = f"forbidden area {self.name!r} needs at least {MIN_CORNERS} corners_mm"
            raise ValueError(msg)

    def contains(self, x_mm: float, y_mm: float) -> bool:
        """Ray casting. A point on the border counts as inside: a keep-out area fails closed."""
        point = (x_mm, y_mm)
        inside = False
        for start, end in zip(
            self.corners_mm, self.corners_mm[1:] + self.corners_mm[:1], strict=True
        ):
            if _on_segment(point, start, end):
                return True
            if _crosses_ray(point, start, end):
                inside = not inside
        return inside
