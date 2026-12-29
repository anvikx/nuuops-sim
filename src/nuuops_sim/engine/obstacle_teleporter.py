import math
from collections.abc import Sequence
from typing import assert_never

from irsim.env import EnvBase
from irsim.world import ObjectBase

from nuuops_sim.engine.ir_sim_units import deg_to_rad, mm_to_m
from nuuops_sim.model import CircleShape, ObstaclePose, ObstacleShape, OutlineShape, RectangleShape


class ObstacleTeleporter:
    """Keeps one IR-SIM obstacle per id and moves it to the pose given each tick."""

    def __init__(self, irsim_environment: EnvBase) -> None:
        self._irsim_environment = irsim_environment
        self._obstacle_by_id: dict[str, ObjectBase] = {}
        self._shape_by_id: dict[str, ObstacleShape] = {}

    def apply(self, obstacles: Sequence[ObstaclePose]) -> None:
        present_ids = {obstacle.obstacle_id for obstacle in obstacles}
        for gone_id in set(self._obstacle_by_id) - present_ids:
            self._remove(gone_id)
        for obstacle in obstacles:
            self._place(obstacle)

    def _place(self, obstacle: ObstaclePose) -> None:
        obstacle_id = obstacle.obstacle_id
        if self._shape_by_id.get(obstacle_id) != obstacle.shape:
            # IR-SIM cannot change a shape, so a changed shape means a new object.
            self._remove(obstacle_id)
            self._create(obstacle)
        irsim_obstacle = self._obstacle_by_id[obstacle_id]
        irsim_obstacle.set_state(_state_m_rad(obstacle))
        # IR-SIM marks an object without kinematics as static, and its render redraws no
        # static object. So the window kept each obstacle at its first pose. Redraw it here,
        # as add_object does for a new object. render(mode="all") is public but redraws
        # every wall each tick. Re-check on every ir-sim upgrade.
        if not self._irsim_environment.headless:
            irsim_obstacle._step_plot()  # noqa: SLF001

    def _create(self, obstacle: ObstaclePose) -> None:
        irsim_obstacle = self._irsim_environment.create_obstacle(
            shape=_irsim_shape(obstacle.shape), state=_state_m_rad(obstacle)
        )
        self._irsim_environment.add_object(irsim_obstacle)
        self._obstacle_by_id[obstacle.obstacle_id] = irsim_obstacle
        self._shape_by_id[obstacle.obstacle_id] = obstacle.shape

    def _remove(self, obstacle_id: str) -> None:
        irsim_obstacle = self._obstacle_by_id.pop(obstacle_id, None)
        self._shape_by_id.pop(obstacle_id, None)
        if irsim_obstacle is not None:
            self._irsim_environment.delete_object(irsim_obstacle.id)


def _state_m_rad(obstacle: ObstaclePose) -> list[float]:
    return [mm_to_m(obstacle.x_mm), mm_to_m(obstacle.y_mm), deg_to_rad(obstacle.heading_deg)]


def _irsim_shape(shape: ObstacleShape) -> dict[str, str | float | list[list[float]]]:
    match shape:
        case CircleShape(radius_mm=radius_mm):
            return {"name": "circle", "radius": mm_to_m(radius_mm)}
        case OutlineShape(radii_mm=radii_mm):
            return {"name": "polygon", "vertices": _vertices_m(radii_mm)}
        case RectangleShape(length_mm=length_mm, width_mm=width_mm):
            # IR-SIM lays the length along the heading, the same as RectangleShape.
            return {"name": "rectangle", "length": mm_to_m(length_mm), "width": mm_to_m(width_mm)}
        case _:
            assert_never(shape)


def _vertices_m(radii_mm: tuple[float, ...]) -> list[list[float]]:
    """Corner points in the obstacle frame. IR-SIM turns them about the pose point."""
    direction_step_rad = 2.0 * math.pi / len(radii_mm)
    return [
        [
            mm_to_m(radius_mm) * math.cos(index * direction_step_rad),
            mm_to_m(radius_mm) * math.sin(index * direction_step_rad),
        ]
        for index, radius_mm in enumerate(radii_mm)
    ]
