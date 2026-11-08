from collections.abc import Sequence

from irsim.env import EnvBase
from irsim.world import ObjectBase

from nuuops_sim.engine.ir_sim_units import mm_to_m
from nuuops_sim.model import ObstaclePose

NO_HEADING_RAD = 0.0


class ObstacleTeleporter:
    """Keeps one circle obstacle per id and moves it to the pose given each tick."""

    def __init__(self, irsim_environment: EnvBase) -> None:
        self._irsim_environment = irsim_environment
        self._obstacle_by_id: dict[str, ObjectBase] = {}
        self._radius_mm_by_id: dict[str, float] = {}

    def apply(self, obstacles: Sequence[ObstaclePose]) -> None:
        present_ids = {obstacle.obstacle_id for obstacle in obstacles}
        for gone_id in set(self._obstacle_by_id) - present_ids:
            self._remove(gone_id)
        for obstacle in obstacles:
            self._place(obstacle)

    def _place(self, obstacle: ObstaclePose) -> None:
        obstacle_id = obstacle.obstacle_id
        if self._radius_mm_by_id.get(obstacle_id) != obstacle.radius_mm:
            # IR-SIM cannot resize a shape, so a changed radius means a new object.
            self._remove(obstacle_id)
            self._create(obstacle)
        self._obstacle_by_id[obstacle_id].set_state(
            [mm_to_m(obstacle.x_mm), mm_to_m(obstacle.y_mm), NO_HEADING_RAD]
        )

    def _create(self, obstacle: ObstaclePose) -> None:
        circle = self._irsim_environment.create_obstacle(
            shape={"name": "circle", "radius": mm_to_m(obstacle.radius_mm)},
            state=[mm_to_m(obstacle.x_mm), mm_to_m(obstacle.y_mm), NO_HEADING_RAD],
        )
        self._irsim_environment.add_object(circle)
        self._obstacle_by_id[obstacle.obstacle_id] = circle
        self._radius_mm_by_id[obstacle.obstacle_id] = obstacle.radius_mm

    def _remove(self, obstacle_id: str) -> None:
        circle = self._obstacle_by_id.pop(obstacle_id, None)
        self._radius_mm_by_id.pop(obstacle_id, None)
        if circle is not None:
            self._irsim_environment.delete_object(circle.id)
