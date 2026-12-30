import math
from collections.abc import Callable, Sequence

import numpy as np
from numpy.typing import NDArray

from nuuops_sim.engine.ir_sim_scene import IRSimScene
from nuuops_sim.engine.ir_sim_scene_builder import (
    STEP_TIME_S,
    IRSimSceneBuilder,
)
from nuuops_sim.engine.ir_sim_units import MM_PER_M, deg_to_rad, m_to_mm, mm_to_m, rad_to_deg
from nuuops_sim.engine.obstacle_teleporter import ObstacleTeleporter
from nuuops_sim.model import (
    EngineCapabilities,
    LaserSpec,
    ObstaclePose,
    Pose,
    RobotBodySpec,
    Twist,
    WorldModel,
)
from nuuops_sim.port import SimEnginePort

ENGINE_NAME = "irsim"
# Largest count the tests exercise. IR-SIM has no hard limit, the LD-90 has two.
MAX_LASER_COUNT = 2
STEP_TIME_TOLERANCE_S = 1e-9
RENDER_PAUSE_S = 0.001


class IRSimEngine(SimEnginePort):
    """IR-SIM adapter. One environment per process: IR-SIM rebinds global config on reset.

    Per tick: set_obstacle_poses, set_body_velocity, step, then true_pose and cast_rays.
    Scans are computed inside step, so they show the world as it was after that step.
    The scene decides who scans the map: IR-SIM, or the map ray caster of the scene.
    """

    def __init__(self, scene_builder: IRSimSceneBuilder | None = None) -> None:
        self._scene_builder = scene_builder or IRSimSceneBuilder()
        self._scene: IRSimScene | None = None
        self._body: RobotBodySpec | None = None
        self._teleporter: ObstacleTeleporter | None = None
        self._commanded_linear_m_s = 0.0
        self._commanded_angular_rad_s = 0.0

    def capabilities(self) -> EngineCapabilities:
        return EngineCapabilities(
            engine_name=ENGINE_NAME,
            max_laser_count=MAX_LASER_COUNT,
            supports_moving_obstacles=True,
        )

    def reset(self, world: WorldModel, body: RobotBodySpec, start: Pose) -> None:
        self.capabilities().check_supports(body)
        self._scene = self._scene_builder.build(world, body, start)
        self._body = body
        self._teleporter = ObstacleTeleporter(self._scene.irsim_environment)
        self._commanded_linear_m_s = 0.0
        self._commanded_angular_rad_s = 0.0

    def set_body_velocity(self, twist: Twist) -> None:
        self._commanded_linear_m_s = mm_to_m(twist.linear_mm_s)
        self._commanded_angular_rad_s = deg_to_rad(twist.angular_deg_s)

    def set_obstacle_poses(self, obstacles: Sequence[ObstaclePose]) -> None:
        self._require_teleporter().apply(obstacles)

    def step(self, dt_s: float) -> None:
        if not math.isclose(dt_s, STEP_TIME_S, abs_tol=STEP_TIME_TOLERANCE_S):
            msg = f"engine step time is {STEP_TIME_S} s, got {dt_s} s"
            raise ValueError(msg)
        scene = self._require_scene()
        scene.irsim_environment.step(
            [self._commanded_linear_m_s, self._commanded_angular_rad_s],
            action_id=scene.robot.id,
        )
        self._add_map_to_scans(scene)
        # IR-SIM keeps every past state for the trail and never drops one.
        del scene.robot.trajectory[: -scene.trail_state_count]

    def draw_frame(self) -> None:
        """Draws the window as of the last step. Headless it does nothing."""
        # The pause blocks the event loop, so it stays short.
        self._require_scene().irsim_environment.render(RENDER_PAUSE_S)

    def show_planned_path(self, waypoints_mm: Sequence[tuple[float, float]]) -> None:
        """Draws the path in the window from the next render. Headless it does nothing."""
        path_line = self._require_scene().planned_path_line
        if path_line is None:
            return
        path_line.set_data(
            [mm_to_m(x_mm) for x_mm, _ in waypoints_mm],
            [mm_to_m(y_mm) for _, y_mm in waypoints_mm],
        )

    def on_window_closed(self, listener: Callable[[], None]) -> None:
        """Calls listener when the sim window closes. Headless there is no window."""
        window = self._require_scene().window
        if window is None:
            return
        window.canvas.mpl_connect("close_event", lambda _event: listener())

    def true_pose(self) -> Pose:
        state = self._require_scene().robot.state
        return Pose(
            x_mm=m_to_mm(float(state[0, 0])),
            y_mm=m_to_mm(float(state[1, 0])),
            heading_deg=rad_to_deg(float(state[2, 0])),
        )

    def true_velocity(self) -> Twist:
        velocity = self._require_scene().robot.velocity
        return Twist(
            linear_mm_s=m_to_mm(float(velocity[0, 0])),
            angular_deg_s=rad_to_deg(float(velocity[1, 0])),
        )

    def cast_rays(self, laser: LaserSpec) -> NDArray[np.float64]:
        sensor = self._require_scene().robot.sensors[self._laser_index(laser)]
        ranges_m = np.asarray(sensor.get_scan()["ranges"], dtype=np.float64)
        return ranges_m * MM_PER_M

    def _add_map_to_scans(self, scene: IRSimScene) -> None:
        """Shortens each beam that meets the map before the object IR-SIM found."""
        if scene.map_ray_caster is None:
            return

        for sensor in scene.robot.sensors:
            origin_x_m, origin_y_m, heading_rad = sensor.lidar_origin[:, 0]
            map_ranges_mm = scene.map_ray_caster.cast(
                m_to_mm(float(origin_x_m)),
                m_to_mm(float(origin_y_m)),
                np.rad2deg(sensor.angle_list + heading_rad),
                m_to_mm(sensor.range_max),
            )
            # In place, because the window draws the beams from range_data.
            np.minimum(sensor.range_data, map_ranges_mm / MM_PER_M, out=sensor.range_data)

    def _laser_index(self, laser: LaserSpec) -> int:
        if self._body is None:
            raise self._not_reset()
        names = [candidate.name for candidate in self._body.lasers]
        if laser.name not in names:
            msg = f"laser {laser.name!r} is not on the robot, known lasers: {names}"
            raise KeyError(msg)
        return names.index(laser.name)

    def _require_scene(self) -> IRSimScene:
        if self._scene is None:
            raise self._not_reset()
        return self._scene

    def _require_teleporter(self) -> ObstacleTeleporter:
        if self._teleporter is None:
            raise self._not_reset()
        return self._teleporter

    def _not_reset(self) -> RuntimeError:
        return RuntimeError("engine has no world, call reset first")
