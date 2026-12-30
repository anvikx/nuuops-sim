import math
from collections.abc import Callable

import numpy as np
from irsim.env import EnvBase
from irsim.world import ObjectBase, ObstacleMap
from matplotlib import pyplot
from matplotlib.lines import Line2D
from numpy.typing import NDArray

from nuuops_sim.engine.ir_sim_scene import IRSimScene
from nuuops_sim.engine.ir_sim_units import MM_PER_M, deg_to_rad, mm_to_m
from nuuops_sim.engine.keyboard_drive_input import KeyboardDriveInput
from nuuops_sim.engine.keyboard_person_input import KeyboardPersonInput
from nuuops_sim.engine.map_overlay import MapOverlay
from nuuops_sim.engine.placement_buttons import PlacementButtons
from nuuops_sim.engine.render_mode import RenderMode
from nuuops_sim.model import MAP_POINT_CELL_MM, LaserSpec, Pose, RobotBodySpec, WorldModel
from nuuops_sim.port import MapRayCastPort

STEP_TIME_S = 0.1
POINT_CELL_SIZE_M = mm_to_m(MAP_POINT_CELL_MM)
QUIET_LOG_LEVEL = "CRITICAL"
UNOBSTRUCTED_COLLISION_MODE = "unobstructed"
LIDAR_SENSOR_NAME = "lidar2d"
DIFF_DRIVE = {"name": "diff"}
# Canvas handler ids that IR-SIM 2.12 KeyboardControl stores. Re-check on every ir-sim upgrade.
IRSIM_KEYBOARD_HANDLER_IDS = (
    "_mpl_press_cid",
    "_mpl_release_cid",
    "_mpl_enter_cid",
    "_mpl_leave_cid",
    "_mpl_close_cid",
)
STATIC_KINEMATICS = {"name": "static"}
DEFAULT_TRAIL_S = 300.0
# IR-SIM reads the trail width in metres, its 1 m default hides the map under the trail.
TRAIL_WIDTH_M = 0.06
TRAIL_COLOR = "tab:gray"
PLANNED_PATH_LABEL = "Planned path"
PLANNED_PATH_COLOR = "tab:orange"
PLANNED_PATH_STYLE = "--"
# Over the map and the trail, under the robot.
PLANNED_PATH_ZORDER = 1


def _lidar_options(laser: LaserSpec) -> dict[str, object]:
    return {
        "name": LIDAR_SENSOR_NAME,
        "range_min": 0.0,
        "range_max": mm_to_m(laser.max_range_mm),
        "angle_range": deg_to_rad(laser.fov_deg),
        "number": laser.beam_count,
        "noise": False,
        "offset": [
            mm_to_m(laser.mount_x_mm),
            mm_to_m(laser.mount_y_mm),
            deg_to_rad(laser.mount_heading_deg),
        ],
    }


class IRSimSceneBuilder:
    """Builds an IR-SIM environment from our value objects, headless or in a window.

    The keyboard and the placement buttons, when given, listen to the window. Headless they
    hear nothing.

    IR-SIM tests every beam against the whole map in each step, which takes most of the tick
    time. With a map_ray_caster_type, IR-SIM scans only people and objects, and the scene
    carries a caster for the map. Without one, IR-SIM scans everything.
    """

    def __init__(
        self,
        render_mode: RenderMode = RenderMode.HEADLESS,
        keyboard: KeyboardDriveInput | KeyboardPersonInput | None = None,
        trail_s: float = DEFAULT_TRAIL_S,
        placement_buttons: PlacementButtons | None = None,
        map_ray_caster_type: Callable[[WorldModel], MapRayCastPort] | None = None,
    ) -> None:
        if not 0 < trail_s < math.inf:
            msg = f"trail_s must be positive and finite, got {trail_s}"
            raise ValueError(msg)
        self._render_mode = render_mode
        self._keyboard = keyboard
        self._placement_buttons = placement_buttons
        self._map_ray_caster_type = map_ray_caster_type
        # IR-SIM keeps one trail state per step. The engine also drops older states, see
        # IRSimEngine.step.
        self._trail_state_count = max(1, round(trail_s / STEP_TIME_S))

    def build(self, world: WorldModel, body: RobotBodySpec, start: Pose) -> IRSimScene:
        is_headless = self._render_mode is RenderMode.HEADLESS
        irsim_environment = EnvBase(
            world_name=None,
            display=not is_headless,
            headless=is_headless,
            log_level=QUIET_LOG_LEVEL,
        )
        self._set_world_rules(irsim_environment)
        irsim_environment.add_objects(self._map_objects(irsim_environment, world))
        robot = self._robot(irsim_environment, body, start)
        irsim_environment.add_object(robot)
        map_ray_caster = self._map_ray_caster_type(world) if self._map_ray_caster_type else None
        if is_headless:
            return IRSimScene(
                irsim_environment, robot, self._trail_state_count, map_ray_caster=map_ray_caster
            )
        return IRSimScene(
            irsim_environment=irsim_environment,
            robot=robot,
            trail_state_count=self._trail_state_count,
            planned_path_line=self._prepare_window(irsim_environment, world),
            window=pyplot.gcf(),
            map_ray_caster=map_ray_caster,
        )

    def _prepare_window(self, irsim_environment: EnvBase, world: WorldModel) -> Line2D:
        # IR-SIM keys pause, reset or quit its world behind the sim, so the robot would freeze
        # or jump while the sim clock runs on. Our own keyboard drives through navigation.
        self._detach_irsim_keys(irsim_environment)
        if self._keyboard is not None:
            self._keyboard.attach(pyplot.gcf())

        # IR-SIM frames its default 10 x 10 m world. Frame the map instead.
        axes = pyplot.gca()
        MapOverlay().draw(axes, world)
        if self._placement_buttons is not None:
            self._placement_buttons.attach(pyplot.gcf(), axes)
        axes.set_xlim(mm_to_m(world.min_corner_mm[0]), mm_to_m(world.max_corner_mm[0]))
        axes.set_ylim(mm_to_m(world.min_corner_mm[1]), mm_to_m(world.max_corner_mm[1]))

        (planned_path_line,) = axes.plot(
            [],
            [],
            PLANNED_PATH_STYLE,
            color=PLANNED_PATH_COLOR,
            label=PLANNED_PATH_LABEL,
            zorder=PLANNED_PATH_ZORDER,
        )
        return planned_path_line

    def _detach_irsim_keys(self, irsim_environment: EnvBase) -> None:
        # close() only stops the pynput listener. Matplotlib holds the handlers weakly, so
        # without the disconnect they stay live for as long as anything keeps the
        # controller alive.
        irsim_keyboard = irsim_environment.keyboard
        if irsim_keyboard is None:
            return

        canvas = pyplot.gcf().canvas
        for handler_id_name in IRSIM_KEYBOARD_HANDLER_IDS:
            handler_id = getattr(irsim_keyboard, handler_id_name, None)
            if handler_id is not None:
                canvas.mpl_disconnect(handler_id)
        irsim_keyboard.close()
        irsim_environment.keyboard = None

    def _set_world_rules(self, irsim_environment: EnvBase) -> None:
        # ir-sim 2.12 has no public setter for these two values when a world is built in
        # code. The fixed step is already the 0.1 s default, set again so a changed default
        # cannot go unnoticed. "stop" mode freezes a robot forever after one contact, and
        # a contact must not end a run, so the robot passes through and the scenario layer
        # decides what a contact means.
        # Re-check this method on every ir-sim upgrade.
        irsim_environment._world_param.step_time = STEP_TIME_S  # noqa: SLF001
        irsim_environment._world_param.collision_mode = UNOBSTRUCTED_COLLISION_MODE  # noqa: SLF001

    def _map_objects(self, irsim_environment: EnvBase, world: WorldModel) -> list[ObjectBase]:
        walls = [self._wall(irsim_environment, segment_mm) for segment_mm in world.line_segments_mm]
        map_objects = [*walls, self._point_cloud(world.points_mm)]
        if self._map_ray_caster_type is not None:
            # The IR-SIM lidar skips unobstructed objects. The flag also takes them out of the
            # IR-SIM contact check, which has no effect in "unobstructed" collision mode.
            for map_object in map_objects:
                map_object.unobstructed = True
        return map_objects

    def _wall(self, irsim_environment: EnvBase, segment_mm: NDArray[np.float64]) -> ObjectBase:
        start_x_m, start_y_m, end_x_m, end_y_m = (mm_to_m(value) for value in segment_mm)
        return irsim_environment.create_obstacle(
            kinematics=STATIC_KINEMATICS,
            shape={
                "name": "linestring",
                "vertices": [[start_x_m, start_y_m], [end_x_m, end_y_m]],
            },
        )

    def _point_cloud(self, points_mm: NDArray[np.float64]) -> ObjectBase:
        points_m = (points_mm / MM_PER_M).T
        cell_size_m = np.array([[POINT_CELL_SIZE_M], [POINT_CELL_SIZE_M]])
        return ObstacleMap(shape={"name": "map", "points": points_m, "reso": cell_size_m})

    def _robot(self, irsim_environment: EnvBase, body: RobotBodySpec, start: Pose) -> ObjectBase:
        max_angular_rad_s = deg_to_rad(body.max_angular_velocity_deg_s)
        return irsim_environment.create_robot(
            kinematics=DIFF_DRIVE,
            # Rectangle, not circle: the LD-90 body is 696 x 500 mm, a circle would
            # wrongly merge the two sides of a narrow door.
            shape={
                "name": "rectangle",
                "length": mm_to_m(body.footprint_length_mm),
                "width": mm_to_m(body.footprint_width_mm),
            },
            state=[mm_to_m(start.x_mm), mm_to_m(start.y_mm), deg_to_rad(start.heading_deg)],
            vel_max=[mm_to_m(body.max_linear_velocity_mm_s), max_angular_rad_s],
            vel_min=[-mm_to_m(body.max_reverse_velocity_mm_s), -max_angular_rad_s],
            # IR-SIM reads acce as a velocity change per second (m/s2, rad/s2), verified
            # by tests/unit/engine/test_ir_sim_engine_motion.py.
            acce=[
                mm_to_m(body.linear_acceleration_mm_s2),
                deg_to_rad(body.angular_acceleration_deg_s2),
            ],
            sensors=[_lidar_options(laser) for laser in body.lasers],
            plot={
                "show_trajectory": True,
                "keep_traj_length": self._trail_state_count,
                "traj_width": TRAIL_WIDTH_M,
                "traj_color": TRAIL_COLOR,
            },
        )
