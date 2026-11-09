import numpy as np
from irsim.env import EnvBase
from irsim.world import ObjectBase, ObstacleMap
from numpy.typing import NDArray

from nuuops_sim.engine.ir_sim_scene import IRSimScene
from nuuops_sim.engine.ir_sim_units import MM_PER_M, deg_to_rad, mm_to_m
from nuuops_sim.model import MAP_POINT_CELL_MM, LaserSpec, Pose, RobotBodySpec, WorldModel

STEP_TIME_S = 0.1
POINT_CELL_SIZE_M = mm_to_m(MAP_POINT_CELL_MM)
QUIET_LOG_LEVEL = "CRITICAL"
UNOBSTRUCTED_COLLISION_MODE = "unobstructed"
LIDAR_SENSOR_NAME = "lidar2d"
DIFF_DRIVE = {"name": "diff"}
STATIC_KINEMATICS = {"name": "static"}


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
    """Builds a headless IR-SIM environment from our value objects."""

    def build(self, world: WorldModel, body: RobotBodySpec, start: Pose) -> IRSimScene:
        irsim_environment = EnvBase(
            world_name=None,
            display=False,
            headless=True,
            log_level=QUIET_LOG_LEVEL,
        )
        self._set_world_rules(irsim_environment)
        irsim_environment.add_objects(self._map_objects(irsim_environment, world))
        robot = self._robot(irsim_environment, body, start)
        irsim_environment.add_object(robot)
        return IRSimScene(irsim_environment=irsim_environment, robot=robot)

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
        return [*walls, self._point_cloud(world.points_mm)]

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
        )
