import numpy as np

from nuuops_sim.model import LaserSpec, RobotBodySpec, WorldModel

STEP_TIME_S = 0.1
EAST_WALL_X_MM = 4000.0
SOUTH_WALL_Y_MM = -3000.0
NORTH_WALL_Y_MM = 3000.0
WEST_WALL_X_MM = -1000.0
MAX_LINEAR_VELOCITY_MM_S = 500.0
MAX_REVERSE_VELOCITY_MM_S = 210.0
MAX_ANGULAR_VELOCITY_DEG_S = 140.0
LINEAR_ACCELERATION_MM_S2 = 250.0
ANGULAR_ACCELERATION_DEG_S2 = 270.0
LINEAR_DECELERATION_MM_S2 = 300.0
ANGULAR_DECELERATION_DEG_S2 = 150.0
EMERGENCY_DECELERATION_MM_S2 = 1300.0

FRONT_LASER = LaserSpec(
    name="front",
    mount_x_mm=267.0,
    mount_y_mm=0.0,
    mount_heading_deg=0.0,
    fov_deg=180.0,
    beam_count=181,
    max_range_mm=20000.0,
    scan_rate_hz=10.0,
)
FRONT_LASER_CENTRE_BEAM_INDEX = FRONT_LASER.beam_count // 2


def make_body(lasers: tuple[LaserSpec, ...] = (FRONT_LASER,)) -> RobotBodySpec:
    return RobotBodySpec(
        footprint_length_mm=696.0,
        footprint_width_mm=500.0,
        max_linear_velocity_mm_s=MAX_LINEAR_VELOCITY_MM_S,
        max_reverse_velocity_mm_s=MAX_REVERSE_VELOCITY_MM_S,
        max_angular_velocity_deg_s=MAX_ANGULAR_VELOCITY_DEG_S,
        linear_acceleration_mm_s2=LINEAR_ACCELERATION_MM_S2,
        angular_acceleration_deg_s2=ANGULAR_ACCELERATION_DEG_S2,
        linear_deceleration_mm_s2=LINEAR_DECELERATION_MM_S2,
        angular_deceleration_deg_s2=ANGULAR_DECELERATION_DEG_S2,
        emergency_deceleration_mm_s2=EMERGENCY_DECELERATION_MM_S2,
        lasers=lasers,
    )


def make_walled_room() -> WorldModel:
    """Four walls around the origin. One stray point keeps the point table non-empty."""
    east_wall = [EAST_WALL_X_MM, SOUTH_WALL_Y_MM, EAST_WALL_X_MM, NORTH_WALL_Y_MM]
    west_wall = [WEST_WALL_X_MM, SOUTH_WALL_Y_MM, WEST_WALL_X_MM, NORTH_WALL_Y_MM]
    south_wall = [WEST_WALL_X_MM, SOUTH_WALL_Y_MM, EAST_WALL_X_MM, SOUTH_WALL_Y_MM]
    north_wall = [WEST_WALL_X_MM, NORTH_WALL_Y_MM, EAST_WALL_X_MM, NORTH_WALL_Y_MM]
    return WorldModel(
        line_segments_mm=np.array([east_wall, west_wall, south_wall, north_wall]),
        points_mm=np.array([[0.0, 2900.0]]),
        goals=(),
        docks=(),
        forbidden_areas=(),
        routes=(),
        min_corner_mm=(WEST_WALL_X_MM - 1000.0, SOUTH_WALL_Y_MM - 1000.0),
        max_corner_mm=(EAST_WALL_X_MM + 1000.0, NORTH_WALL_Y_MM + 1000.0),
    )
