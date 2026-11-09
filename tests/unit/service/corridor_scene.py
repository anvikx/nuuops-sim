import numpy as np

from nuuops_sim.model import Goal, LaserScan, LaserSpec, Pose, Route, WorldModel

CORRIDOR_HALF_WIDTH_MM = 1500.0
CORRIDOR_START_X_MM = -1000.0
CORRIDOR_END_X_MM = 12000.0
START = Pose(1000.0, 0.0, 0.0)
GOAL_NEAR = Goal("Near", Pose(4000.0, 0.0, 0.0))
GOAL_TURNED = Goal("Turned", Pose(7000.0, 0.0, 90.0))
GOAL_FAR = Goal("Far", Pose(10000.0, 0.0, 0.0))
ROUTE_ALL = Route("All", ("Near", "Turned", "Far"))
STAMP_US = 0


def corridor_segments_mm() -> np.ndarray:
    """Two long walls and two end walls: a closed box of 13 m by 3 m."""
    half = CORRIDOR_HALF_WIDTH_MM
    return np.array(
        [
            [CORRIDOR_START_X_MM, -half, CORRIDOR_END_X_MM, -half],
            [CORRIDOR_START_X_MM, half, CORRIDOR_END_X_MM, half],
            [CORRIDOR_START_X_MM, -half, CORRIDOR_START_X_MM, half],
            [CORRIDOR_END_X_MM, -half, CORRIDOR_END_X_MM, half],
        ]
    )


def corridor_world() -> WorldModel:
    return WorldModel(
        line_segments_mm=corridor_segments_mm(),
        points_mm=np.empty((0, 2)),
        goals=(GOAL_NEAR, GOAL_TURNED, GOAL_FAR),
        docks=(),
        forbidden_areas=(),
        routes=(ROUTE_ALL,),
        min_corner_mm=(CORRIDOR_START_X_MM, -CORRIDOR_HALF_WIDTH_MM),
        max_corner_mm=(CORRIDOR_END_X_MM, CORRIDOR_HALF_WIDTH_MM),
    )


def phantom_wall_mm(x_mm: float) -> np.ndarray:
    """A wall across the whole corridor that the static map does not hold."""
    half = CORRIDOR_HALF_WIDTH_MM
    return np.array([[x_mm, -half, x_mm, half]])


def scan_segments(pose: Pose, laser: LaserSpec, segments_mm: np.ndarray) -> LaserScan:
    """Perfect scan of fixed wall segments. Same beam layout as LaserSensor."""
    half_fov_deg = laser.fov_deg / 2.0
    angles_deg = (
        np.linspace(-half_fov_deg, half_fov_deg, laser.beam_count) + laser.mount_heading_deg
    )
    heading_rad = np.radians(pose.heading_deg)
    origin_x = (
        pose.x_mm + laser.mount_x_mm * np.cos(heading_rad) - laser.mount_y_mm * np.sin(heading_rad)
    )
    origin_y = (
        pose.y_mm + laser.mount_x_mm * np.sin(heading_rad) + laser.mount_y_mm * np.cos(heading_rad)
    )
    beam_rad = np.radians(angles_deg) + heading_rad
    dir_x = np.cos(beam_rad)[:, None]
    dir_y = np.sin(beam_rad)[:, None]
    start_x, start_y = segments_mm[:, 0][None, :], segments_mm[:, 1][None, :]
    edge_x = (segments_mm[:, 2] - segments_mm[:, 0])[None, :]
    edge_y = (segments_mm[:, 3] - segments_mm[:, 1])[None, :]
    offset_x, offset_y = start_x - origin_x, start_y - origin_y
    denominator = dir_x * edge_y - dir_y * edge_x
    with np.errstate(divide="ignore", invalid="ignore"):
        along_beam = (offset_x * edge_y - offset_y * edge_x) / denominator
        along_edge = (offset_x * dir_y - offset_y * dir_x) / denominator
    is_hit = (denominator != 0) & (along_beam > 0) & (along_edge >= 0) & (along_edge <= 1)
    distances = np.where(is_hit, along_beam, np.inf).min(axis=1)
    ranges_mm = np.minimum(distances, laser.max_range_mm)
    return LaserScan(laser.name, STAMP_US, angles_deg, ranges_mm)
