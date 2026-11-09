import numpy as np

from nuuops_sim.model import LaserSpec, RobotBodySpec, WorldModel

WALL_X_MM = 4000.0
CENTRE_LASER = LaserSpec(
    name="centre",
    mount_x_mm=267.0,
    mount_y_mm=0.0,
    mount_heading_deg=0.0,
    fov_deg=180.0,
    beam_count=181,
    max_range_mm=20000.0,
    scan_rate_hz=10.0,
)
SECOND_LASER = LaserSpec(
    name="second",
    mount_x_mm=0.0,
    mount_y_mm=0.0,
    mount_heading_deg=0.0,
    fov_deg=90.0,
    beam_count=91,
    max_range_mm=10000.0,
    scan_rate_hz=10.0,
)
CENTRE_BEAM_INDEX = 90


def make_body(*lasers: LaserSpec) -> RobotBodySpec:
    return RobotBodySpec(
        footprint_length_mm=696.0,
        footprint_width_mm=500.0,
        max_linear_velocity_mm_s=500.0,
        max_reverse_velocity_mm_s=210.0,
        max_angular_velocity_deg_s=140.0,
        linear_acceleration_mm_s2=250.0,
        angular_acceleration_deg_s2=270.0,
        linear_deceleration_mm_s2=300.0,
        angular_deceleration_deg_s2=150.0,
        emergency_deceleration_mm_s2=1300.0,
        lasers=lasers,
    )


def make_world(wall_x_mm: float = WALL_X_MM) -> WorldModel:
    segments_mm = np.array([[wall_x_mm, -5000.0, wall_x_mm, 5000.0]])
    return WorldModel(
        line_segments_mm=segments_mm,
        points_mm=np.array([[0.0, 9000.0]]),
        goals=(),
        docks=(),
        forbidden_areas=(),
        routes=(),
        min_corner_mm=(-1000.0, -6000.0),
        max_corner_mm=(6000.0, 6000.0),
    )
