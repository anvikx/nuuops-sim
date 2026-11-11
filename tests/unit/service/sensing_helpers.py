from pathlib import Path

import numpy as np

from nuuops_sim.engine import IRSimEngine
from nuuops_sim.importer import AriaMapImporter
from nuuops_sim.model import CircleShape, LaserSpec, ObstaclePose, Pose, RobotBodySpec, WorldModel
from nuuops_sim.runtime.seed_source import SeedSource
from nuuops_sim.service import LaserNoiseModel, LaserSensor

ROBOMO_MAP = Path(__file__).parents[3] / "maps" / "robomo.map"
TICK_S = 0.1
BEAM_COUNT = 541
# The real laser figures are unknown (profile says unknown), these only fit the real map.
MAX_RANGE_MM = 20000.0
# Same 15 degree bands as the map LaserIgnore of Laser_1 (maps/robomo.map:698).
IGNORED_SECTORS_DEG = ((-135.0, -120.0), (120.0, 135.0))
OPEN_POSES = (
    Pose(0.0, 0.0, 0.0),
    Pose(4217.0, -1068.0, -90.0),
    Pose(5892.0, -2549.0, 88.0),
    Pose(10000.0, 2000.0, 45.0),
)


def make_laser(name="Laser_1", ignored_sectors_deg=()):
    return LaserSpec(
        name=name,
        mount_x_mm=267.0,
        mount_y_mm=0.0,
        mount_heading_deg=0.0,
        fov_deg=270.0,
        beam_count=BEAM_COUNT,
        max_range_mm=MAX_RANGE_MM,
        scan_rate_hz=10.0,
        ignored_sectors_deg=ignored_sectors_deg,
    )


def robomo_world() -> WorldModel:
    return AriaMapImporter().load(ROBOMO_MAP)


def make_engine(world: WorldModel, pose: Pose, *lasers: LaserSpec) -> IRSimEngine:
    body = RobotBodySpec(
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
    engine = IRSimEngine()
    engine.reset(world, body, pose)
    engine.step(TICK_S)
    return engine


def make_noiseless_sensor(spec: LaserSpec, engine) -> LaserSensor:
    noise = LaserNoiseModel(0.0, 0.0, SeedSource(1).random_for("laser"))
    return LaserSensor(spec, engine, noise)


def ranges_equal(first, second) -> bool:
    return bool(np.array_equal(first, second))


def tiny_world() -> WorldModel:
    """One wall at x = 3000 and one map point at (2000, 1000)."""
    return WorldModel(
        line_segments_mm=np.array([[3000.0, -5000.0, 3000.0, 5000.0]]),
        points_mm=np.array([[2000.0, 1000.0]]),
        goals=(),
        docks=(),
        forbidden_areas=(),
        routes=(),
        min_corner_mm=(-1000.0, -6000.0),
        max_corner_mm=(6000.0, 6000.0),
    )


def person_ahead(pose: Pose, distance_mm: float, angle_deg: float, radius_mm: float):
    angle_rad = np.deg2rad(pose.heading_deg + angle_deg)
    return ObstaclePose(
        "person",
        pose.x_mm + distance_mm * float(np.cos(angle_rad)),
        pose.y_mm + distance_mm * float(np.sin(angle_rad)),
        0.0,
        CircleShape(radius_mm),
    )
