import numpy as np
from sensing_helpers import make_laser

from nuuops_sim.model import LaserScan, RobotBodySpec
from nuuops_sim.service import CorridorObstacleFinder

LASER = make_laser()
SPEC = RobotBodySpec(
    696.0, 500.0, 500.0, 210.0, 140.0, 250.0, 270.0, 300.0, 150.0, 1300.0, (LASER,)
)
SIDE_CLEARANCE_MM = 50.0
HIT_AHEAD_MM = 1000.0
# Outside half the width (250), inside half the width plus the side clearance (300).
HIT_ASIDE_MM = 275.0


def _scan_with_one_hit() -> LaserScan:
    hit_x_mm = HIT_AHEAD_MM - LASER.mount_x_mm
    angle_deg = np.degrees(np.arctan2(HIT_ASIDE_MM, hit_x_mm))
    range_mm = np.hypot(hit_x_mm, HIT_ASIDE_MM)
    return LaserScan(LASER.name, 0, np.array([angle_deg]), np.array([range_mm]))


def test_hit_beside_the_footprint_is_clear_without_side_clearance() -> None:
    finder = CorridorObstacleFinder(SPEC)

    assert finder.nearest_mm(_scan_with_one_hit(), LASER, 0.0) is None


def test_side_clearance_widens_the_strip() -> None:
    finder = CorridorObstacleFinder(SPEC, side_clearance_mm=SIDE_CLEARANCE_MM)

    gap_mm = finder.nearest_mm(_scan_with_one_hit(), LASER, 0.0)

    assert gap_mm is not None
    assert abs(gap_mm - (HIT_AHEAD_MM - SPEC.footprint_length_mm / 2)) < 1e-6
