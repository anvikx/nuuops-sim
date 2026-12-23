import numpy as np
from sensing_helpers import IGNORED_SECTORS_DEG, make_laser

from nuuops_sim.model import LaserSpec
from nuuops_sim.service.ignored_sectors import is_ignored

# The map LaserIgnore of Laser_2: all but the 126 degrees ahead.
FLOOR_LASER_SECTORS_DEG = ((-63.0, -180.0), (180.0, 63.0))
MOUNT_HEADING_DEG = 90.0


def test_laser_1_drops_the_two_bands_on_both_sides() -> None:
    laser = make_laser(ignored_sectors_deg=IGNORED_SECTORS_DEG)
    angles_deg = np.array([-135.0, -127.0, -120.0, -119.0, 0.0, 119.0, 120.0, 127.0, 135.0])

    mask = is_ignored(angles_deg, laser)

    assert mask.tolist() == [True, True, True, False, False, False, True, True, True]


def test_laser_2_keeps_only_the_front_sector() -> None:
    laser = make_laser(name="Laser_2", ignored_sectors_deg=FLOOR_LASER_SECTORS_DEG)
    angles_deg = np.array([-179.0, -64.0, -63.0, -62.0, 0.0, 62.0, 63.0, 64.0, 180.0])

    mask = is_ignored(angles_deg, laser)

    assert mask.tolist() == [True, True, True, False, False, False, True, True, True]


def test_sectors_are_in_the_laser_frame_not_the_robot_frame() -> None:
    # Scan angles include the mount heading. A laser that looks left must still ignore
    # its own rear bands, which are at 90 + 120 degrees in the robot frame.
    laser = LaserSpec(
        name="Laser_1",
        mount_x_mm=0.0,
        mount_y_mm=0.0,
        mount_heading_deg=MOUNT_HEADING_DEG,
        fov_deg=270.0,
        beam_count=3,
        max_range_mm=1000.0,
        scan_rate_hz=10.0,
        ignored_sectors_deg=IGNORED_SECTORS_DEG,
    )
    angles_deg = np.array([120.0, MOUNT_HEADING_DEG + 127.0, MOUNT_HEADING_DEG - 127.0])

    mask = is_ignored(angles_deg, laser)

    assert mask.tolist() == [False, True, True]


def test_a_laser_with_no_sector_ignores_nothing() -> None:
    mask = is_ignored(np.array([-135.0, 0.0, 135.0]), make_laser())

    assert not mask.any()
