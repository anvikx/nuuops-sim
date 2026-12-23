import numpy as np
from numpy.typing import NDArray

from nuuops_sim.model import LaserSpec

HALF_TURN_DEG = 180.0
FULL_TURN_DEG = 360.0


def _wrap_deg_array(angles_deg: NDArray[np.float64]) -> NDArray[np.float64]:
    return (angles_deg + HALF_TURN_DEG) % FULL_TURN_DEG - HALF_TURN_DEG


def is_ignored(angles_deg: NDArray[np.float64], laser: LaserSpec) -> NDArray[np.bool_]:
    """True for each beam inside a LaserIgnore sector of the laser, both sector ends included.

    The angles are scan angles in the robot frame, which include the mount heading. The
    sectors are in the laser frame.
    """
    laser_frame_deg = _wrap_deg_array(angles_deg - laser.mount_heading_deg)
    is_beam_ignored = np.zeros(angles_deg.shape, dtype=np.bool_)
    for start_deg, end_deg in laser.ignored_sectors_deg:
        is_inside = (laser_frame_deg >= min(start_deg, end_deg)) & (
            laser_frame_deg <= max(start_deg, end_deg)
        )
        is_beam_ignored |= is_inside
    return is_beam_ignored
