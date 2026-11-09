import numpy as np
import pytest
from corridor_scene import scan_segments
from engine_sensor_port import EngineSensorPort
from kinematic_sim_engine import KinematicSimEngine
from sensing_helpers import make_laser

from nuuops_sim.model import Pose
from nuuops_sim.service import LaserHitMapper

LASER = make_laser()
WALL_X_MM = 5000.0
WALL = np.array([[WALL_X_MM, -2000.0, WALL_X_MM, 2000.0]])


def mapper_at(pose: Pose) -> LaserHitMapper:
    engine = KinematicSimEngine(pose)
    sensors = EngineSensorPort(
        engine, lambda _name, true_pose: scan_segments(true_pose, LASER, WALL)
    )
    return LaserHitMapper(sensors, (LASER,))


@pytest.mark.parametrize("heading_deg", [0.0, 90.0, 150.0, -90.0, 33.0])
def test_hits_land_on_the_wall_for_any_heading(heading_deg: float) -> None:
    # A wall hit at the wrong frame would be off by the mount offset or the heading.
    pose = Pose(3000.0, 0.0, heading_deg)

    hits = mapper_at(pose).world_hits_mm(pose)

    assert len(hits) > 0
    on_wall = hits[np.isclose(hits[:, 0], WALL_X_MM, atol=1.0)]
    assert len(on_wall) > 0
    assert np.all(np.abs(on_wall[:, 1]) <= 2000.0 + 1.0)


def test_only_beams_that_hit_something_count() -> None:
    pose = Pose(3000.0, 0.0, 0.0)
    far_wall_mapper = mapper_at(pose)

    hits = far_wall_mapper.world_hits_mm(pose)

    # Facing the wall, beams to the sides and rear reach nothing within the max range.
    assert len(hits) < LASER.beam_count
    assert np.all(hits[:, 0] >= WALL_X_MM - 1.0)


def test_no_scan_yet_gives_no_hits() -> None:
    class NoScanSensors(EngineSensorPort):
        def latest_scan(self, _laser_name):
            msg = "no scan yet"
            raise RuntimeError(msg)

    sensors = NoScanSensors(KinematicSimEngine(Pose(0.0, 0.0, 0.0)), lambda *_: None)

    hits = LaserHitMapper(sensors, (LASER,)).world_hits_mm(Pose(0.0, 0.0, 0.0))

    assert hits.shape == (0, 2)
