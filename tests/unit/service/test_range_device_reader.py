import pytest
from scripted_sensor_port import ScriptedSensorPort
from sensing_helpers import IGNORED_SECTORS_DEG, MAX_RANGE_MM

from nuuops_sim.model import LaserSpec, Pose
from nuuops_sim.service import RangeDeviceReader

MOUNT_X_MM = 267.0
MOUNT_Y_MM = 50.0
TICK_S = 0.1
LASER = LaserSpec(
    name="Laser_1",
    mount_x_mm=MOUNT_X_MM,
    mount_y_mm=MOUNT_Y_MM,
    mount_heading_deg=0.0,
    fov_deg=270.0,
    beam_count=5,
    max_range_mm=MAX_RANGE_MM,
    scan_rate_hz=10.0,
    ignored_sectors_deg=IGNORED_SECTORS_DEG,
)
FLOOR_LASER = LaserSpec(
    name="Laser_2",
    mount_x_mm=300.0,
    mount_y_mm=0.0,
    mount_heading_deg=0.0,
    fov_deg=126.0,
    beam_count=3,
    max_range_mm=4000.0,
    scan_rate_hz=10.0,
)


def test_a_hit_ahead_lands_at_pose_plus_mount_plus_range() -> None:
    # Robot at (5000, 2000) facing +y. The laser is 267 mm ahead and 50 mm left of the
    # centre, so a 1000 mm hit straight ahead is at y + 1267 and x - 50 in the map.
    sensors = ScriptedSensorPort(Pose(5000.0, 2000.0, 90.0))
    sensors.set_scan(LASER, 100_000, [0.0], [1000.0])
    reader = RangeDeviceReader(sensors, (LASER,))

    points = reader.current_points("Laser_1")

    assert points.points_mm.tolist() == [[4950, 3267]]
    assert points.stamp_us == 100_000
    assert points.device_name == "Laser_1"


def test_ignored_and_no_return_beams_are_absent_and_beams_go_left_to_right() -> None:
    # The LD-90 sends the scan from the left side of the robot to the right (angle down).
    sensors = ScriptedSensorPort(Pose(0.0, 0.0, 0.0))
    sensors.set_scan(
        LASER,
        100_000,
        [-127.0, -90.0, 0.0, 90.0, 127.0],
        [500.0, 1000.0, MAX_RANGE_MM, 2000.0, 500.0],
    )
    reader = RangeDeviceReader(sensors, (LASER,))

    points = reader.current_points("Laser_1")

    assert points.points_mm.tolist() == [[267, 2050], [267, -950]]


def test_a_blind_laser_gives_a_scan_with_no_point() -> None:
    # A blind laser reads max range on every beam. That is a real empty measurement.
    sensors = ScriptedSensorPort(Pose(0.0, 0.0, 0.0))
    sensors.set_scan(LASER, 100_000, [-90.0, 0.0, 90.0], [MAX_RANGE_MM] * 3)
    reader = RangeDeviceReader(sensors, (LASER,))

    points = reader.current_points("Laser_1")

    assert points.points_mm.shape == (0, 2)
    assert points.stamp_us == 100_000


def test_no_scan_yet_raises_and_does_not_fabricate_an_empty_scan() -> None:
    # An empty scan would look like a blind sensor to the client, not like a missing one.
    reader = RangeDeviceReader(ScriptedSensorPort(Pose(0.0, 0.0, 0.0)), (LASER,))

    with pytest.raises(RuntimeError, match="no scan yet"):
        reader.current_points("Laser_1")


def test_an_unknown_device_raises_key_error() -> None:
    reader = RangeDeviceReader(ScriptedSensorPort(Pose(0.0, 0.0, 0.0)), (LASER,))

    with pytest.raises(KeyError, match="Laser_9"):
        reader.current_points("Laser_9")


def test_device_names_keep_the_profile_order() -> None:
    reader = RangeDeviceReader(ScriptedSensorPort(Pose(0.0, 0.0, 0.0)), (LASER, FLOOR_LASER))

    assert reader.device_names() == ("Laser_1", "Laser_2")


def test_points_stay_at_the_pose_of_the_scan_tick() -> None:
    # A laser slower than the tick keeps its scan over several ticks. The robot moves on,
    # but the points were measured from the old pose and must not move with the robot.
    sensors = ScriptedSensorPort(Pose(0.0, 0.0, 0.0))
    sensors.set_scan(LASER, 100_000, [0.0], [1000.0])
    reader = RangeDeviceReader(sensors, (LASER,))
    reader.step(TICK_S)

    sensors.pose = Pose(500.0, 0.0, 0.0)
    reader.step(TICK_S)

    assert reader.current_points("Laser_1").points_mm.tolist() == [[1267, 50]]


def test_a_new_scan_is_placed_with_the_pose_of_its_tick() -> None:
    sensors = ScriptedSensorPort(Pose(0.0, 0.0, 0.0))
    sensors.set_scan(LASER, 100_000, [0.0], [1000.0])
    reader = RangeDeviceReader(sensors, (LASER,))
    reader.step(TICK_S)

    sensors.pose = Pose(500.0, 0.0, 0.0)
    sensors.set_scan(LASER, 200_000, [0.0], [1000.0])
    reader.step(TICK_S)

    points = reader.current_points("Laser_1")
    assert points.points_mm.tolist() == [[1767, 50]]
    assert points.stamp_us == 200_000


def test_each_laser_uses_its_own_mount_and_scan() -> None:
    sensors = ScriptedSensorPort(Pose(0.0, 0.0, 0.0))
    sensors.set_scan(LASER, 100_000, [0.0], [1000.0])
    sensors.set_scan(FLOOR_LASER, 100_000, [0.0], [1000.0])
    reader = RangeDeviceReader(sensors, (LASER, FLOOR_LASER))

    assert reader.current_points("Laser_2").points_mm.tolist() == [[1300, 0]]
