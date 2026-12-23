import numpy as np
import pytest
from sensing_helpers import (
    OPEN_POSES,
    TICK_S,
    make_engine,
    make_laser,
    make_noiseless_sensor,
    person_ahead,
    robomo_world,
)

from nuuops_sim.model import LaserSpec
from nuuops_sim.service import LocalizationScoreModel, RobotSensors, StaticMapRayCaster

POSE = OPEN_POSES[0]
FIRST_LASER = "Laser_1"
SECOND_LASER = "Laser_2"
CLEAN_MIN_SCORE = 0.95
PERSON_MIN_DROP = 0.05


def make_sensors(obstacles=(), time_constant_s=1.0):
    world = robomo_world()
    first = make_laser(FIRST_LASER)
    second = LaserSpec(SECOND_LASER, 0.0, 0.0, 0.0, 126.0, 253, 10000.0, 10.0)
    engine = make_engine(world, POSE, first, second)
    engine.set_obstacle_poses(list(obstacles))
    lasers = {spec.name: make_noiseless_sensor(spec, engine) for spec in (first, second)}
    score_model = LocalizationScoreModel(StaticMapRayCaster(world), time_constant_s=time_constant_s)
    return RobotSensors(lasers, score_model, engine), engine


def tick(sensors, engine, stamp_us):
    engine.step(TICK_S)
    sensors.step(TICK_S, stamp_us)


def test_prime_gives_a_scan_of_every_laser_before_the_first_step():
    sensors, _ = make_sensors()

    with pytest.raises(RuntimeError, match="no scan yet"):
        sensors.latest_scan(FIRST_LASER)
    sensors.prime(0)

    assert sensors.latest_scan(FIRST_LASER).stamp_us == 0
    assert sensors.latest_scan(SECOND_LASER).stamp_us == 0


def test_prime_also_scores_so_localization_is_known_at_tick_one():
    sensors, _ = make_sensors()

    sensors.prime(0)

    assert sensors.localization().score >= CLEAN_MIN_SCORE


def test_localization_pose_is_the_engine_true_pose():
    sensors, engine = make_sensors()
    sensors.prime(0)

    assert sensors.localization().pose == engine.true_pose()


def test_step_refreshes_the_scans_with_the_new_stamp():
    sensors, engine = make_sensors()
    sensors.prime(0)

    tick(sensors, engine, 100000)

    assert sensors.latest_scan(FIRST_LASER).stamp_us == 100000
    assert sensors.latest_scan(SECOND_LASER).stamp_us == 100000


def test_an_unknown_laser_raises_key_error():
    sensors, _ = make_sensors()
    sensors.prime(0)

    with pytest.raises(KeyError, match="Laser_9"):
        sensors.latest_scan("Laser_9")
    with pytest.raises(KeyError, match="Laser_9"):
        sensors.blind_laser("Laser_9", 1.0)
    with pytest.raises(KeyError, match="Laser_9"):
        sensors.freeze_laser("Laser_9", 1.0)


def test_detections_are_empty_until_a_camera_exists():
    sensors, _ = make_sensors()

    assert tuple(sensors.detections()) == ()


def test_a_person_in_the_scene_lowers_the_reported_score():
    sensors, engine = make_sensors([person_ahead(POSE, 1500.0, 0.0, 300.0)], time_constant_s=0.1)
    sensors.prime(0)
    clean_floor = sensors.localization().score

    for step in range(1, 30):
        tick(sensors, engine, step * 100000)

    assert sensors.localization().score < clean_floor - PERSON_MIN_DROP


def test_forced_score_is_reported_then_released():
    sensors, engine = make_sensors()
    sensors.prime(0)
    sensors.force_localization_score(0.1, 0.3)

    reported = []
    for step in range(1, 5):
        tick(sensors, engine, step * 100000)
        reported.append(sensors.localization().score)

    assert reported[:2] == [0.1, 0.1]
    assert reported[3] >= CLEAN_MIN_SCORE


def test_a_blind_first_laser_scan_is_all_max_range_and_drops_the_score():
    sensors, engine = make_sensors(time_constant_s=0.1)
    sensors.prime(0)
    sensors.blind_laser(FIRST_LASER, 5.0)

    for step in range(1, 20):
        tick(sensors, engine, step * 100000)

    scan = sensors.latest_scan(FIRST_LASER)
    assert np.all(scan.ranges_mm == 20000.0)
    assert sensors.localization().score < 0.2


def test_a_blind_second_laser_does_not_change_the_score():
    sensors, engine = make_sensors()
    sensors.prime(0)
    sensors.blind_laser(SECOND_LASER, 5.0)

    for step in range(1, 5):
        tick(sensors, engine, step * 100000)

    assert sensors.localization().score >= CLEAN_MIN_SCORE


def test_a_robot_with_no_laser_is_refused():
    world = robomo_world()
    engine = make_engine(world, POSE, make_laser(FIRST_LASER))

    with pytest.raises(ValueError, match="at least one laser"):
        RobotSensors({}, LocalizationScoreModel(StaticMapRayCaster(world)), engine)


def test_forced_score_is_an_active_fault_for_its_hold():
    sensors, engine = make_sensors()
    sensors.prime(0)
    assert sensors.active_fault_names() == ()
    sensors.force_localization_score(0.2, 0.2)

    assert sensors.active_fault_names() == ("LocalizationForced",)
    tick(sensors, engine, 100000)
    tick(sensors, engine, 200000)

    assert sensors.active_fault_names() == ()


def test_blind_laser_is_named_after_the_laser_until_the_hold_ends():
    sensors, engine = make_sensors()
    sensors.prime(0)
    sensors.blind_laser(SECOND_LASER, 0.2)

    assert sensors.active_fault_names() == ("LaserBlind:Laser_2",)
    tick(sensors, engine, 100000)
    tick(sensors, engine, 200000)

    assert sensors.active_fault_names() == ()
