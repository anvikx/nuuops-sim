import math

import numpy as np
import pytest
from sensing_helpers import (
    IGNORED_SECTORS_DEG,
    OPEN_POSES,
    TICK_S,
    make_engine,
    make_laser,
    make_noiseless_sensor,
    person_ahead,
    robomo_world,
)

from nuuops_sim.model import LaserSpec, Pose
from nuuops_sim.service import LocalizationScoreModel, StaticMapRayCaster

POSE = OPEN_POSES[0]
TIME_CONSTANT_S = 1.0
CLEAN_MIN_SCORE = 0.95
CROWDED_MAX_SCORE = 0.9
CROWDED_MIN_DROP = 0.1
MASKED_MIN_SCORE = 0.99
# The -135:-120 sector of this pose is clear for 4.5 m, so a person there cannot match a wall.
SECTOR_POSE = OPEN_POSES[1]
# Laser at 267 mm ahead of SECTOR_POSE, which faces -y.
SECTOR_LASER_ORIGIN = Pose(SECTOR_POSE.x_mm, SECTOR_POSE.y_mm - 267.0, SECTOR_POSE.heading_deg)
PERSON_IN_SECTOR_MM = 1000.0


@pytest.fixture(scope="module")
def caster() -> StaticMapRayCaster:
    return StaticMapRayCaster(robomo_world())


def scan_with(obstacles, laser: LaserSpec, pose=POSE):
    engine = make_engine(robomo_world(), pose, laser)
    engine.set_obstacle_poses(obstacles)
    engine.step(TICK_S)
    sensor = make_noiseless_sensor(laser, engine)
    sensor.scan_now(100000)
    return sensor.latest_scan()


@pytest.fixture(scope="module")
def clean_scan():
    return scan_with([], make_laser())


@pytest.fixture(scope="module")
def crowded_scan():
    people = [
        person_ahead(POSE, 1500.0, 0.0, 300.0),
        person_ahead(POSE, 1000.0, 60.0, 300.0),
    ]
    return scan_with(people, make_laser())


def scored(caster, scan, laser=None, pose=POSE, **model_args):
    model = LocalizationScoreModel(caster, **model_args)
    model.update(scan, laser or make_laser(), pose, 0.0)
    return model


@pytest.mark.parametrize("pose", OPEN_POSES)
def test_an_empty_room_scores_near_one(caster, pose):
    laser = make_laser()
    scan = scan_with([], laser, pose)

    score = scored(caster, scan, laser, pose).estimate(pose).score

    assert score >= CLEAN_MIN_SCORE


def test_people_near_the_robot_lower_the_score(caster, clean_scan, crowded_scan):
    clean = scored(caster, clean_scan).estimate(POSE).score
    crowded = scored(caster, crowded_scan).estimate(POSE).score

    assert crowded <= CROWDED_MAX_SCORE
    assert crowded < clean - CROWDED_MIN_DROP


def test_uncertainty_grows_as_the_score_drops(caster, clean_scan, crowded_scan):
    clean = scored(caster, clean_scan).estimate(POSE)
    crowded = scored(caster, crowded_scan).estimate(POSE)

    assert crowded.position_uncertainty_mm > clean.position_uncertainty_mm
    assert crowded.heading_uncertainty_deg > clean.heading_uncertainty_deg


def test_a_person_in_an_ignored_sector_does_not_count(caster):
    plain = make_laser()
    masked = make_laser(ignored_sectors_deg=IGNORED_SECTORS_DEG)
    # -127 degrees in the laser frame: the 50 mm person spans -130:-124, inside the -135:-120 band.
    person = person_ahead(SECTOR_LASER_ORIGIN, PERSON_IN_SECTOR_MM, -127.0, 50.0)
    scan = scan_with([person], plain, SECTOR_POSE)

    unmasked_score = scored(caster, scan, plain, SECTOR_POSE).estimate(SECTOR_POSE).score
    masked_score = scored(caster, scan, masked, SECTOR_POSE).estimate(SECTOR_POSE).score

    assert unmasked_score < masked_score
    assert masked_score >= MASKED_MIN_SCORE


def test_sector_ends_may_come_in_either_order(caster):
    reversed_sectors = tuple((end, start) for start, end in IGNORED_SECTORS_DEG)
    laser = make_laser(ignored_sectors_deg=reversed_sectors)
    person = person_ahead(SECTOR_LASER_ORIGIN, PERSON_IN_SECTOR_MM, -127.0, 50.0)
    scan = scan_with([person], make_laser(), SECTOR_POSE)

    score = scored(caster, scan, laser, SECTOR_POSE).estimate(SECTOR_POSE).score
    assert score >= MASKED_MIN_SCORE


def test_a_scan_with_no_valid_beam_scores_zero(caster, clean_scan):
    laser = make_laser()
    blind_scan = type(clean_scan)(
        clean_scan.laser_name,
        clean_scan.stamp_us,
        clean_scan.angles_deg,
        np.full_like(clean_scan.ranges_mm, laser.max_range_mm),
    )

    assert scored(caster, blind_scan, laser).estimate(POSE).score == 0.0


def test_score_moves_toward_the_raw_value_with_the_time_constant(caster, clean_scan, crowded_scan):
    model = scored(caster, clean_scan, time_constant_s=TIME_CONSTANT_S)
    clean = model.estimate(POSE).score
    crowded = scored(caster, crowded_scan).estimate(POSE).score

    model.update(crowded_scan, make_laser(), POSE, TICK_S)

    weight = 1.0 - math.exp(-TICK_S / TIME_CONSTANT_S)
    expected = clean + weight * (crowded - clean)
    assert model.estimate(POSE).score == pytest.approx(expected)


def test_one_time_constant_covers_sixty_three_percent_of_the_step(caster, clean_scan, crowded_scan):
    model = scored(caster, clean_scan, time_constant_s=TIME_CONSTANT_S)
    clean = model.estimate(POSE).score
    crowded = scored(caster, crowded_scan).estimate(POSE).score

    for _ in range(round(TIME_CONSTANT_S / TICK_S)):
        model.update(crowded_scan, make_laser(), POSE, TICK_S)

    covered = (clean - model.estimate(POSE).score) / (clean - crowded)
    assert covered == pytest.approx(1.0 - math.exp(-1.0), abs=1e-6)


def test_a_forced_score_holds_then_returns_to_the_computed_one(caster, clean_scan):
    forced = scored(caster, clean_scan)
    reference = scored(caster, clean_scan)
    forced.force_score(0.2, 0.3)

    reported = []
    for _ in range(5):
        forced.update(clean_scan, make_laser(), POSE, TICK_S)
        reference.update(clean_scan, make_laser(), POSE, TICK_S)
        reported.append(forced.estimate(POSE).score)

    assert reported[:2] == [0.2, 0.2]
    assert reported[2:] == [reference.estimate(POSE).score] * 3


def test_release_lands_on_the_score_computed_during_the_hold(caster, clean_scan, crowded_scan):
    model = scored(caster, clean_scan, time_constant_s=TIME_CONSTANT_S)
    model.force_score(0.9, 5.0)

    for _ in range(50):
        model.update(crowded_scan, make_laser(), POSE, TICK_S)
    model.update(crowded_scan, make_laser(), POSE, TICK_S)

    crowded = scored(caster, crowded_scan).estimate(POSE).score
    assert model.estimate(POSE).score == pytest.approx(crowded, abs=0.01)


def test_the_score_is_unknown_before_the_first_scan(caster):
    with pytest.raises(RuntimeError, match="no scan"):
        LocalizationScoreModel(caster).estimate(POSE)


@pytest.mark.parametrize(("score", "hold_s"), [(-0.1, 1.0), (1.1, 1.0), (0.5, 0.0)])
def test_a_bad_forced_score_raises(caster, score, hold_s):
    with pytest.raises(ValueError, match="must be"):
        LocalizationScoreModel(caster).force_score(score, hold_s)
