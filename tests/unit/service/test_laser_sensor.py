from unittest.mock import create_autospec

import numpy as np
import pytest

from nuuops_sim.model import LaserSpec
from nuuops_sim.port import SimEnginePort
from nuuops_sim.runtime.seed_source import SeedSource
from nuuops_sim.service import LaserNoiseModel, LaserSensor

DT_S = 0.1
MAX_RANGE_MM = 10000.0
HIT_RANGE_MM = 4000.0
BEAM_COUNT = 10000


def fake_engine(ranges_mm):
    engine = create_autospec(SimEnginePort, instance=True)
    engine.cast_rays.side_effect = lambda _laser: np.asarray(ranges_mm, dtype=np.float64).copy()
    return engine


def make_spec(beam_count=BEAM_COUNT, scan_rate_hz=10.0, mount_heading_deg=0.0, fov_deg=180.0):
    return LaserSpec(
        "front", 0.0, 0.0, mount_heading_deg, fov_deg, beam_count, MAX_RANGE_MM, scan_rate_hz
    )


def make_sensor(seed=1, ranges_mm=None, noise_mm=50.0, dropout=0.1, **spec_args):
    spec = make_spec(**spec_args)
    if ranges_mm is None:
        ranges_mm = np.full(spec.beam_count, HIT_RANGE_MM)
    noise = LaserNoiseModel(noise_mm, dropout, SeedSource(seed).random_for("laser"))
    return LaserSensor(spec, fake_engine(ranges_mm), noise)


def scan_once(sensor, stamp_us=100000):
    sensor.step(DT_S, stamp_us)
    return sensor.latest_scan()


def test_same_seed_gives_same_scan():
    first = scan_once(make_sensor(seed=7))
    second = scan_once(make_sensor(seed=7))
    assert np.array_equal(first.ranges_mm, second.ranges_mm)


def test_different_seeds_differ():
    first = scan_once(make_sensor(seed=1))
    second = scan_once(make_sensor(seed=2))
    assert not np.array_equal(first.ranges_mm, second.ranges_mm)


def test_dropout_ratio_matches_over_many_beams():
    scan = scan_once(make_sensor(noise_mm=0.0, dropout=0.1))
    dropped_ratio = float(np.mean(scan.ranges_mm == MAX_RANGE_MM))
    assert dropped_ratio == pytest.approx(0.1, abs=0.01)


def test_noise_std_matches_over_many_beams():
    scan = scan_once(make_sensor(noise_mm=50.0, dropout=0.0))
    assert float(np.std(scan.ranges_mm - HIT_RANGE_MM)) == pytest.approx(50.0, rel=0.05)
    assert float(np.mean(scan.ranges_mm - HIT_RANGE_MM)) == pytest.approx(0.0, abs=2.0)


def test_no_hit_beams_stay_at_max_range():
    sensor = make_sensor(ranges_mm=np.full(BEAM_COUNT, MAX_RANGE_MM), noise_mm=500.0, dropout=0.0)
    assert np.all(scan_once(sensor).ranges_mm == MAX_RANGE_MM)


def test_ranges_stay_inside_zero_to_max():
    sensor = make_sensor(ranges_mm=np.full(BEAM_COUNT, 10.0), noise_mm=500.0, dropout=0.0)
    ranges_mm = scan_once(sensor).ranges_mm
    assert ranges_mm.min() == 0.0
    assert ranges_mm.max() <= MAX_RANGE_MM


def test_beam_angles_span_fov_around_mount_heading():
    sensor = make_sensor(beam_count=5, fov_deg=180.0, mount_heading_deg=90.0)
    angles_deg = scan_once(sensor).angles_deg
    assert angles_deg.tolist() == [0.0, 45.0, 90.0, 135.0, 180.0]


def test_five_hz_laser_scans_every_second_tick_with_stamp():
    sensor = make_sensor(beam_count=3, scan_rate_hz=5.0)
    stamps_us = []
    for tick in range(1, 7):
        stamp_us = tick * 100000
        sensor.step(DT_S, stamp_us)
        stamps_us.append(sensor.latest_scan().stamp_us if tick > 1 else None)
    assert stamps_us == [None, 200000, 200000, 400000, 400000, 600000]


def test_faster_than_tick_laser_scans_once_per_tick():
    sensor = make_sensor(beam_count=3, scan_rate_hz=25.0)
    for tick in (1, 2, 3):
        sensor.step(DT_S, tick * 100000)
        assert sensor.latest_scan().stamp_us == tick * 100000


def test_latest_scan_before_first_scan_raises():
    with pytest.raises(RuntimeError, match="no scan yet"):
        make_sensor(beam_count=3).latest_scan()


@pytest.mark.parametrize(("noise_mm", "dropout"), [(-1.0, 0.0), (0.0, -0.1), (0.0, 1.0)])
def test_invalid_noise_parameters_raise(noise_mm, dropout):
    with pytest.raises(ValueError, match="must be"):
        LaserNoiseModel(noise_mm, dropout, SeedSource(1).random_for("laser"))
