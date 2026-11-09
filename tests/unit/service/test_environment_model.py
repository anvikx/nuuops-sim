import statistics

import pytest

from nuuops_sim.model.environment_measure import EnvironmentMeasure
from nuuops_sim.model.environment_reading import EnvironmentReading
from nuuops_sim.model.environment_zone import EnvironmentZone
from nuuops_sim.model.pose import Pose
from nuuops_sim.runtime.seed_source import SeedSource
from nuuops_sim.service.environment_model import (
    ASSUMED_NOISE_STD,
    ASSUMED_NORMAL_LEVELS,
    DEFAULT_ZONE_NAME,
    EnvironmentModel,
)

LOUD_LEVELS = EnvironmentReading(1200.0, 24.0, 50.0, 150.0, 70.0)
LOUD_ZONE = EnvironmentZone("hall", 0.0, 0.0, 5000.0, 5000.0, LOUD_LEVELS)
INSIDE = Pose(1000.0, 1000.0, 0.0)
OUTSIDE = Pose(9000.0, 9000.0, 0.0)
SAMPLES = 2000


def build(seed=1, zones=(LOUD_ZONE,)):
    return EnvironmentModel(SeedSource(seed).random_for("environment"), zones)


def test_same_seed_same_values():
    first, second = build(5), build(5)
    assert [first.read(INSIDE) for _ in range(20)] == [second.read(INSIDE) for _ in range(20)]


def test_different_seed_different_values():
    assert build(1).read(INSIDE) != build(2).read(INSIDE)


def test_pose_in_rectangle_picks_named_zone():
    assert build().zone_at(INSIDE).name == "hall"


def test_pose_outside_every_rectangle_gets_default_zone():
    assert build().zone_at(OUTSIDE).name == DEFAULT_ZONE_NAME


def test_noise_mean_and_spread_match_zone_and_std():
    model = build(3)
    co2 = [model.read(INSIDE).co2_ppm for _ in range(SAMPLES)]
    assert statistics.fmean(co2) == pytest.approx(LOUD_LEVELS.co2_ppm, abs=3.0)
    assert statistics.stdev(co2) == pytest.approx(ASSUMED_NOISE_STD.co2_ppm, rel=0.1)


def test_default_zone_uses_normal_levels():
    model = build(3)
    sound = [model.read(OUTSIDE).sound_level_dba for _ in range(SAMPLES)]
    assert statistics.fmean(sound) == pytest.approx(ASSUMED_NORMAL_LEVELS.sound_level_dba, abs=0.3)


def test_override_holds_value_then_expires():
    model = build()
    model.override_value(EnvironmentMeasure.CO2_PPM, 2500.0, hold_s=10.0)
    assert model.read(INSIDE).co2_ppm == 2500.0
    model.step(9.0)
    assert model.read(INSIDE).co2_ppm == 2500.0
    model.step(1.0)
    assert model.read(INSIDE).co2_ppm == pytest.approx(LOUD_LEVELS.co2_ppm, abs=100.0)


def test_override_does_not_shift_noise_of_other_fields():
    plain, faulted = build(9), build(9)
    faulted.override_value(EnvironmentMeasure.CO2_PPM, 2500.0, hold_s=10.0)
    assert faulted.read(INSIDE).sound_level_dba == plain.read(INSIDE).sound_level_dba


def test_release_clears_override_and_write_stop():
    model = build()
    model.override_value(EnvironmentMeasure.CO2_PPM, 2500.0, hold_s=100.0)
    model.stop_writes(hold_s=100.0)
    model.release()
    assert not model.is_write_stopped
    assert model.read(INSIDE).co2_ppm != 2500.0


def test_stop_writes_lasts_hold_time():
    model = build()
    model.stop_writes(hold_s=5.0)
    assert model.is_write_stopped
    model.step(5.0)
    assert not model.is_write_stopped


def test_humidity_never_above_100_percent():
    model = build()
    model.override_value(EnvironmentMeasure.RELATIVE_HUMIDITY_PERCENT, 140.0, hold_s=1.0)
    assert model.read(INSIDE).relative_humidity_percent == 100.0
