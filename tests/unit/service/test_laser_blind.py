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
BEAM_COUNT = 5


def make_sensor() -> LaserSensor:
    engine = create_autospec(SimEnginePort, instance=True)
    engine.cast_rays.side_effect = lambda _laser: np.full(BEAM_COUNT, HIT_RANGE_MM)
    spec = LaserSpec("front", 0.0, 0.0, 0.0, 180.0, BEAM_COUNT, MAX_RANGE_MM, 10.0)
    noise = LaserNoiseModel(0.0, 0.0, SeedSource(1).random_for("laser"))
    return LaserSensor(spec, engine, noise)


def blind_flags(sensor: LaserSensor, ticks: int) -> list[bool]:
    flags = []
    for tick in range(1, ticks + 1):
        sensor.step(DT_S, tick * 100000)
        flags.append(bool(np.all(sensor.latest_scan().ranges_mm == MAX_RANGE_MM)))
    return flags


def test_every_beam_reads_max_range_for_the_hold_then_recovers():
    sensor = make_sensor()
    sensor.blind(0.5)

    assert blind_flags(sensor, 8) == [True] * 5 + [False] * 3


def test_a_new_blind_call_restarts_the_hold():
    sensor = make_sensor()
    sensor.blind(0.2)
    blind_flags(sensor, 1)
    sensor.blind(0.3)

    assert blind_flags(sensor, 4) == [True, True, True, False]


def test_a_laser_that_was_never_blinded_reads_the_true_ranges():
    assert blind_flags(make_sensor(), 3) == [False] * 3


def test_a_blind_hold_must_be_positive():
    with pytest.raises(ValueError, match="hold_s"):
        make_sensor().blind(0.0)


def test_scan_now_scans_outside_the_period():
    sensor = make_sensor()

    sensor.scan_now(5)

    assert sensor.latest_scan().stamp_us == 5
