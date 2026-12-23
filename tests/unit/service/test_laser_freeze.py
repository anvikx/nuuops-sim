"""A frozen laser answers, but with its last scan: only the data shows that it is stale."""

from unittest.mock import create_autospec

import numpy as np
import pytest

from nuuops_sim.model import LaserScan, LaserSpec
from nuuops_sim.port import SimEnginePort
from nuuops_sim.runtime.seed_source import SeedSource
from nuuops_sim.service import LaserNoiseModel, LaserSensor

DT_S = 0.1
TICK_US = 100_000
BEAM_COUNT = 5
NOISE_STDDEV_MM = 10.0


def make_sensor() -> LaserSensor:
    engine = create_autospec(SimEnginePort, instance=True)
    engine.cast_rays.side_effect = lambda _laser: np.full(BEAM_COUNT, 4000.0)
    spec = LaserSpec("front", 0.0, 0.0, 0.0, 180.0, BEAM_COUNT, 10000.0, 10.0)
    # With noise each new scan differs, so an equal scan can only be the kept one.
    noise = LaserNoiseModel(NOISE_STDDEV_MM, 0.0, SeedSource(1).random_for("laser"))
    return LaserSensor(spec, engine, noise)


def scans_of(sensor: LaserSensor, tick_count: int, first_tick: int = 1) -> list[LaserScan]:
    scans = []
    for tick in range(first_tick, first_tick + tick_count):
        sensor.step(DT_S, tick * TICK_US)
        scans.append(sensor.latest_scan())
    return scans


def test_a_frozen_laser_keeps_its_last_scan_for_the_hold_then_measures_again() -> None:
    sensor = make_sensor()
    last_scan = scans_of(sensor, 1)[0]

    sensor.freeze(0.3)
    scans = scans_of(sensor, 5, first_tick=2)

    # The same object: ranges and stamp stay, so the map points of a moving robot stay too.
    assert [scan is last_scan for scan in scans] == [True, True, True, False, False]
    assert scans[3].stamp_us == 5 * TICK_US
    assert not np.array_equal(scans[3].ranges_mm, last_scan.ranges_mm)


def test_a_new_freeze_call_restarts_the_hold() -> None:
    sensor = make_sensor()
    last_scan = scans_of(sensor, 1)[0]
    sensor.freeze(0.2)
    scans_of(sensor, 1, first_tick=2)

    sensor.freeze(0.3)

    scans = scans_of(sensor, 4, first_tick=3)
    assert [scan is last_scan for scan in scans] == [True, True, True, False]


def test_a_laser_frozen_before_its_first_scan_still_takes_that_scan() -> None:
    # There is no scan to keep, and a laser with no scan fails closed for each reader.
    sensor = make_sensor()
    sensor.freeze(1.0)

    first_scan, second_scan = scans_of(sensor, 2)

    assert second_scan is first_scan


def test_a_freeze_hold_must_be_positive() -> None:
    with pytest.raises(ValueError, match="hold_s"):
        make_sensor().freeze(0.0)
