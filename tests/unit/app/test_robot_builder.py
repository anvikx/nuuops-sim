from collections.abc import Iterator
from pathlib import Path

import matplotlib
import numpy as np
import pytest
from matplotlib import pyplot
from matplotlib.backend_bases import KeyEvent

from nuuops_sim.app.robot_builder import RobotBuilder
from nuuops_sim.app.robot_parts import RobotParts
from nuuops_sim.config import RobotProfileLoader
from nuuops_sim.engine import KeyboardPersonInput, RenderMode
from nuuops_sim.importer.aria_map_importer import AriaMapImporter
from nuuops_sim.importer.map_config_reader import MapConfigReader
from nuuops_sim.model import Pose
from nuuops_sim.runtime import SeedSource, SimClock

REPO = Path(__file__).resolve().parents[3]
MAP_PATH = REPO / "maps/robomo.map"
PROFILE_PATH = REPO / "profiles/ld90-nuusku.yaml"
SEED = 1
TRAIL_S = 300.0
START = Pose(10320.0, 4273.0, 0.0)
# Idle drain is 0.0028 percent per second, so this takes the battery from 94.7 percent
# below the 30 percent refill level of the shipped profile.
LONG_IDLE_S = 30_000.0
TICK_S = 0.1
TICK_US = 100_000
LASER_1_MAX_RANGE_MM = 30_000.0


@pytest.fixture(autouse=True)
def offscreen_figures() -> Iterator[None]:
    # Agg keeps the window off the screen in tests.
    matplotlib.use("Agg")
    yield
    pyplot.close("all")


def _build(render_mode: RenderMode, person_keys: KeyboardPersonInput | None = None) -> RobotParts:
    profile = RobotProfileLoader().load(PROFILE_PATH, MapConfigReader().read(MAP_PATH))
    world = AriaMapImporter().load(MAP_PATH)
    builder = RobotBuilder(SeedSource(SEED), SimClock(), render_mode, TRAIL_S, None, person_keys)
    return builder.build(world, profile, START)


def test_built_battery_refills_at_the_profile_level() -> None:
    parts = _build(RenderMode.HEADLESS)

    parts.battery.step(LONG_IDLE_S, 0.0)

    assert parts.battery.state_of_charge_percent == 100.0


def test_window_draws_through_the_engine() -> None:
    parts = _build(RenderMode.WINDOW)

    assert parts.frame_drawer is parts.engine


def test_headless_has_no_frame_drawer() -> None:
    assert _build(RenderMode.HEADLESS).frame_drawer is None


def test_window_alone_drives_the_robot_from_the_keys() -> None:
    assert _build(RenderMode.WINDOW).manual_driver is not None


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_person_keys_are_the_only_keys_of_the_window() -> None:
    # The arrows drive the robot and walk the person. With a second key reader in the
    # same window one held arrow could do both at once.
    person_keys = KeyboardPersonInput()

    parts = _build(RenderMode.WINDOW, person_keys)
    KeyEvent("key_press_event", pyplot.gcf().canvas, "up")._process()

    assert parts.manual_driver is not None
    assert person_keys.request().linear_sign == 1


def test_built_robot_serves_both_lasers_as_range_devices() -> None:
    parts = _build(RenderMode.HEADLESS)

    assert parts.range_devices.device_names() == ("Laser_1", "Laser_2")


def test_laser_1_has_map_points_after_one_tick() -> None:
    # The reader must see the scan of the tick, in the map frame: the robot stands in a
    # room, so each point is within the laser range of the robot.
    parts = _build(RenderMode.HEADLESS)
    parts.sensors.prime(0)
    parts.engine.step(TICK_S)
    parts.sensors.step(TICK_S, TICK_US)
    parts.range_devices.step(TICK_S)

    points = parts.range_devices.current_points("Laser_1")

    assert points.stamp_us == TICK_US
    assert len(points.points_mm) > 0
    offsets_mm = points.points_mm - (START.x_mm, START.y_mm)
    assert (np.hypot(offsets_mm[:, 0], offsets_mm[:, 1]) <= LASER_1_MAX_RANGE_MM).all()
