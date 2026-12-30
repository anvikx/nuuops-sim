"""The fast map scan must see what the full IR-SIM scan sees.

IR-SIM keeps global state, so each run ends before the next engine starts.
"""

import math
from collections.abc import Sequence
from pathlib import Path

import numpy as np
import pytest
from engine_helpers import CENTRE_LASER, SECOND_LASER, WALL_X_MM, make_body, make_world

from nuuops_sim.engine import IRSimEngine, IRSimSceneBuilder
from nuuops_sim.importer import AriaMapImporter
from nuuops_sim.model import (
    CircleShape,
    LaserSpec,
    ObstaclePose,
    Pose,
    RectangleShape,
    Twist,
    WorldModel,
)
from nuuops_sim.service import StaticMapRayCaster

TICK_S = 0.1
ROBOMO_MAP = Path(__file__).parents[3] / "maps" / "robomo.map"
LASERS = (CENTRE_LASER, SECOND_LASER)
RANGE_TOLERANCE_MM = 1e-3
CURVE = Twist(linear_mm_s=500.0, angular_deg_s=40.0)
START = Pose(0.0, 0.0, 0.0)
# Open floor for the whole drive. A laser inside a wall reads 0 here, IR-SIM reads noise there.
ROBOMO_OPEN_START = Pose(5000.0, -2000.0, 90.0)
TICK_COUNT = 30
PERSON_REMOVAL_TICK = 20
PERSON_RADIUS_MM = 250.0


def full_irsim_engine() -> IRSimEngine:
    return IRSimEngine(IRSimSceneBuilder())


def map_caster_engine() -> IRSimEngine:
    return IRSimEngine(IRSimSceneBuilder(map_ray_caster_type=StaticMapRayCaster))


def beside_start(start: Pose, ahead_mm: float, left_mm: float) -> tuple[float, float]:
    heading_rad = math.radians(start.heading_deg)
    return (
        start.x_mm + ahead_mm * math.cos(heading_rad) - left_mm * math.sin(heading_rad),
        start.y_mm + ahead_mm * math.sin(heading_rad) + left_mm * math.cos(heading_rad),
    )


def obstacles_at(tick: int, start: Pose) -> list[ObstaclePose]:
    """A person who crosses in front of the robot and leaves, and a box that stays."""
    box = ObstaclePose(
        "box", *beside_start(start, 600.0, 1500.0), 30.0, RectangleShape(600.0, 400.0)
    )
    if tick >= PERSON_REMOVAL_TICK:
        return [box]
    person = ObstaclePose(
        "person",
        *beside_start(start, 1500.0, -1000.0 + 100.0 * tick),
        0.0,
        CircleShape(PERSON_RADIUS_MM),
    )
    return [person, box]


def recorded_scans(
    engine: IRSimEngine, world: WorldModel, start: Pose, lasers: Sequence[LaserSpec]
) -> list[np.ndarray]:
    """Every scan of a curved drive, with the one before the first step."""
    engine.reset(world, make_body(*lasers), start)
    scans = [engine.cast_rays(laser) for laser in lasers]
    engine.set_body_velocity(CURVE)
    for tick in range(TICK_COUNT):
        engine.set_obstacle_poses(obstacles_at(tick, start))
        engine.step(TICK_S)
        scans += [engine.cast_rays(laser) for laser in lasers]
    return scans


def robomo_world() -> WorldModel:
    return AriaMapImporter().load(ROBOMO_MAP)


@pytest.mark.parametrize(
    ("load_world", "start"),
    [(make_world, START), (robomo_world, ROBOMO_OPEN_START)],
    ids=["one wall", "robomo"],
)
def test_scans_equal_the_full_ir_sim_scans(load_world, start):
    world = load_world()

    expected = recorded_scans(full_irsim_engine(), world, start, LASERS)
    actual = recorded_scans(map_caster_engine(), world, start, LASERS)

    assert len(actual) == len(expected)
    for actual_mm, expected_mm in zip(actual, expected, strict=True):
        assert actual_mm == pytest.approx(expected_mm, abs=RANGE_TOLERANCE_MM)


@pytest.mark.parametrize(
    ("person_x_mm", "expected_mm"),
    [
        (2000.0, 2000.0 - PERSON_RADIUS_MM - CENTRE_LASER.mount_x_mm),
        (WALL_X_MM + 1000.0, WALL_X_MM - CENTRE_LASER.mount_x_mm),
    ],
    ids=["in front of the wall", "behind the wall"],
)
def test_the_nearer_of_person_and_wall_is_seen(person_x_mm, expected_mm):
    engine = map_caster_engine()
    engine.reset(make_world(), make_body(CENTRE_LASER), START)
    engine.set_obstacle_poses(
        [ObstaclePose("person", person_x_mm, 0.0, 0.0, CircleShape(PERSON_RADIUS_MM))]
    )

    engine.step(TICK_S)

    ranges_mm = engine.cast_rays(CENTRE_LASER)
    assert ranges_mm[CENTRE_LASER.beam_count // 2] == pytest.approx(expected_mm, abs=5.0)


def test_the_robot_moves_the_same_through_a_wall():
    def end_pose(engine: IRSimEngine) -> Pose:
        engine.reset(make_world(wall_x_mm=600.0), make_body(CENTRE_LASER), START)
        engine.set_body_velocity(Twist(linear_mm_s=500.0, angular_deg_s=10.0))
        for _ in range(TICK_COUNT):
            engine.step(TICK_S)
        return engine.true_pose()

    assert end_pose(map_caster_engine()) == end_pose(full_irsim_engine())
