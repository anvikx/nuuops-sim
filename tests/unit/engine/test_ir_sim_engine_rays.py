import dataclasses
import time
from pathlib import Path

import pytest
from engine_helpers import (
    CENTRE_BEAM_INDEX,
    CENTRE_LASER,
    SECOND_LASER,
    WALL_X_MM,
    make_body,
    make_world,
)

from nuuops_sim.engine import IRSimEngine
from nuuops_sim.importer import AriaMapImporter
from nuuops_sim.model import CircleShape, ObstaclePose, Pose, RectangleShape, Twist

TICK_S = 0.1
ROBOMO_MAP = Path(__file__).parents[3] / "maps" / "robomo.map"
MAX_MAP_BUILD_S = 5.0
RANGE_TOLERANCE_MM = 5.0
BOX = RectangleShape(length_mm=1000.0, width_mm=400.0)


def circle_at(x_mm: float, radius_mm: float) -> ObstaclePose:
    return ObstaclePose("person_1", x_mm, 0.0, 0.0, CircleShape(radius_mm))


def box_at(x_mm: float, heading_deg: float) -> ObstaclePose:
    return ObstaclePose("box_1", x_mm, 0.0, heading_deg, BOX)


def scan(engine: IRSimEngine, laser=CENTRE_LASER):
    engine.step(TICK_S)
    return engine.cast_rays(laser)


def test_a_beam_that_hits_nothing_reads_max_range(engine):
    ranges_mm = scan(engine)

    assert ranges_mm[0] == pytest.approx(CENTRE_LASER.max_range_mm, abs=RANGE_TOLERANCE_MM)


def test_obstacle_teleports_between_calls(engine):
    engine.set_obstacle_poses([circle_at(2000.0, 300.0)])
    scan(engine)
    engine.set_obstacle_poses([circle_at(3000.0, 300.0)])

    ranges_mm = scan(engine)

    expected_mm = 3000.0 - 300.0 - CENTRE_LASER.mount_x_mm
    assert ranges_mm[CENTRE_BEAM_INDEX] == pytest.approx(expected_mm, abs=RANGE_TOLERANCE_MM)


def test_obstacle_with_a_new_radius_is_rebuilt(engine):
    engine.set_obstacle_poses([circle_at(2000.0, 300.0)])
    scan(engine)
    engine.set_obstacle_poses([circle_at(2000.0, 500.0)])

    ranges_mm = scan(engine)

    expected_mm = 2000.0 - 500.0 - CENTRE_LASER.mount_x_mm
    assert ranges_mm[CENTRE_BEAM_INDEX] == pytest.approx(expected_mm, abs=RANGE_TOLERANCE_MM)


@pytest.mark.parametrize(
    ("heading_deg", "half_depth_mm"),
    [(0.0, BOX.length_mm / 2), (90.0, BOX.width_mm / 2)],
)
def test_box_length_lies_along_its_heading(engine, heading_deg, half_depth_mm):
    engine.set_obstacle_poses([box_at(2000.0, heading_deg)])

    ranges_mm = scan(engine)

    expected_mm = 2000.0 - half_depth_mm - CENTRE_LASER.mount_x_mm
    assert ranges_mm[CENTRE_BEAM_INDEX] == pytest.approx(expected_mm, abs=RANGE_TOLERANCE_MM)


def test_obstacle_that_changes_shape_is_rebuilt(engine):
    engine.set_obstacle_poses([ObstaclePose("o", 2000.0, 0.0, 0.0, CircleShape(300.0))])
    scan(engine)
    engine.set_obstacle_poses([ObstaclePose("o", 2000.0, 0.0, 0.0, BOX)])

    ranges_mm = scan(engine)

    expected_mm = 2000.0 - BOX.length_mm / 2 - CENTRE_LASER.mount_x_mm
    assert ranges_mm[CENTRE_BEAM_INDEX] == pytest.approx(expected_mm, abs=RANGE_TOLERANCE_MM)


def test_removed_obstacle_stops_blocking_the_beam(engine):
    engine.set_obstacle_poses([box_at(2000.0, 0.0)])
    scan(engine)
    engine.set_obstacle_poses([])

    ranges_mm = scan(engine)

    expected_mm = WALL_X_MM - CENTRE_LASER.mount_x_mm
    assert ranges_mm[CENTRE_BEAM_INDEX] == pytest.approx(expected_mm, abs=RANGE_TOLERANCE_MM)


def test_both_lasers_return_ranges_from_their_own_mount(engine):
    engine.step(TICK_S)

    first_mm = engine.cast_rays(CENTRE_LASER)
    second_mm = engine.cast_rays(SECOND_LASER)

    assert len(second_mm) == SECOND_LASER.beam_count
    second_centre_mm = second_mm[SECOND_LASER.beam_count // 2]
    assert second_centre_mm == pytest.approx(WALL_X_MM - SECOND_LASER.mount_x_mm, abs=5.0)
    assert first_mm[CENTRE_BEAM_INDEX] != pytest.approx(second_centre_mm, abs=5.0)


def test_unknown_laser_name_fails(engine):
    with pytest.raises(KeyError, match="nope"):
        engine.cast_rays(dataclasses.replace(CENTRE_LASER, name="nope"))


def test_scan_follows_the_robot_pose(engine):
    engine.set_body_velocity(Twist(linear_mm_s=500.0, angular_deg_s=0.0))
    for _ in range(30):
        engine.step(TICK_S)

    ranges_mm = engine.cast_rays(CENTRE_LASER)

    expected_mm = WALL_X_MM - CENTRE_LASER.mount_x_mm - engine.true_pose().x_mm
    assert ranges_mm[CENTRE_BEAM_INDEX] == pytest.approx(expected_mm, abs=RANGE_TOLERANCE_MM)


def test_reset_with_two_lasers_passes_the_capability_check():
    engine = IRSimEngine()
    engine.reset(make_world(), make_body(CENTRE_LASER, SECOND_LASER), Pose(0.0, 0.0, 0.0))

    assert engine.capabilities().max_laser_count == 2


def test_real_map_walls_and_points_are_both_scanned():
    world = AriaMapImporter().load(ROBOMO_MAP)
    engine = IRSimEngine()
    start = Pose(0.0, 0.0, 0.0)
    started = time.perf_counter()
    engine.reset(world, make_body(CENTRE_LASER), start)
    build_s = time.perf_counter() - started
    engine.step(TICK_S)

    ranges_mm = engine.cast_rays(CENTRE_LASER)

    assert build_s < MAX_MAP_BUILD_S
    assert ranges_mm.min() < CENTRE_LASER.max_range_mm
