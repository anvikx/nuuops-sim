import time

import numpy as np
import pytest
from sensing_helpers import (
    BEAM_COUNT,
    MAX_RANGE_MM,
    OPEN_POSES,
    make_engine,
    make_laser,
    robomo_world,
    tiny_world,
)

from nuuops_sim.model import WorldModel
from nuuops_sim.service import StaticMapRayCaster
from nuuops_sim.service.static_map_ray_caster import POINT_HALF_WIDTH_MM

AGREEMENT_TOLERANCE_MM = 15.0
MIN_AGREEING_BEAM_RATIO = 0.99
MAX_SCAN_S = 0.005
FRONT_ANGLES_DEG = np.array([0.0, 90.0, 180.0])
GRID_STEP_MM = 20.0
ALL_AROUND_DEG = np.arange(-180.0, 180.0, 0.25)


def gridded_world() -> WorldModel:
    """A filled block, a thin row, a thin column and a diagonal, all on a 20 mm grid."""
    steps = np.arange(0.0, 400.0, GRID_STEP_MM)
    block = [(1000.0 + x, 1000.0 + y) for x in steps for y in steps]
    row = [(-1500.0 + x, 800.0) for x in steps]
    column = [(-800.0, -1500.0 + y) for y in steps]
    diagonal = [(1000.0 + d, -1000.0 - d) for d in steps]
    return WorldModel(
        line_segments_mm=np.empty((0, 4)),
        points_mm=np.array(block + row + column + diagonal),
        goals=(),
        docks=(),
        forbidden_areas=(),
        routes=(),
        min_corner_mm=(-3000.0, -3000.0),
        max_corner_mm=(3000.0, 3000.0),
    )


def brute_force_ranges(points_mm, origin_mm, angles_deg, max_range_mm: float):
    """Entry distance of every beam into every point cell, by the slab method."""
    angles_rad = np.deg2rad(angles_deg)
    directions = np.stack([np.cos(angles_rad), np.sin(angles_rad)], axis=1)[:, None, :]
    offsets = points_mm[None, :, :] - np.array(origin_mm)
    with np.errstate(divide="ignore", invalid="ignore"):
        near = (offsets - POINT_HALF_WIDTH_MM) / directions
        far = (offsets + POINT_HALF_WIDTH_MM) / directions
    enter = np.nanmax(np.minimum(near, far), axis=2)
    leave = np.nanmin(np.maximum(near, far), axis=2)
    is_hit = (enter <= leave) & (leave >= 0.0)
    return np.minimum(np.where(is_hit, enter, np.inf).min(axis=1), max_range_mm)


@pytest.mark.parametrize("origin_mm", [(0.0, 0.0), (1200.0, 0.0), (-1200.0, 1200.0)])
def test_skipping_covered_points_keeps_every_range(origin_mm):
    world = gridded_world()

    ranges_mm = StaticMapRayCaster(world).cast(*origin_mm, ALL_AROUND_DEG, MAX_RANGE_MM)

    expected_mm = brute_force_ranges(world.points_mm, origin_mm, ALL_AROUND_DEG, MAX_RANGE_MM)
    assert ranges_mm == pytest.approx(expected_mm, abs=1e-6)


def test_a_cell_that_reaches_into_max_range_is_reported():
    world = gridded_world()
    # The first block cells start at x = 950. Their centres at x = 1000 are out of range.
    origin_mm = (0.0, 1200.0)
    max_range_mm = 980.0

    ranges_mm = StaticMapRayCaster(world).cast(*origin_mm, ALL_AROUND_DEG, max_range_mm)

    expected_mm = brute_force_ranges(world.points_mm, origin_mm, ALL_AROUND_DEG, max_range_mm)
    assert expected_mm.min() < max_range_mm
    assert ranges_mm == pytest.approx(expected_mm, abs=1e-6)


# The block cells cover x and y from 950 to 1430, so 940 is 10 mm in front of a face.
@pytest.mark.parametrize("origin_mm", [(940.0, 955.0), (940.0, 1200.0), (1200.0, 900.0)])
@pytest.mark.parametrize("scan_heading_deg", [0.0, 90.0, 180.0, 270.0])
def test_a_cell_next_to_the_laser_blocks_every_beam_that_meets_it(origin_mm, scan_heading_deg):
    world = gridded_world()
    angles_deg = np.arange(-135.0, 135.5, 0.5) + scan_heading_deg

    ranges_mm = StaticMapRayCaster(world).cast(*origin_mm, angles_deg, MAX_RANGE_MM)

    expected_mm = brute_force_ranges(world.points_mm, origin_mm, angles_deg, MAX_RANGE_MM)
    assert ranges_mm == pytest.approx(expected_mm, abs=1e-6)


@pytest.mark.parametrize("scan_heading_deg", [0.0, 90.0, 180.0, 270.0])
def test_a_laser_inside_a_cell_sees_nothing_past_it(scan_heading_deg):
    angles_deg = np.arange(-135.0, 135.5, 0.5) + scan_heading_deg

    ranges_mm = StaticMapRayCaster(gridded_world()).cast(960.0, 1200.0, angles_deg, MAX_RANGE_MM)

    assert np.all(ranges_mm == 0.0)


def test_a_wall_beyond_max_range_is_not_reported():
    caster = StaticMapRayCaster(tiny_world())

    ranges_mm = caster.cast(0.0, 0.0, np.array([0.0]), 2500.0)

    assert ranges_mm[0] == 2500.0


@pytest.mark.parametrize("pose", OPEN_POSES)
def test_matches_irsim_on_the_real_map(pose):
    world = robomo_world()
    laser = make_laser()
    engine = make_engine(world, pose, laser)
    irsim_mm = engine.cast_rays(laser)
    heading_rad = np.deg2rad(pose.heading_deg)
    angles_deg = np.linspace(-135.0, 135.0, BEAM_COUNT) + pose.heading_deg

    own_mm = StaticMapRayCaster(world).cast(
        pose.x_mm + laser.mount_x_mm * np.cos(heading_rad),
        pose.y_mm + laser.mount_x_mm * np.sin(heading_rad),
        angles_deg,
        MAX_RANGE_MM,
    )

    agreeing = np.abs(own_mm - irsim_mm) <= AGREEMENT_TOLERANCE_MM
    assert float(np.mean(agreeing)) >= MIN_AGREEING_BEAM_RATIO


def test_a_full_scan_on_the_real_map_is_fast_enough_for_ten_hertz():
    caster = StaticMapRayCaster(robomo_world())
    angles_deg = np.linspace(-135.0, 135.0, BEAM_COUNT)
    caster.cast(0.0, 0.0, angles_deg, MAX_RANGE_MM)

    # Best of 10, not the mean: other load on the machine only ever adds time.
    scan_times_s = []
    for _ in range(10):
        started = time.perf_counter()
        caster.cast(0.0, 0.0, angles_deg, MAX_RANGE_MM)
        scan_times_s.append(time.perf_counter() - started)

    assert min(scan_times_s) < MAX_SCAN_S
