import numpy as np
import pytest
from corridor_scene import (
    CORRIDOR_HALF_WIDTH_MM,
    GOAL_FAR,
    START,
    corridor_segments_mm,
    corridor_world,
    phantom_wall_mm,
    scan_segments,
)
from engine_sensor_port import EngineSensorPort
from kinematic_sim_engine import KinematicSimEngine
from navigation_rig import INFLATION_RADIUS_MM
from sensing_helpers import make_laser

from nuuops_sim.model import Pose
from nuuops_sim.service import (
    GlobalPlanner,
    LaserHitMapper,
    NavigationPlanner,
    NoPathError,
    OccupancyGrid,
)

LASER = make_laser()


def make_planner(extra_segments_mm=None, pose: Pose = START) -> NavigationPlanner:
    segments_mm = corridor_segments_mm()
    if extra_segments_mm is not None:
        segments_mm = np.vstack([segments_mm, extra_segments_mm])
    world = corridor_world()
    sensors = EngineSensorPort(
        KinematicSimEngine(pose),
        lambda _name, true_pose: scan_segments(true_pose, LASER, segments_mm),
    )
    return NavigationPlanner(
        world,
        GlobalPlanner(OccupancyGrid(world, INFLATION_RADIUS_MM)),
        LaserHitMapper(sensors, (LASER,)),
    )


def test_unknown_goal_and_route_raise_key_error() -> None:
    planner = make_planner()

    with pytest.raises(KeyError):
        planner.goal("Nowhere")
    with pytest.raises(KeyError):
        planner.route("Nowhere")


def test_plan_starts_and_ends_on_the_exact_poses() -> None:
    path = make_planner().plan(START, GOAL_FAR.pose)

    assert path.waypoints_mm[0] == (START.x_mm, START.y_mm)
    assert path.waypoints_mm[-1] == (GOAL_FAR.pose.x_mm, GOAL_FAR.pose.y_mm)


def test_plan_ignores_what_the_lasers_see() -> None:
    planner = make_planner(phantom_wall_mm(6000.0))

    path = planner.plan(START, GOAL_FAR.pose)

    assert path.length_mm == pytest.approx(GOAL_FAR.pose.x_mm - START.x_mm)


def test_replan_fails_when_laser_hits_seal_the_corridor() -> None:
    planner = make_planner(phantom_wall_mm(6000.0), Pose(4000.0, 0.0, 0.0))

    with pytest.raises(NoPathError):
        planner.replan(Pose(4000.0, 0.0, 0.0), GOAL_FAR.pose)


def test_replan_routes_around_a_partial_block() -> None:
    # The wall hangs from the north side down to y = 300. Straight ahead at y = 0 is inside its
    # inflation, so the way round must pass below y = 300 - inflation.
    blocker = np.array([[6000.0, CORRIDOR_HALF_WIDTH_MM, 6000.0, 300.0]])
    pose = Pose(4000.0, 0.0, 0.0)
    planner = make_planner(blocker, pose)

    static_path = planner.plan(pose, GOAL_FAR.pose)
    detour = planner.replan(pose, GOAL_FAR.pose)

    assert len(static_path.waypoints_mm) == 2
    assert detour.length_mm > static_path.length_mm
    passing_ys = [y for x, y in detour.waypoints_mm if 5500.0 <= x <= 6500.0]
    assert passing_ys
    assert all(y < 300.0 - INFLATION_RADIUS_MM + 100.0 for y in passing_ys)


def test_goal_occupied_only_when_a_hit_is_inside_the_radius() -> None:
    pose = Pose(3500.0, 0.0, 0.0)
    planner = make_planner(phantom_wall_mm(4200.0), pose)
    target = Pose(4000.0, 0.0, 0.0)

    assert planner.is_occupied(pose, target, 250.0)
    assert not planner.is_occupied(pose, target, 150.0)


def test_goal_is_free_with_no_hit_near_it() -> None:
    planner = make_planner()

    assert not planner.is_occupied(START, GOAL_FAR.pose, 250.0)
