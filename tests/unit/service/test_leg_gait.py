import itertools
import math

import pytest

from nuuops_sim.model import ManualPersonSpec
from nuuops_sim.runtime.seed_source import SeedSource
from nuuops_sim.service import LegGait
from nuuops_sim.service.leg_gait import FOOT_TURN_DEG_PER_MM, MAX_SWING_GAIN, SETTLE_SPEED_GAIN

SPEC = ManualPersonSpec(body_radius_mm=355.0)
DT_S = 0.1
TICK_TRAVEL_MM = SPEC.walking_speed_mm_s * DT_S
FLOAT_SLACK_MM = 1e-6
SEED = 7
HALF_SPACING_MM = SPEC.leg_spacing_mm / 2.0
DIRECTIONS = ((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))
# A start heading and a route of (direction, ticks) that push the swinging foot past the
# foot reach. A random search found it. No direction means that the body stands.
PINCH_START_HEADING_DEG = -17.0
PINCH_ROUTE = (((-1, 0), 3), ((1, 1), 1), (None, 3), ((-1, 0), 2))


def make_gait(x_mm, y_mm, heading_deg, spec=SPEC, seed=SEED):
    return LegGait(spec, x_mm, y_mm, heading_deg, SeedSource(seed).random_for("gait"))


def walk_one_tick(gait, direction):
    """Returns how far each foot moved in the map."""
    length = math.hypot(*direction)
    before_mm = gait.feet_mm
    gait.walk(TICK_TRAVEL_MM * direction[0] / length, TICK_TRAVEL_MM * direction[1] / length)
    return [math.dist(before, after) for before, after in zip(before_mm, gait.feet_mm, strict=True)]


def settle_one_tick(gait):
    before_mm = gait.feet_mm
    gait.settle(DT_S)
    return [math.dist(before, after) for before, after in zip(before_mm, gait.feet_mm, strict=True)]


def test_feet_start_side_by_side_across_the_heading():
    gait = make_gait(1000.0, 2000.0, 90.0)

    first_mm, second_mm = gait.feet_mm

    assert first_mm == pytest.approx((1000.0 - HALF_SPACING_MM, 2000.0))
    assert second_mm == pytest.approx((1000.0 + HALF_SPACING_MM, 2000.0))


def test_one_foot_stands_in_the_map_while_the_other_swings():
    # A leg detector tracks a leg that stands still between steps. A gait that slides both
    # feet with the body would give it two legs that never stand.
    gait = make_gait(0.0, 0.0, 0.0)
    standing_feet = []
    support_change_ticks = 0

    for _ in range(75):
        moved_mm = walk_one_tick(gait, (1, 0))
        assert max(moved_mm) > 0.0
        if min(moved_mm) > 0.0:
            support_change_ticks += 1
            continue
        standing_feet.append(moved_mm.index(0.0))

    stance_runs = [foot for foot, _ in itertools.groupby(standing_feet)]
    assert len(stance_runs) >= 7
    assert all(first != second for first, second in itertools.pairwise(stance_runs))
    # 3000 mm at 290 mm or more for each step: the feet change roles 11 times at most.
    assert support_change_ticks <= 11


def test_step_lengths_vary_within_the_spec():
    # Equal steps gave the same leg distance again and again. Real steps differ.
    gait = make_gait(0.0, 0.0, 0.0)
    landings_x_mm = []

    for _ in range(300):
        moved_mm = walk_one_tick(gait, (1, 0))
        if min(moved_mm) > 0.0:
            continue
        standing_x_mm = gait.feet_mm[moved_mm.index(0.0)][0]
        if not landings_x_mm or standing_x_mm != landings_x_mm[-1]:
            landings_x_mm.append(standing_x_mm)

    steps_mm = [later - earlier for earlier, later in itertools.pairwise(landings_x_mm)]
    assert len(steps_mm) >= 25
    assert min(steps_mm) >= SPEC.step_length_mm - SPEC.step_length_variation_mm - TICK_TRAVEL_MM
    assert max(steps_mm) <= SPEC.step_length_mm + SPEC.step_length_variation_mm + TICK_TRAVEL_MM
    assert max(steps_mm) - min(steps_mm) >= SPEC.step_length_variation_mm


def test_the_seed_repeats_the_walk():
    first, second, other = (make_gait(0.0, 0.0, 0.0, seed=seed) for seed in (1, 1, 2))
    for _ in range(50):
        for gait in (first, second, other):
            walk_one_tick(gait, (1, 0))

    assert first.feet_mm == second.feet_mm
    assert first.feet_mm != other.feet_mm


def test_only_the_swinging_foot_turns_and_it_turns_slowly():
    # An oval leg that turned with the key would show another side from one tick to the next.
    gait = make_gait(0.0, 0.0, 0.0)
    for _ in range(12):
        walk_one_tick(gait, (1, 0))

    for _ in range(40):
        headings_deg = gait.foot_headings_deg
        moved_mm = walk_one_tick(gait, (0, 1))
        turns_deg = [
            abs(after - before)
            for before, after in zip(headings_deg, gait.foot_headings_deg, strict=True)
        ]
        assert max(turns_deg) <= FOOT_TURN_DEG_PER_MM * TICK_TRAVEL_MM + FLOAT_SLACK_MM
        if min(moved_mm) == 0.0:
            assert turns_deg[moved_mm.index(0.0)] == 0.0

    assert gait.foot_headings_deg == pytest.approx((90.0, 90.0))


def test_a_foot_turns_the_short_way_round():
    gait = make_gait(0.0, 0.0, 170.0)

    walk_one_tick(gait, (-1, -1))

    # From 170 to -135 degrees is 55 degrees to the left, or 305 to the right.
    assert max(gait.foot_headings_deg) == pytest.approx(190.0)


def test_a_foot_counts_a_step_only_when_it_leaves_the_ground_to_walk():
    gait = make_gait(0.0, 0.0, 0.0)
    for _ in range(75):
        walk_one_tick(gait, (1, 0))
    step_counts = gait.step_counts

    # 3000 mm at about 370 mm for each step.
    assert 6 <= sum(step_counts) <= 11
    assert abs(step_counts[0] - step_counts[1]) <= 1

    for _ in range(12):
        settle_one_tick(gait)
    assert gait.step_counts == step_counts


def test_feet_stay_under_the_body_and_apart_on_any_route():
    # The walls are checked against the body circle only, so a leg outside it could stand
    # in a wall. Feet on one point would be one leg.
    random_stream = SeedSource(SEED).random_for("gait-route")
    gait = make_gait(0.0, 0.0, 0.0)
    max_foot_move_mm = (1.0 + MAX_SWING_GAIN) * TICK_TRAVEL_MM + SPEC.min_foot_gap_mm

    for _ in range(400):
        direction = DIRECTIONS[int(random_stream.integers(len(DIRECTIONS)))]
        for _ in range(int(random_stream.integers(1, 10))):
            moved_mm = walk_one_tick(gait, direction)

            assert max(moved_mm) <= max_foot_move_mm + FLOAT_SLACK_MM
            assert math.dist(*gait.feet_mm) >= SPEC.min_foot_gap_mm - FLOAT_SLACK_MM
            for foot_mm in gait.feet_mm:
                reach_mm = math.dist(foot_mm, gait.centre_mm)
                assert reach_mm + SPEC.leg_outer_radius_mm <= SPEC.body_radius_mm + FLOAT_SLACK_MM


def test_a_foot_pushed_past_the_reach_stays_off_the_other_leg():
    # The push off the planted foot can end past the foot reach. Pulled straight back to
    # the body, the foot came 0.34 mm into the other leg on this route.
    gait = make_gait(0.0, 0.0, PINCH_START_HEADING_DEG)

    for direction, tick_count in PINCH_ROUTE:
        for _ in range(tick_count):
            if direction is None:
                settle_one_tick(gait)
            else:
                walk_one_tick(gait, direction)

            assert math.dist(*gait.feet_mm) >= SPEC.min_foot_gap_mm - FLOAT_SLACK_MM
            for foot_mm in gait.feet_mm:
                reach_mm = math.dist(foot_mm, gait.centre_mm)
                assert reach_mm <= SPEC.foot_reach_mm + FLOAT_SLACK_MM


def test_a_reversal_moves_no_foot_more_than_a_swing():
    gait = make_gait(0.0, 0.0, 0.0)
    for _ in range(10):
        walk_one_tick(gait, (1, 0))

    moved_mm = walk_one_tick(gait, (-1, 0))

    assert max(moved_mm) <= (1.0 + MAX_SWING_GAIN) * TICK_TRAVEL_MM + FLOAT_SLACK_MM
    assert gait.heading_deg == pytest.approx(180.0)


def test_the_body_goes_exactly_where_the_walk_says():
    gait = make_gait(100.0, 200.0, 0.0)

    gait.walk(30.0, 40.0)
    gait.walk(-5.0, 0.0)

    assert gait.centre_mm == pytest.approx((125.0, 240.0))


def test_a_stop_brings_the_feet_side_by_side_without_a_jump():
    gait = make_gait(0.0, 0.0, 0.0)
    for _ in range(11):
        walk_one_tick(gait, (1, 0))
    centre_mm = gait.centre_mm
    max_settle_move_mm = SETTLE_SPEED_GAIN * TICK_TRAVEL_MM

    for _ in range(10):
        moved_mm = settle_one_tick(gait)
        assert min(moved_mm) == 0.0
        assert max(moved_mm) <= max_settle_move_mm + FLOAT_SLACK_MM

    assert gait.centre_mm == centre_mm
    assert gait.heading_deg == pytest.approx(0.0)
    feet_y_mm = sorted(foot_mm[1] for foot_mm in gait.feet_mm)
    assert feet_y_mm == pytest.approx([-HALF_SPACING_MM, HALF_SPACING_MM])
    assert [foot_mm[0] for foot_mm in gait.feet_mm] == pytest.approx([centre_mm[0]] * 2)
    assert settle_one_tick(gait) == [0.0, 0.0]


def test_feet_settle_after_any_route():
    random_stream = SeedSource(SEED).random_for("gait-stop")

    for _ in range(100):
        gait = make_gait(0.0, 0.0, 0.0)
        for _ in range(4):
            direction = DIRECTIONS[int(random_stream.integers(len(DIRECTIONS)))]
            for _ in range(int(random_stream.integers(1, 10))):
                walk_one_tick(gait, direction)

        for _ in range(12):
            settle_one_tick(gait)
            assert math.dist(*gait.feet_mm) >= SPEC.min_foot_gap_mm - FLOAT_SLACK_MM

        assert math.dist(*gait.feet_mm) == pytest.approx(SPEC.leg_spacing_mm)
        for foot_mm in gait.feet_mm:
            assert math.dist(foot_mm, gait.centre_mm) == pytest.approx(SPEC.leg_spacing_mm / 2.0)


def test_a_body_that_stands_keeps_the_heading_of_the_last_walk():
    gait = make_gait(0.0, 0.0, 0.0)
    walk_one_tick(gait, (0, 1))

    gait.walk(0.0, 0.0)
    gait.settle(DT_S)

    assert gait.heading_deg == pytest.approx(90.0)


def test_a_walk_without_distance_moves_no_foot():
    gait = make_gait(0.0, 0.0, 0.0)
    feet_mm = gait.feet_mm

    gait.walk(0.0, 0.0)

    assert gait.feet_mm == feet_mm


def test_a_step_much_shorter_than_the_tick_travel_cannot_stall_the_walk():
    # 40 mm of travel at 1 mm for each step would need 40 support changes in one tick.
    short_step = ManualPersonSpec(
        body_radius_mm=355.0, step_length_mm=1.0, step_length_variation_mm=0.0
    )
    gait = make_gait(0.0, 0.0, 0.0, spec=short_step)

    gait.walk(TICK_TRAVEL_MM, 0.0)

    assert gait.centre_mm == pytest.approx((TICK_TRAVEL_MM, 0.0))
    for foot_mm in gait.feet_mm:
        assert math.dist(foot_mm, gait.centre_mm) <= short_step.foot_reach_mm + FLOAT_SLACK_MM
