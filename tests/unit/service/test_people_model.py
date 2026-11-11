import numpy as np
import pytest

from nuuops_sim.model import CircleShape, PersonPlan, UnknownObstacleError, WorldModel
from nuuops_sim.runtime.seed_source import SeedSource
from nuuops_sim.service import PeopleModel, WanderGoalPicker
from nuuops_sim.service.people_model import LEG_TIME_LIMIT_S
from nuuops_sim.service.wander_goal_picker import MAX_LEG_MM

DT_S = 0.1
RADIUS_MM = 200.0
NO_WALLS = np.empty((0, 4), dtype=np.float64)
NO_POINTS = np.empty((0, 2), dtype=np.float64)
WALKER = PersonPlan("walker", 1000.0, 2000.0, 9000.0, 2000.0)
OTHER = PersonPlan("other", 1000.0, 6000.0, 9000.0, 6000.0)
WANDERER = PersonPlan("wanderer", 10000.0, 10000.0)
ROOM_SIDE_MM = 20000.0
ROOM_WALLS = np.array(
    [
        [0.0, 0.0, ROOM_SIDE_MM, 0.0],
        [ROOM_SIDE_MM, 0.0, ROOM_SIDE_MM, ROOM_SIDE_MM],
        [ROOM_SIDE_MM, ROOM_SIDE_MM, 0.0, ROOM_SIDE_MM],
        [0.0, ROOM_SIDE_MM, 0.0, 0.0],
    ]
)


def world_of(walls):
    return WorldModel(
        line_segments_mm=walls,
        points_mm=NO_POINTS,
        goals=(),
        docks=(),
        forbidden_areas=(),
        routes=(),
        min_corner_mm=(0.0, 0.0),
        max_corner_mm=(ROOM_SIDE_MM, ROOM_SIDE_MM),
    )


def build(plans, seed=1, walls=NO_WALLS):
    seeds = SeedSource(seed)
    picker = WanderGoalPicker(world_of(walls), RADIUS_MM, seeds.random_for("wander"))
    return PeopleModel(plans, walls, seeds.random_for("people"), RADIUS_MM, picker)


def run(model, steps):
    for _ in range(steps):
        model.step(DT_S)
    return model.people()


def test_start_is_reported_in_mm_before_stepping():
    person = build([WALKER]).people()[0]
    assert (person.person_id, person.x_mm, person.y_mm) == ("walker", 1000.0, 2000.0)
    assert person.radius_mm == RADIUS_MM


def test_initial_velocity_points_at_goal_in_mm_per_s():
    person = build([WALKER]).people()[0]
    assert 800.0 <= person.velocity_x_mm_s <= 1400.0
    assert person.velocity_y_mm_s == pytest.approx(0.0)


def test_same_seed_same_poses_after_50_steps():
    assert run(build([WALKER, OTHER], seed=7), 50) == run(build([WALKER, OTHER], seed=7), 50)


def test_different_seed_different_poses():
    assert run(build([WALKER], seed=1), 50) != run(build([WALKER], seed=2), 50)


def test_person_gets_closer_to_goal():
    model = build([WALKER])
    run(model, 50)
    after = model.people()[0]
    assert abs(WALKER.goal_x_mm - after.x_mm) < abs(WALKER.goal_x_mm - WALKER.start_x_mm) - 3000.0


def test_one_step_advances_by_velocity_times_dt():
    model = build([WALKER])
    before = model.people()[0]
    model.step(DT_S)
    after = model.people()[0]
    assert after.x_mm - before.x_mm == pytest.approx(after.velocity_x_mm_s * DT_S)


def test_goal_drives_direction():
    north = PersonPlan("north", 0.0, 0.0, 0.0, 9000.0)
    person = run(build([north]), 10)[0]
    assert person.y_mm > 1000.0
    assert abs(person.x_mm) < 1.0


def test_walls_push_person_away():
    wall = np.array([[0.0, 2300.0, 10000.0, 2300.0]])
    near_wall = PersonPlan("near", 1000.0, 2000.0, 9000.0, 2000.0)
    free = run(build([near_wall]), 20)[0]
    walled = run(build([near_wall], walls=wall), 20)[0]
    assert walled.y_mm < free.y_mm


def test_group_members_stay_closer_than_loners():
    far_apart = [
        PersonPlan("a", 1000.0, 1000.0, 9000.0, 1000.0, group_id="pair"),
        PersonPlan("b", 1000.0, 4000.0, 9000.0, 4000.0, group_id="pair"),
    ]
    loners = [
        PersonPlan("a", 1000.0, 1000.0, 9000.0, 1000.0),
        PersonPlan("b", 1000.0, 4000.0, 9000.0, 4000.0),
    ]
    grouped = run(build(far_apart), 30)
    alone = run(build(loners), 30)
    assert abs(grouped[0].y_mm - grouped[1].y_mm) < abs(alone[0].y_mm - alone[1].y_mm)


def test_obstacle_poses_match_people():
    model = build([WALKER, OTHER])
    run(model, 5)
    obstacles = model.obstacle_poses()
    assert [(o.obstacle_id, o.x_mm, o.y_mm, o.shape) for o in obstacles] == [
        (p.person_id, p.x_mm, p.y_mm, CircleShape(p.radius_mm)) for p in model.people()
    ]


def test_person_at_goal_stays_put():
    stuck = PersonPlan("stuck", 500.0, 500.0, 500.0, 500.0)
    person = run(build([stuck]), 5)[0]
    assert (person.x_mm, person.y_mm) == (500.0, 500.0)


def test_no_people_is_allowed():
    model = build([])
    model.step(DT_S)
    assert model.people() == ()


def test_state_history_does_not_grow():
    model = build([WALKER])
    run(model, 20)
    assert len(model._crowd.peds.ped_states) == 0


def test_wall_shorter_than_sampling_step_still_repels():
    # pysocialforce samples int(length_m * 10) points per wall. A 29.6 mm wall gave
    # 0 points, and np.vstack then failed on the empty array.
    short_wall_mm = np.array([[5000.0, 3000.0, 5029.6, 3000.0], [5000.0, 4000.0, 7000.0, 4000.0]])
    model = build([WALKER], walls=short_wall_mm)
    run(model, 5)


def test_wall_of_one_sample_is_not_lost():
    # A 150 mm wall gave int(1.5) = 1 point, so its second end point was lost.
    wall_mm = np.array([[5000.0, 2000.0, 5150.0, 2000.0]])
    model = build([WALKER], walls=wall_mm)
    lines = model._crowd.get_obstacles()
    assert len(lines[0]) >= 2


def test_added_person_starts_at_plan_start_and_walks_to_goal():
    model = build([WALKER])
    run(model, 5)

    model.add(OTHER)
    added = model.people()[1]
    assert (added.person_id, added.x_mm, added.y_mm) == ("other", 1000.0, 6000.0)

    after = run(model, 30)[1]
    assert after.x_mm > OTHER.start_x_mm + 2000.0


def test_person_added_to_an_empty_crowd_walks():
    model = build([])

    model.add(WALKER)

    assert run(model, 10)[0].x_mm > WALKER.start_x_mm


def test_removed_person_leaves_the_others_where_they_are():
    model = build([WALKER, OTHER])
    run(model, 5)
    other_before = model.people()[1]

    model.remove("walker")

    assert model.people() == (other_before,)
    assert model.plan_of("walker") is None
    # Each row keeps its own speed cap, so the crowd still steps after the rows shift.
    assert run(model, 5)[0].x_mm > other_before.x_mm


def test_group_still_walks_after_a_person_before_it_leaves():
    # Group members are row indices. Without new indices the pair would point past the end.
    pair = [
        PersonPlan("a", 1000.0, 1000.0, 9000.0, 1000.0, group_id="pair"),
        PersonPlan("b", 1000.0, 2000.0, 9000.0, 2000.0, group_id="pair"),
    ]
    model = build([OTHER, *pair])

    model.remove("other")

    assert [person.person_id for person in run(model, 5)] == ["a", "b"]


def test_removing_an_unknown_person_fails():
    with pytest.raises(UnknownObstacleError):
        build([WALKER]).remove("nobody")


def test_added_walls_push_person_away_and_can_be_taken_back():
    wall = np.array([[0.0, 2300.0, 10000.0, 2300.0]])
    free = run(build([WALKER]), 20)[0]
    walled_model = build([WALKER])

    walled_model.set_added_walls(wall)
    walled = run(walled_model, 20)[0]
    cleared_model = build([WALKER])
    cleared_model.set_added_walls(wall)
    cleared_model.set_added_walls(NO_WALLS)

    assert walled.y_mm < free.y_mm
    assert run(cleared_model, 20)[0] == free


def goal_of(model, index):
    return tuple(model._crowd.peds.goal()[index] * 1000.0)


def test_wanderer_keeps_walking_to_new_goals_inside_the_room():
    model = build([WANDERER], walls=ROOM_WALLS)
    walked_mm = 0.0
    previous = model.people()[0]

    for _ in range(600):
        person = run(model, 1)[0]
        walked_mm += np.hypot(person.x_mm - previous.x_mm, person.y_mm - previous.y_mm)
        previous = person
        assert 0.0 < person.x_mm < ROOM_SIDE_MM
        assert 0.0 < person.y_mm < ROOM_SIDE_MM

    # One goal is at most MAX_LEG_MM away, so a longer walk needs new goals.
    assert walked_mm > 2 * MAX_LEG_MM


def test_wanderer_starts_toward_its_first_goal_at_walking_speed():
    person = build([WANDERER], walls=ROOM_WALLS).people()[0]

    assert 800.0 <= np.hypot(person.velocity_x_mm_s, person.velocity_y_mm_s) <= 1400.0


def test_wanderer_that_is_held_up_picks_a_new_goal():
    model = build([WANDERER], walls=ROOM_WALLS)
    # A ring of walls around the goal: the wanderer can never arrive.
    goal_x_mm, goal_y_mm = goal_of(model, 0)
    ring = np.array(
        [
            [goal_x_mm - 600.0, goal_y_mm - 600.0, goal_x_mm + 600.0, goal_y_mm - 600.0],
            [goal_x_mm + 600.0, goal_y_mm - 600.0, goal_x_mm + 600.0, goal_y_mm + 600.0],
            [goal_x_mm + 600.0, goal_y_mm + 600.0, goal_x_mm - 600.0, goal_y_mm + 600.0],
            [goal_x_mm - 600.0, goal_y_mm + 600.0, goal_x_mm - 600.0, goal_y_mm - 600.0],
        ]
    )
    model.set_added_walls(ring)

    run(model, round((LEG_TIME_LIMIT_S - 1.0) / DT_S))
    assert goal_of(model, 0) == pytest.approx((goal_x_mm, goal_y_mm))
    run(model, round(2.0 / DT_S))
    assert goal_of(model, 0) != pytest.approx((goal_x_mm, goal_y_mm))


def test_wanderer_with_no_room_to_walk_stands_still():
    closet = np.array(
        [[0.0, 0.0, 1200.0, 0.0], [1200.0, 0.0, 1200.0, 1200.0], [1200.0, 1200.0, 0.0, 1200.0]]
    )
    stuck = PersonPlan("stuck", 600.0, 600.0)
    model = build([stuck], walls=np.vstack((closet, [[0.0, 1200.0, 0.0, 0.0]])))

    person = run(model, 20)[0]

    assert (person.x_mm, person.y_mm) == (600.0, 600.0)
    assert (person.velocity_x_mm_s, person.velocity_y_mm_s) == (0.0, 0.0)


def test_same_seed_gives_the_same_wander():
    first = run(build([WANDERER, WALKER], seed=5, walls=ROOM_WALLS), 300)
    second = run(build([WANDERER, WALKER], seed=5, walls=ROOM_WALLS), 300)

    assert first == second


def test_removed_wanderer_can_be_added_again():
    model = build([WANDERER], walls=ROOM_WALLS)
    run(model, 5)

    model.remove("wanderer")
    model.add(WANDERER)

    # The leg time and goal of the first wanderer must not carry over to the new one.
    person = run(model, 20)[0]
    assert np.hypot(person.x_mm - WANDERER.start_x_mm, person.y_mm - WANDERER.start_y_mm) > 1000.0
