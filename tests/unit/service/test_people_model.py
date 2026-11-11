import numpy as np
import pytest

from nuuops_sim.model import CircleShape, PersonPlan, UnknownObstacleError
from nuuops_sim.runtime.seed_source import SeedSource
from nuuops_sim.service import PeopleModel

DT_S = 0.1
RADIUS_MM = 200.0
NO_WALLS = np.empty((0, 4), dtype=np.float64)
WALKER = PersonPlan("walker", 1000.0, 2000.0, 9000.0, 2000.0)
OTHER = PersonPlan("other", 1000.0, 6000.0, 9000.0, 6000.0)


def build(plans, seed=1, walls=NO_WALLS):
    return PeopleModel(plans, walls, SeedSource(seed).random_for("people"), RADIUS_MM)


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


@pytest.mark.filterwarnings("ignore:invalid value:RuntimeWarning")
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
