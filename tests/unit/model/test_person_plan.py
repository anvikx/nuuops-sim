import pytest

from nuuops_sim.model import PersonPlan


def test_plan_without_a_goal_has_no_goal_point():
    assert PersonPlan("w", 1000.0, 2000.0).goal_mm is None
    assert PersonPlan("w", 1000.0, 2000.0, 3000.0, 4000.0).goal_mm == (3000.0, 4000.0)


@pytest.mark.parametrize(("goal_x_mm", "goal_y_mm"), [(3000.0, None), (None, 4000.0)])
def test_half_a_goal_is_rejected(goal_x_mm, goal_y_mm):
    with pytest.raises(ValueError, match="goal_x_mm and goal_y_mm"):
        PersonPlan("w", 1000.0, 2000.0, goal_x_mm, goal_y_mm)


def test_wandering_person_in_a_group_is_rejected():
    # Each wanderer picks its own goals, so the group would only pull its members apart.
    with pytest.raises(ValueError, match="wander"):
        PersonPlan("w", 1000.0, 2000.0, group_id="pair")
