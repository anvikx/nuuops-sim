import math

import pytest

from nuuops_sim.model import ManualPersonSpec

BODY_RADIUS_MM = 250.0


def test_defaults_are_the_follow_me_fixture_values():
    spec = ManualPersonSpec(BODY_RADIUS_MM)

    assert spec.leg_radius_mm == 55.0
    assert spec.leg_spacing_mm == 240.0
    assert spec.step_length_mm == 300.0
    assert spec.walking_speed_mm_s == 400.0


def test_foot_reach_is_half_a_step_ahead_and_half_the_spacing_aside():
    spec = ManualPersonSpec(BODY_RADIUS_MM)

    assert spec.foot_reach_mm == pytest.approx(math.hypot(150.0, 120.0))


@pytest.mark.parametrize(
    "field",
    ["body_radius_mm", "leg_radius_mm", "leg_spacing_mm", "step_length_mm", "walking_speed_mm_s"],
)
def test_a_size_that_is_not_positive_is_rejected(field):
    sizes = {"body_radius_mm": BODY_RADIUS_MM, field: 0.0}

    with pytest.raises(ValueError, match=field):
        ManualPersonSpec(**sizes)


def test_a_leg_that_would_reach_out_of_the_body_circle_is_rejected():
    # Only the body circle is checked against walls. A leg outside it could stand in a wall.
    with pytest.raises(ValueError, match="inside the body circle"):
        ManualPersonSpec(BODY_RADIUS_MM, step_length_mm=320.0)


def test_legs_that_overlap_when_standing_are_rejected():
    with pytest.raises(ValueError, match="apart"):
        ManualPersonSpec(BODY_RADIUS_MM, leg_radius_mm=55.0, leg_spacing_mm=100.0)
