import math

import pytest

from nuuops_sim.model import ManualPersonSpec

BODY_RADIUS_MM = 355.0


def test_foot_reach_is_half_the_longest_step_ahead_and_half_the_widest_spacing_aside():
    spec = ManualPersonSpec(BODY_RADIUS_MM)

    assert spec.foot_reach_mm == pytest.approx(math.hypot(225.0, 115.0))


def test_leg_outer_radius_is_that_of_the_largest_and_least_even_leg():
    spec = ManualPersonSpec(BODY_RADIUS_MM)

    assert spec.leg_outer_radius_mm == pytest.approx(85.0 * 1.08 * 1.08)


@pytest.mark.parametrize(
    "field",
    [
        "body_radius_mm",
        "contact_radius_mm",
        "leg_length_mm",
        "leg_width_mm",
        "leg_spacing_mm",
        "step_length_mm",
        "min_foot_gap_mm",
        "walking_speed_mm_s",
    ],
)
def test_a_size_that_is_not_positive_is_rejected(field):
    sizes = {"body_radius_mm": BODY_RADIUS_MM, field: 0.0}

    with pytest.raises(ValueError, match=field):
        ManualPersonSpec(**sizes)


def test_a_leg_that_would_reach_out_of_the_body_circle_is_rejected():
    # Only the body circle is checked against walls. A leg outside it could stand in a wall.
    with pytest.raises(ValueError, match="inside the body circle"):
        ManualPersonSpec(BODY_RADIUS_MM, step_length_mm=380.0)


@pytest.mark.parametrize(
    ("field", "variation"),
    [
        ("leg_size_variation", 1.0),
        ("leg_unevenness", 1.0),
        ("leg_spacing_variation_mm", 210.0),
        ("step_length_variation_mm", 370.0),
        ("step_length_variation_mm", -1.0),
    ],
)
def test_a_variation_that_could_give_a_size_of_zero_is_rejected(field, variation):
    with pytest.raises(ValueError, match=field):
        ManualPersonSpec(BODY_RADIUS_MM, **{field: variation})


def test_a_spacing_below_two_foot_gaps_is_rejected():
    # On a stop a foot could stand too near both places, and the feet could never settle.
    with pytest.raises(ValueError, match="two times min_foot_gap_mm"):
        ManualPersonSpec(BODY_RADIUS_MM, leg_spacing_mm=200.0)
