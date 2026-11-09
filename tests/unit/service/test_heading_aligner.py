import pytest
from navigation_rig import RULES

from nuuops_sim.service.heading_aligner import HeadingAligner

ALIGNER = HeadingAligner(RULES)


@pytest.mark.parametrize(
    ("current_deg", "target_deg", "expected_deg"),
    [(0.0, 90.0, 90.0), (350.0, 10.0, 20.0), (10.0, 350.0, -20.0), (-170.0, 170.0, -20.0)],
)
def test_error_takes_the_short_way_round(current_deg, target_deg, expected_deg) -> None:
    assert ALIGNER.error_deg(current_deg, target_deg) == pytest.approx(expected_deg)


def test_turn_direction_follows_the_error_sign() -> None:
    assert ALIGNER.twist_for(30.0).angular_deg_s > 0.0
    assert ALIGNER.twist_for(-30.0).angular_deg_s < 0.0
    assert ALIGNER.twist_for(30.0).linear_mm_s == 0.0


def test_large_error_turns_at_the_turn_limit() -> None:
    assert ALIGNER.twist_for(170.0).angular_deg_s == RULES.max_turn_deg_s


def test_small_error_turns_slower_so_the_body_can_stop_on_it() -> None:
    far = ALIGNER.twist_for(90.0).angular_deg_s
    near = ALIGNER.twist_for(5.0).angular_deg_s

    assert 0.0 < near < far


def test_speed_never_needs_more_than_the_braking_distance() -> None:
    for gap_deg in (1.0, 5.0, 20.0, 60.0, 120.0):
        speed = ALIGNER.twist_for(gap_deg).angular_deg_s
        braking_deg = speed**2 / (2 * RULES.turn_deceleration_deg_s2)

        assert braking_deg <= gap_deg


def test_no_error_means_no_turn() -> None:
    assert ALIGNER.twist_for(0.0).angular_deg_s == 0.0
