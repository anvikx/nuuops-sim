import pytest

from nuuops_sim.service import StoppingDistanceModel

MODEL = StoppingDistanceModel(100.0, 50.0, 100.0, 300.0, 800.0, 300.0)


@pytest.mark.parametrize(
    ("speed_mm_s", "expected_mm"),
    [
        (0.0, 150.0),
        (300.0, 100.0 + 50.0 + 150.0),
        (550.0, 100.0 + 75.0 + 550.0**2 / 600.0),
        (800.0, 100.0 + 100.0 + 800.0**2 / 600.0),
        (1000.0, 100.0 + 100.0 + 1000.0**2 / 600.0),
    ],
)
def test_stopping_distance_interpolates_padding(speed_mm_s, expected_mm):
    assert MODEL.stopping_distance_mm(speed_mm_s) == pytest.approx(expected_mm)


@pytest.mark.parametrize("speed_mm_s", [100.0, 300.0, 450.0, 800.0, 950.0])
def test_max_speed_inverts_stopping_distance(speed_mm_s):
    gap_mm = MODEL.stopping_distance_mm(speed_mm_s)
    assert MODEL.max_speed_mm_s(gap_mm) == pytest.approx(speed_mm_s)


def test_no_speed_fits_inside_standing_distance():
    assert MODEL.max_speed_mm_s(149.0) == 0.0


@pytest.mark.parametrize(
    "bad_args",
    [
        (-1.0, 50.0, 100.0, 300.0, 800.0, 300.0),
        (100.0, 50.0, 40.0, 300.0, 800.0, 300.0),
        (100.0, 50.0, 100.0, 800.0, 300.0, 300.0),
        (100.0, 50.0, 100.0, 300.0, 800.0, 0.0),
    ],
)
def test_bad_parameters_are_rejected(bad_args):
    with pytest.raises(ValueError, match="must"):
        StoppingDistanceModel(*bad_args)
