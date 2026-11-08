import pytest

from nuuops_sim.model import wrap_deg


@pytest.mark.parametrize(
    ("raw", "expected"),
    [
        (0, 0),
        (180, 180),
        (-180, 180),
        (181, -179),
        (-181, 179),
        (360, 0),
        (720 + 90, 90),
        (-540, 180),
    ],
)
def test_wrap_range_is_half_open(raw, expected):
    assert wrap_deg(raw) == pytest.approx(expected)
