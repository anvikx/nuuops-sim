import dataclasses

import pytest

from nuuops_sim.model import LaserSpec


def make(**overrides):
    defaults = {
        "name": "front",
        "mount_x_mm": 0,
        "mount_y_mm": 0,
        "mount_heading_deg": 0,
        "fov_deg": 270,
        "beam_count": 541,
        "max_range_mm": 25000,
        "scan_rate_hz": 25,
    }
    return LaserSpec(**(defaults | overrides))


def test_valid_spec_and_full_circle_allowed():
    assert make(fov_deg=360).fov_deg == 360


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("beam_count", 0),
        ("beam_count", -1),
        ("max_range_mm", 0),
        ("max_range_mm", -5),
        ("fov_deg", 0),
        ("fov_deg", 360.1),
        ("scan_rate_hz", 0),
    ],
)
def test_bad_values_rejected(field, value):
    with pytest.raises(ValueError, match=field):
        make(**{field: value})


def test_immutable():
    with pytest.raises(dataclasses.FrozenInstanceError):
        make().beam_count = 1
