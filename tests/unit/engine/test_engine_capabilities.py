import pytest
from engine_helpers import CENTRE_LASER, SECOND_LASER, make_body, make_world

from nuuops_sim.engine import IRSimEngine
from nuuops_sim.model import EngineCapabilityError, Pose


def test_a_profile_with_too_many_lasers_fails_at_reset_with_a_clear_message():
    engine = IRSimEngine()
    capacity = engine.capabilities().max_laser_count
    lasers = tuple(CENTRE_LASER for _ in range(capacity + 1))

    with pytest.raises(EngineCapabilityError, match=f"supports {capacity} lasers, profile needs"):
        engine.reset(make_world(), make_body(*lasers), Pose(0.0, 0.0, 0.0))


def test_body_with_a_non_positive_number_is_rejected():
    with pytest.raises(ValueError, match="max_linear_velocity_mm_s"):
        make_body(SECOND_LASER).__class__(
            footprint_length_mm=1.0,
            footprint_width_mm=1.0,
            max_linear_velocity_mm_s=0.0,
            max_reverse_velocity_mm_s=1.0,
            max_angular_velocity_deg_s=1.0,
            linear_acceleration_mm_s2=1.0,
            angular_acceleration_deg_s2=1.0,
            linear_deceleration_mm_s2=1.0,
            angular_deceleration_deg_s2=1.0,
            emergency_deceleration_mm_s2=1.0,
            lasers=(),
        )
