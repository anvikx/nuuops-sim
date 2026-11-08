HALF_TURN_DEG = 180.0
FULL_TURN_DEG = 360.0


def wrap_deg(angle_deg: float) -> float:
    """Wraps an angle into (-180, 180]."""
    # Mirrored modulo keeps the +180 end inclusive, a plain modulo would give -180.
    return HALF_TURN_DEG - ((HALF_TURN_DEG - angle_deg) % FULL_TURN_DEG)
