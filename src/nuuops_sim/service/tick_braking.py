import math


def tick_braking_speed(room: float, deceleration: float, dt_s: float) -> float:
    """Highest speed that drives one more tick and still stops inside room.

    The command acts for a full tick before the next one can brake, so the plain braking
    curve sqrt(2 a d) overshoots by up to one tick of travel. This solves
    v dt + v^2 / 2a = room for v. Units follow the arguments: mm or degrees.
    """
    if math.isinf(room):
        return math.inf

    root = math.sqrt(dt_s * dt_s + 2.0 * max(0.0, room) / deceleration)
    return deceleration * (root - dt_s)
