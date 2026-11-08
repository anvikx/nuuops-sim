import math


class StoppingDistanceModel:
    """Distance the robot keeps to an obstacle at a given speed.

    stopping distance = front clearance + front padding(speed) + speed^2 / (2 * deceleration).
    Padding grows linearly from the slow-speed value to the fast-speed value and is flat
    outside that speed range (the ARAM FrontClearance and FrontPadding settings).
    """

    def __init__(
        self,
        front_clearance_mm: float,
        front_padding_at_slow_speed_mm: float,
        front_padding_at_fast_speed_mm: float,
        slow_speed_mm_s: float,
        fast_speed_mm_s: float,
        linear_deceleration_mm_s2: float,
    ) -> None:
        if min(front_clearance_mm, front_padding_at_slow_speed_mm) < 0:
            msg = "front_clearance_mm and front_padding_at_slow_speed_mm must be >= 0"
            raise ValueError(msg)
        if front_padding_at_fast_speed_mm < front_padding_at_slow_speed_mm:
            msg = "front_padding_at_fast_speed_mm must not be below the slow speed padding"
            raise ValueError(msg)
        if not 0 < slow_speed_mm_s < fast_speed_mm_s:
            msg = "speeds must satisfy 0 < slow_speed_mm_s < fast_speed_mm_s"
            raise ValueError(msg)
        if linear_deceleration_mm_s2 <= 0:
            msg = "linear_deceleration_mm_s2 must be positive"
            raise ValueError(msg)
        self._front_clearance_mm = front_clearance_mm
        self._padding_slow_mm = front_padding_at_slow_speed_mm
        self._padding_fast_mm = front_padding_at_fast_speed_mm
        self._slow_speed_mm_s = slow_speed_mm_s
        self._fast_speed_mm_s = fast_speed_mm_s
        self._deceleration_mm_s2 = linear_deceleration_mm_s2
        self._padding_per_speed_s = (
            front_padding_at_fast_speed_mm - front_padding_at_slow_speed_mm
        ) / (fast_speed_mm_s - slow_speed_mm_s)

    @property
    def linear_deceleration_mm_s2(self) -> float:
        return self._deceleration_mm_s2

    def stopping_distance_mm(self, speed_mm_s: float) -> float:
        braking_mm = speed_mm_s**2 / (2.0 * self._deceleration_mm_s2)
        return self._front_clearance_mm + self._padding_mm(speed_mm_s) + braking_mm

    def max_speed_mm_s(self, gap_mm: float) -> float:
        """Highest speed whose stopping distance fits in gap_mm, 0 when standing is too close."""
        if gap_mm <= self.stopping_distance_mm(0.0):
            return 0.0
        if gap_mm <= self.stopping_distance_mm(self._slow_speed_mm_s):
            return self._speed_with_flat_padding(gap_mm, self._padding_slow_mm)
        if gap_mm >= self.stopping_distance_mm(self._fast_speed_mm_s):
            return self._speed_with_flat_padding(gap_mm, self._padding_fast_mm)
        return self._speed_in_padding_ramp(gap_mm)

    def _padding_mm(self, speed_mm_s: float) -> float:
        clamped_mm_s = min(max(speed_mm_s, self._slow_speed_mm_s), self._fast_speed_mm_s)
        return self._padding_slow_mm + self._padding_per_speed_s * (
            clamped_mm_s - self._slow_speed_mm_s
        )

    def _speed_with_flat_padding(self, gap_mm: float, padding_mm: float) -> float:
        free_mm = gap_mm - self._front_clearance_mm - padding_mm
        return math.sqrt(2.0 * self._deceleration_mm_s2 * max(0.0, free_mm))

    def _speed_in_padding_ramp(self, gap_mm: float) -> float:
        # Solves v^2 / (2a) + k v + (clearance + padding_slow - k slow - gap) = 0 for v > 0.
        slope = self._padding_per_speed_s
        constant_mm = (
            self._front_clearance_mm
            + self._padding_slow_mm
            - slope * self._slow_speed_mm_s
            - gap_mm
        )
        half_inverse = 1.0 / (2.0 * self._deceleration_mm_s2)
        discriminant = slope**2 - 4.0 * half_inverse * constant_mm
        return (-slope + math.sqrt(discriminant)) / (2.0 * half_inverse)
