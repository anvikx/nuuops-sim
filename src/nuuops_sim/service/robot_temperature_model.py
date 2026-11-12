import math


class RobotTemperatureModel:
    """Robot temperature in deg C, for the ARCL status Temperature field.

    A first order lag toward a target that rises in a straight line with the drive load:
    idle at standstill, idle + drive_rise_deg_c at max speed. Example with rise 8 and a 600 s
    time constant: 10 min at full speed warms 34 to about 39, and 10 min parked cools it back
    to about 36. Charging does not heat it, no robot reading shows a charge effect yet.
    """

    def __init__(
        self,
        idle_deg_c: float,
        drive_rise_deg_c: float,
        time_constant_s: float,
        max_linear_velocity_mm_s: float,
    ) -> None:
        if drive_rise_deg_c < 0 or time_constant_s <= 0 or max_linear_velocity_mm_s <= 0:
            msg = (
                "drive_rise_deg_c must be non negative, time_constant_s and "
                "max_linear_velocity_mm_s must be positive"
            )
            raise ValueError(msg)
        self._idle_deg_c = idle_deg_c
        self._drive_rise_deg_c = drive_rise_deg_c
        self._time_constant_s = time_constant_s
        self._max_linear_velocity_mm_s = max_linear_velocity_mm_s
        self._temperature_deg_c = idle_deg_c

    @property
    def temperature_deg_c(self) -> float:
        return self._temperature_deg_c

    def step(self, dt_s: float, linear_speed_mm_s: float) -> None:
        """Reverse driving loads the motors as forward driving does, so the sign is dropped."""
        load = min(1.0, abs(linear_speed_mm_s) / self._max_linear_velocity_mm_s)
        target_deg_c = self._idle_deg_c + self._drive_rise_deg_c * load

        # The exact lag solution for a held target, so a long tick cannot overshoot.
        share = 1.0 - math.exp(-dt_s / self._time_constant_s)
        self._temperature_deg_c += (target_deg_c - self._temperature_deg_c) * share
