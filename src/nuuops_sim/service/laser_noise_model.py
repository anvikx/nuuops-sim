import numpy as np
from numpy.random import Generator  # noqa: TID251 (type only, the stream is injected)
from numpy.typing import NDArray

NO_RANGE_STEP_MM = 0.0


class LaserNoiseModel:
    """Turns true ranges into measured ranges: Gaussian noise on hits, random dropout.

    With a range step, a hit is then rounded to a whole number of steps, as a sensor
    that reports in fixed units does. No step keeps the continuous value.

    Separate from LaserSensor so a later blind laser fault can replace or wrap it.
    A dropped beam reports max range, the same value as a beam with no hit.
    """

    def __init__(
        self,
        range_noise_std_mm: float,
        dropout_ratio: float,
        random_stream: Generator,
        *,
        range_step_mm: float = NO_RANGE_STEP_MM,
    ) -> None:
        if range_noise_std_mm < 0:
            msg = f"range_noise_std_mm must be >= 0, got {range_noise_std_mm}"
            raise ValueError(msg)
        if not 0 <= dropout_ratio < 1:
            msg = f"dropout_ratio must be in [0, 1), got {dropout_ratio}"
            raise ValueError(msg)
        if range_step_mm < 0:
            msg = f"range_step_mm must be >= 0, got {range_step_mm}"
            raise ValueError(msg)
        self._range_noise_std_mm = range_noise_std_mm
        self._range_step_mm = range_step_mm
        self._dropout_ratio = dropout_ratio
        self._random_stream = random_stream

    def measure(
        self,
        true_ranges_mm: NDArray[np.float64],
        max_range_mm: float,
    ) -> NDArray[np.float64]:
        # Draw for every beam, hit or not, so the stream use per scan does not depend on
        # the scene. A scene change then cannot shift the noise of later scans.
        noise_mm = self._random_stream.normal(0.0, self._range_noise_std_mm, true_ranges_mm.shape)
        is_dropped = self._random_stream.random(true_ranges_mm.shape) < self._dropout_ratio
        has_hit = true_ranges_mm < max_range_mm
        noisy_mm = np.where(has_hit, self._in_steps(true_ranges_mm + noise_mm), max_range_mm)
        measured_mm = np.where(is_dropped, max_range_mm, noisy_mm)
        return np.clip(measured_mm, 0.0, max_range_mm).astype(np.float64)

    def _in_steps(self, ranges_mm: NDArray[np.float64]) -> NDArray[np.float64]:
        if self._range_step_mm == NO_RANGE_STEP_MM:
            return ranges_mm
        return np.round(ranges_mm / self._range_step_mm) * self._range_step_mm
