from dataclasses import fields, replace

from numpy.random import Generator  # noqa: TID251 (type only, the stream is injected)

from nuuops_sim.model.environment_measure import EnvironmentMeasure
from nuuops_sim.model.environment_reading import EnvironmentReading
from nuuops_sim.model.environment_zone import EnvironmentZone
from nuuops_sim.model.pose import Pose

# All numbers assumed: no recorded Nuusku data set is loaded yet. VOC index 100 is the
# Sensirion baseline for clean air.
ASSUMED_NORMAL_LEVELS = EnvironmentReading(
    co2_ppm=650.0,
    temperature_deg_c=21.5,
    relative_humidity_percent=35.0,
    voc_index=100.0,
    sound_level_dba=45.0,
)
ASSUMED_NOISE_STD = EnvironmentReading(
    co2_ppm=15.0,
    temperature_deg_c=0.1,
    relative_humidity_percent=0.5,
    voc_index=3.0,
    sound_level_dba=1.5,
)
DEFAULT_ZONE_NAME = "default"
MAX_RELATIVE_HUMIDITY_PERCENT = 100.0
UNBOUNDED_AREA_MM = 1.0e12


def default_zone(normal_levels: EnvironmentReading = ASSUMED_NORMAL_LEVELS) -> EnvironmentZone:
    """The map has no zones, so one zone covers every pose."""
    return EnvironmentZone(
        DEFAULT_ZONE_NAME,
        -UNBOUNDED_AREA_MM,
        -UNBOUNDED_AREA_MM,
        UNBOUNDED_AREA_MM,
        UNBOUNDED_AREA_MM,
        normal_levels,
    )


class EnvironmentModel:
    """Air and sound values at the robot pose: zone normal level plus Gaussian noise.

    The sensors ride on the robot, so the zone comes from the pose. Faults hold a value or
    stop the writes for a time counted in step(), so no wall clock is needed.
    """

    def __init__(
        self,
        random_stream: Generator,
        zones: tuple[EnvironmentZone, ...] = (),
        fallback_zone: EnvironmentZone | None = None,
        noise_std: EnvironmentReading = ASSUMED_NOISE_STD,
    ) -> None:
        self._random_stream = random_stream
        self._zones = zones
        self._fallback_zone = fallback_zone or default_zone()
        self._noise_std = noise_std
        self._overrides: dict[EnvironmentMeasure, tuple[float, float]] = {}
        self._write_stop_remaining_s = 0.0

    @property
    def is_write_stopped(self) -> bool:
        return self._write_stop_remaining_s > 0.0

    def zone_at(self, pose: Pose) -> EnvironmentZone:
        for zone in self._zones:
            if zone.contains(pose.x_mm, pose.y_mm):
                return zone
        return self._fallback_zone

    def read(self, pose: Pose) -> EnvironmentReading:
        normal = self.zone_at(pose).normal_levels
        # Draw for every field, even an overridden one, so a fault does not shift the
        # noise of later readings.
        values = {
            field.name: getattr(normal, field.name)
            + self._random_stream.normal(0.0, getattr(self._noise_std, field.name))
            for field in fields(EnvironmentReading)
        }
        values.update({measure.value: held for measure, (held, _) in self._overrides.items()})
        return self._clamped(EnvironmentReading(**values))

    def override_value(self, measure: EnvironmentMeasure, value: float, hold_s: float) -> None:
        self._overrides[measure] = (value, hold_s)

    def stop_writes(self, hold_s: float) -> None:
        self._write_stop_remaining_s = hold_s

    def release(self) -> None:
        self._overrides.clear()
        self._write_stop_remaining_s = 0.0

    def step(self, dt_s: float) -> None:
        self._write_stop_remaining_s = max(0.0, self._write_stop_remaining_s - dt_s)
        self._overrides = {
            measure: (value, remaining_s - dt_s)
            for measure, (value, remaining_s) in self._overrides.items()
            if remaining_s - dt_s > 0.0
        }

    @staticmethod
    def _clamped(reading: EnvironmentReading) -> EnvironmentReading:
        # A noisy draw must not give a negative ppm or a humidity above 100 percent.
        return replace(
            reading,
            co2_ppm=max(0.0, reading.co2_ppm),
            voc_index=max(0.0, reading.voc_index),
            sound_level_dba=max(0.0, reading.sound_level_dba),
            relative_humidity_percent=min(
                MAX_RELATIVE_HUMIDITY_PERCENT, max(0.0, reading.relative_humidity_percent)
            ),
        )
