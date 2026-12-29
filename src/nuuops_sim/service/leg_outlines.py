import math

import numpy as np
from numpy.random import Generator  # noqa: TID251 (type only, the stream is injected)
from numpy.typing import NDArray

from nuuops_sim.model import ManualPersonSpec, OutlineShape

OUTLINE_POINT_COUNT = 36
# Waves around the leg. One wave only moves the outline and two waves only change the oval,
# so the unevenness starts at three. More than five would be finer than the beam spacing.
UNEVEN_WAVE_COUNTS = (3, 4, 5)
OUTLINES_PER_LEG = 4


class LegOutlines:
    """The outlines of one leg: one size, and a few versions of its uneven edge.

    A person shows another version of a leg at each step, because cloth and muscle move.
    The versions are made once, because a new shape costs the engine a new object.
    """

    def __init__(self, spec: ManualPersonSpec, random_stream: Generator) -> None:
        directions_rad = np.linspace(0.0, 2.0 * math.pi, OUTLINE_POINT_COUNT, endpoint=False)
        size_ratio = 1.0 + random_stream.uniform(-spec.leg_size_variation, spec.leg_size_variation)
        oval_radii_mm = size_ratio * _oval_radii_mm(
            directions_rad, spec.leg_length_mm / 2.0, spec.leg_width_mm / 2.0
        )
        self._versions = tuple(
            OutlineShape(
                tuple(
                    (
                        oval_radii_mm
                        * (1.0 + spec.leg_unevenness * _waves(directions_rad, random_stream))
                    ).tolist()
                )
            )
            for _ in range(OUTLINES_PER_LEG)
        )

    def for_step(self, step_count: int) -> OutlineShape:
        return self._versions[step_count % OUTLINES_PER_LEG]


def _oval_radii_mm(
    directions_rad: NDArray[np.float64], half_length_mm: float, half_width_mm: float
) -> NDArray[np.float64]:
    return (half_length_mm * half_width_mm) / np.hypot(
        half_width_mm * np.cos(directions_rad), half_length_mm * np.sin(directions_rad)
    )


def _waves(directions_rad: NDArray[np.float64], random_stream: Generator) -> NDArray[np.float64]:
    """Sum of a few waves with random phases. Its largest value, up or down, is 1."""
    waves = np.zeros_like(directions_rad)
    for wave_count in UNEVEN_WAVE_COUNTS:
        phase_rad = random_stream.uniform(0.0, 2.0 * math.pi)
        waves += np.cos(wave_count * directions_rad + phase_rad)
    largest_wave = float(np.abs(waves).max())
    return waves / largest_wave
