import numpy as np

from nuuops_sim.model import LaserScan, LaserSpec
from nuuops_sim.port import SimEnginePort
from nuuops_sim.service.laser_noise_model import LaserNoiseModel

# A float sum of ticks such as 0.1 + 0.1 + 0.1 can land just under the scan period.
PERIOD_TOLERANCE_S = 1e-9


class LaserSensor:
    """One laser: true ranges from the engine plus noise, sampled at its own rate."""

    def __init__(
        self,
        spec: LaserSpec,
        engine: SimEnginePort,
        noise: LaserNoiseModel,
    ) -> None:
        self._spec = spec
        self._engine = engine
        self._noise = noise
        self._scan_period_s = 1.0 / spec.scan_rate_hz
        self._seconds_since_scan_s = 0.0
        self._latest_scan: LaserScan | None = None
        half_fov_deg = spec.fov_deg / 2.0
        # Same layout as the IR-SIM lidar: first to last beam inclusive, around the mount.
        self._beam_angles_deg = (
            np.linspace(-half_fov_deg, half_fov_deg, spec.beam_count) + spec.mount_heading_deg
        )

    @property
    def laser_name(self) -> str:
        return self._spec.name

    def step(self, dt_s: float, stamp_us: int) -> None:
        self._seconds_since_scan_s += dt_s
        if self._seconds_since_scan_s + PERIOD_TOLERANCE_S < self._scan_period_s:
            return

        # ponytail: at most one scan per call, so the ceiling is one scan per tick (10 Hz
        # at 100 ms ticks). A faster laser is under-sampled. Add a scan-per-sub-step loop
        # if a 25 Hz laser must be modelled. The carry-over keeps slower rates exact.
        self._seconds_since_scan_s = max(0.0, self._seconds_since_scan_s - self._scan_period_s)
        true_ranges_mm = self._engine.cast_rays(self._spec)
        measured_mm = self._noise.measure(true_ranges_mm, self._spec.max_range_mm)
        self._latest_scan = LaserScan(self._spec.name, stamp_us, self._beam_angles_deg, measured_mm)

    def latest_scan(self) -> LaserScan:
        # Fail closed: a fabricated empty scan would look like a blind sensor, not a missing one.
        if self._latest_scan is None:
            msg = f"laser {self._spec.name} has no scan yet"
            raise RuntimeError(msg)
        return self._latest_scan
