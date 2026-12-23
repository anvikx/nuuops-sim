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
        self._blind_remaining_s = 0.0
        self._frozen_remaining_s = 0.0
        half_fov_deg = spec.fov_deg / 2.0
        # Same layout as the IR-SIM lidar: first to last beam inclusive, around the mount.
        self._beam_angles_deg = (
            np.linspace(-half_fov_deg, half_fov_deg, spec.beam_count) + spec.mount_heading_deg
        )

    @property
    def spec(self) -> LaserSpec:
        return self._spec

    @property
    def laser_name(self) -> str:
        return self._spec.name

    @property
    def is_blind(self) -> bool:
        return self._blind_remaining_s > PERIOD_TOLERANCE_S

    def blind(self, hold_s: float) -> None:
        if hold_s <= 0:
            msg = f"hold_s must be positive, got {hold_s}"
            raise ValueError(msg)
        self._blind_remaining_s = hold_s

    @property
    def is_frozen(self) -> bool:
        return self._frozen_remaining_s > PERIOD_TOLERANCE_S

    def freeze(self, hold_s: float) -> None:
        """Keep the last scan, with its stamp, for hold_s. The sensor still answers."""
        if hold_s <= 0:
            msg = f"hold_s must be positive, got {hold_s}"
            raise ValueError(msg)
        self._frozen_remaining_s = hold_s

    def step(self, dt_s: float, stamp_us: int) -> None:
        self._seconds_since_scan_s += dt_s
        if self._seconds_since_scan_s + PERIOD_TOLERANCE_S >= self._scan_period_s:
            self._scan_on_period(stamp_us)
        # Counted after the scan so a hold of N ticks blinds or freezes exactly N scans.
        self._blind_remaining_s = max(0.0, self._blind_remaining_s - dt_s)
        self._frozen_remaining_s = max(0.0, self._frozen_remaining_s - dt_s)

    def scan_now(self, stamp_us: int) -> None:
        """Scans outside the period, so navigation has data before the first step."""
        self._scan(stamp_us)

    def _scan_on_period(self, stamp_us: int) -> None:

        # At most one scan per call, so the ceiling is one scan per tick (10 Hz
        # at 100 ms ticks). A faster laser is under-sampled. Add a scan-per-sub-step loop
        # if a 25 Hz laser must be modelled. The carry-over keeps slower rates exact.
        self._seconds_since_scan_s = max(0.0, self._seconds_since_scan_s - self._scan_period_s)
        # A frozen laser keeps the scan object, so its readers see no new measurement.
        if self.is_frozen and self._latest_scan is not None:
            return

        self._scan(stamp_us)

    def _scan(self, stamp_us: int) -> None:
        true_ranges_mm = self._engine.cast_rays(self._spec)
        measured_mm = self._noise.measure(true_ranges_mm, self._spec.max_range_mm)
        if self.is_blind:
            measured_mm = np.full_like(measured_mm, self._spec.max_range_mm)
        self._latest_scan = LaserScan(self._spec.name, stamp_us, self._beam_angles_deg, measured_mm)

    def latest_scan(self) -> LaserScan:
        # Fail closed: a fabricated empty scan would look like a blind sensor, not a missing one.
        if self._latest_scan is None:
            msg = f"laser {self._spec.name} has no scan yet"
            raise RuntimeError(msg)
        return self._latest_scan
