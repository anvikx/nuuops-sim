from dataclasses import dataclass

MAX_FOV_DEG = 360.0


@dataclass(frozen=True, slots=True)
class LaserSpec:
    name: str
    mount_x_mm: float
    mount_y_mm: float
    mount_heading_deg: float
    fov_deg: float
    beam_count: int
    max_range_mm: float
    scan_rate_hz: float
    # (start_deg, end_deg) in the laser frame, from the map LaserIgnore. End order is free.
    ignored_sectors_deg: tuple[tuple[float, float], ...] = ()

    def __post_init__(self) -> None:
        if self.beam_count <= 0:
            msg = f"beam_count must be positive, got {self.beam_count}"
            raise ValueError(msg)
        if self.max_range_mm <= 0:
            msg = f"max_range_mm must be positive, got {self.max_range_mm}"
            raise ValueError(msg)
        if not 0 < self.fov_deg <= MAX_FOV_DEG:
            msg = f"fov_deg must be in (0, {MAX_FOV_DEG}], got {self.fov_deg}"
            raise ValueError(msg)
        if self.scan_rate_hz <= 0:
            msg = f"scan_rate_hz must be positive, got {self.scan_rate_hz}"
            raise ValueError(msg)
