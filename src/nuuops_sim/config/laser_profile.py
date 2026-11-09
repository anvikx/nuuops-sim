from pydantic import BaseModel, Field

from nuuops_sim.config.positive_sourced_float import PositiveSourcedFloat
from nuuops_sim.config.positive_sourced_int import PositiveSourcedInt
from nuuops_sim.config.sourced_float import SourcedFloat
from nuuops_sim.config.strict_model_config import STRICT_MODEL_CONFIG
from nuuops_sim.model.laser_spec import LaserSpec


class LaserProfile(BaseModel):
    model_config = STRICT_MODEL_CONFIG

    name: str = Field(min_length=1)
    mount_x_mm: SourcedFloat
    mount_y_mm: SourcedFloat
    mount_heading_deg: SourcedFloat
    fov_deg: PositiveSourcedFloat
    beam_count: PositiveSourcedInt
    max_range_mm: PositiveSourcedFloat
    scan_rate_hz: PositiveSourcedFloat
    # Plain list: the map stores LaserIgnore as text and the resolver reads numbers only.
    ignored_sectors_deg: list[tuple[float, float]] = Field(default_factory=list)

    def to_laser_spec(self) -> LaserSpec:
        """Fails when any value is unknown, so a half known laser never reaches the engine."""
        return LaserSpec(
            name=self.name,
            mount_x_mm=self.mount_x_mm.require(f"lasers[{self.name}].mount_x_mm"),
            mount_y_mm=self.mount_y_mm.require(f"lasers[{self.name}].mount_y_mm"),
            mount_heading_deg=self.mount_heading_deg.require(
                f"lasers[{self.name}].mount_heading_deg"
            ),
            fov_deg=self.fov_deg.require(f"lasers[{self.name}].fov_deg"),
            beam_count=self.beam_count.require(f"lasers[{self.name}].beam_count"),
            max_range_mm=self.max_range_mm.require(f"lasers[{self.name}].max_range_mm"),
            scan_rate_hz=self.scan_rate_hz.require(f"lasers[{self.name}].scan_rate_hz"),
            ignored_sectors_deg=tuple(self.ignored_sectors_deg),
        )
