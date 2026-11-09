from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class EnvironmentReading:
    """Fields match what NuuOps reads: GMW87 and SEN5X_SCD41 air values, SP22 sound."""

    co2_ppm: float
    temperature_deg_c: float
    relative_humidity_percent: float
    voc_index: float
    sound_level_dba: float
