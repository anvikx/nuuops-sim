from enum import StrEnum


class EnvironmentMeasure(StrEnum):
    """Value is the EnvironmentReading field name, so a fault can target one field."""

    CO2_PPM = "co2_ppm"
    TEMPERATURE_DEG_C = "temperature_deg_c"
    RELATIVE_HUMIDITY_PERCENT = "relative_humidity_percent"
    VOC_INDEX = "voc_index"
    SOUND_LEVEL_DBA = "sound_level_dba"
