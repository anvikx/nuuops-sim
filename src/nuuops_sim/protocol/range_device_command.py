"""rangeDeviceGetCurrent <deviceName>: the current scan of one laser, in map mm."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class RangeDeviceCommand:
    command_text: str
    device_name: str
