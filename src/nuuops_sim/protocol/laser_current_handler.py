from nuuops_sim.port.range_device_port import RangeDevicePort
from nuuops_sim.protocol.arnet_catalog import LASER_CURRENT_SUFFIX
from nuuops_sim.protocol.arnet_payload_writer import ArnetPayloadWriter


class LaserCurrentHandler:
    """Answers `<device>Current`: u32 point count, then i32 x and i32 y per point, in map mm.

    A scan with no points gives a count of 0 and no more bytes (assumed, no such robot reply
    is logged).
    """

    def __init__(self, range_devices: RangeDevicePort, device_name: str) -> None:
        self._range_devices = range_devices
        self._device_name = device_name

    @property
    def name(self) -> str:
        return f"{self._device_name}{LASER_CURRENT_SUFFIX}"

    def reply_payload(self) -> bytes:
        points_mm = self._range_devices.current_points(self._device_name).points_mm
        writer = ArnetPayloadWriter()
        writer.u32(len(points_mm))
        # "<i4" is little endian i32. Rows are (x, y), so the row order is the wire order.
        writer.raw(points_mm.astype("<i4").tobytes())
        return writer.to_bytes()
