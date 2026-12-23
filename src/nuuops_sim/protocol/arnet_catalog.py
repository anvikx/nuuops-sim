from collections.abc import Callable, Collection

from nuuops_sim.protocol import arnet_commands
from nuuops_sim.protocol.arnet_catalog_entry import ArnetCatalogEntry
from nuuops_sim.protocol.arnet_packet import ArnetPacket
from nuuops_sim.protocol.arnet_payload_writer import ArnetPayloadWriter

GET_LOC_STATE = "getLocState"
UPDATE_NUMBERS = "updateNumbers"
LASER_CURRENT_SUFFIX = "Current"

_DRAWING_RETURNS = (
    "See getDrawingList for the information on how this drawing should be drawn, and the "
    "documentation in ArDrawingData for that information means."
)
_NO_ARGUMENTS = "none"
_RETURN_SINGLE = "RETURN_SINGLE"
_SENSOR_GROUP = "SensorInfo"

# Numbers and texts are those the robot listed on 2026-11-25. The robot lists about 1000
# requests; the sim lists only the ones it serves. Clients find a request by its name.
SERVED_ENTRIES = (
    ArnetCatalogEntry(
        number=433,
        name=GET_LOC_STATE,
        description="",
        arguments=_NO_ARGUMENTS,
        returns=(
            "ubyte: 0 == initialized (good), 1 == idle (probably mapping), 2 == uninitialized "
            "(lost), 3 == initializing (someone tried to localize, can't move until its done); "
            "ubyte2: locScore * 1000 (0 == lost, 1000 = perfect match)"
        ),
        group="NavigationInfo",
        flags=_RETURN_SINGLE,
    ),
    ArnetCatalogEntry(
        number=457,
        name=UPDATE_NUMBERS,
        description="",
        arguments=_NO_ARGUMENTS,
        returns=(
            "byte2: 10 * battery; byte4: x; byte4: y; byte2: th; byte2: transVel; byte2: rotVel, "
            "byte2: latVel, byte: temperature (deg c, -128 means unknown)"
        ),
        group="RobotInfo",
        flags=_RETURN_SINGLE,
    ),
    ArnetCatalogEntry(
        number=1253,
        name=f"Laser_2{LASER_CURRENT_SUFFIX}",
        description="",
        arguments=_NO_ARGUMENTS,
        returns=_DRAWING_RETURNS,
        group=_SENSOR_GROUP,
        flags=_RETURN_SINGLE,
    ),
    ArnetCatalogEntry(
        number=1255,
        name=f"Laser_1{LASER_CURRENT_SUFFIX}",
        description="",
        arguments=_NO_ARGUMENTS,
        returns=_DRAWING_RETURNS,
        group=_SENSOR_GROUP,
        flags=_RETURN_SINGLE,
    ),
)


class ArnetCatalog:
    """The requests a client can ask for, and the packets that list them after login."""

    def __init__(self, entries: tuple[ArnetCatalogEntry, ...] = SERVED_ENTRIES) -> None:
        names = [entry.name for entry in entries]
        numbers = [entry.number for entry in entries]
        if len(set(names)) != len(names) or len(set(numbers)) != len(numbers):
            # The NuuOps client refuses a catalog where a name or a number comes twice.
            msg = "each catalog name and each catalog number must be unique"
            raise ValueError(msg)
        self._entries = entries

    @classmethod
    def of_served_entries(cls, names: Collection[str]) -> "ArnetCatalog":
        """The robot entries with these names. A name the robot does not list is left out."""
        return cls(tuple(entry for entry in SERVED_ENTRIES if entry.name in names))

    @property
    def entries(self) -> tuple[ArnetCatalogEntry, ...]:
        return self._entries

    def packets(self) -> tuple[ArnetPacket, ...]:
        """The catalog as the robot sends it: names, arguments and returns, groups and flags."""
        return (
            self._list_packet(
                arnet_commands.SERVER_LIST,
                lambda entry: (entry.name, entry.description),
            ),
            self._list_packet(
                arnet_commands.SERVER_LIST_ARGUMENTS_AND_RETURNS,
                lambda entry: (entry.arguments, entry.returns),
            ),
            self._list_packet(
                arnet_commands.SERVER_LIST_GROUPS_AND_FLAGS,
                lambda entry: (entry.group, entry.flags),
            ),
            ArnetPacket(arnet_commands.SERVER_CATALOG_END),
        )

    def _list_packet(
        self, command: int, texts_of: Callable[[ArnetCatalogEntry], tuple[str, str]]
    ) -> ArnetPacket:
        writer = ArnetPayloadWriter()
        writer.u16(len(self._entries))
        for entry in self._entries:
            writer.u16(entry.number)
            for text in texts_of(entry):
                writer.text(text)
        return ArnetPacket(command, writer.to_bytes())
