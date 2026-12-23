"""The request catalog: the served entries are exactly what the robot listed for those names."""

import json
from dataclasses import asdict
from pathlib import Path

import pytest

from nuuops_sim.protocol import (
    ArnetCatalog,
    ArnetCatalogEntry,
    ArnetPayloadReader,
    arnet_commands,
)
from nuuops_sim.protocol.arnet_catalog import SERVED_ENTRIES

# Four rows of the catalog the robot listed on 2026-11-25.
CAPTURED_ENTRIES_PATH = Path(__file__).parents[1] / "fixtures" / "arnet" / "catalog_entries.json"


def _read_list(payload: bytes) -> list[tuple[int, str, str]]:
    reader = ArnetPayloadReader(payload)
    rows = [(reader.u16(), reader.text(), reader.text()) for _ in range(reader.u16())]
    assert reader.remaining_byte_count == 0
    return rows


def test_served_entries_are_the_captured_robot_entries() -> None:
    captured = json.loads(CAPTURED_ENTRIES_PATH.read_text())

    assert [asdict(entry) for entry in SERVED_ENTRIES] == captured


def test_catalog_packets_come_in_the_robot_order() -> None:
    commands = [packet.command for packet in ArnetCatalog().packets()]

    assert commands == [
        arnet_commands.SERVER_LIST,
        arnet_commands.SERVER_LIST_ARGUMENTS_AND_RETURNS,
        arnet_commands.SERVER_LIST_GROUPS_AND_FLAGS,
        arnet_commands.SERVER_CATALOG_END,
    ]


def test_list_packet_gives_each_number_with_its_name() -> None:
    names_packet = ArnetCatalog().packets()[0]

    names_by_number = {number: name for number, name, _ in _read_list(names_packet.payload)}

    assert names_by_number == {
        433: "getLocState",
        457: "updateNumbers",
        1253: "Laser_2Current",
        1255: "Laser_1Current",
    }


def test_argument_and_group_packets_carry_the_entry_texts() -> None:
    _, arguments_packet, groups_packet, end_packet = ArnetCatalog().packets()

    arguments = _read_list(arguments_packet.payload)
    groups = _read_list(groups_packet.payload)

    assert arguments[1] == (457, "none", SERVED_ENTRIES[1].returns)
    assert groups[3] == (1255, "SensorInfo", "RETURN_SINGLE")
    assert end_packet.payload == b""


def test_name_listed_twice_is_refused_because_clients_find_requests_by_name() -> None:
    entry = SERVED_ENTRIES[0]
    twin = ArnetCatalogEntry(9000, entry.name, "", "none", "", "SensorInfo", "RETURN_SINGLE")

    with pytest.raises(ValueError, match="unique"):
        ArnetCatalog((entry, twin))
