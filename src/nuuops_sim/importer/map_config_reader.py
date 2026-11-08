from collections.abc import Mapping
from pathlib import Path
from types import MappingProxyType

from nuuops_sim.importer.map_fields import split_fields
from nuuops_sim.importer.map_format_error import MapFormatError

CONFIG_PARAM_PREFIX = "CustomInfo: ConfigParam "
FIRST_LINE_NUMBER = 1
NAME_KEY = "Name"
PARENT_KEY = "Parent"
VALUE_KEY = "Value"
KEY_VALUE_SEPARATOR = "="


def _key_value_fields(text: str, line_number: int) -> dict[str, str]:
    fields = split_fields(text.removeprefix(CONFIG_PARAM_PREFIX), line_number)
    pairs = (field.partition(KEY_VALUE_SEPARATOR) for field in fields)
    return {key: value for key, separator, value in pairs if separator}


class MapConfigReader:
    """Reads the MobilePlanner robot config that the map file stores as ConfigParam lines."""

    def read(self, path: Path) -> Mapping[tuple[str, str], str]:
        """Returns raw value text by (parent, name).

        Parameter names repeat under other parents (FrontClearance under Docking and under
        Path Planning Settings), so the name alone is not a key. The map repeats some lines
        verbatim (MaxSpeed three times). Same key with another value means the map is
        inconsistent, so the read fails instead of picking one.
        """
        text = path.read_text(encoding="utf-8", errors="replace")
        values: dict[tuple[str, str], str] = {}
        first_line_by_key: dict[tuple[str, str], int] = {}
        for line_number, row in enumerate(text.splitlines(), start=FIRST_LINE_NUMBER):
            if not row.startswith(CONFIG_PARAM_PREFIX):
                continue
            fields = _key_value_fields(row, line_number)
            if VALUE_KEY not in fields or not fields.get(NAME_KEY):
                continue
            key = (fields.get(PARENT_KEY, ""), fields[NAME_KEY])
            self._store(values, first_line_by_key, key, fields[VALUE_KEY], line_number)
        return MappingProxyType(values)

    def _store(
        self,
        values: dict[tuple[str, str], str],
        first_line_by_key: dict[tuple[str, str], int],
        key: tuple[str, str],
        value: str,
        line_number: int,
    ) -> None:
        if key in values and values[key] != value:
            parent, name = key
            reason = (
                f"{parent}/{name} is {value!r} but line {first_line_by_key[key]} says "
                f"{values[key]!r}"
            )
            raise MapFormatError(line_number, reason)
        values.setdefault(key, value)
        first_line_by_key.setdefault(key, line_number)
