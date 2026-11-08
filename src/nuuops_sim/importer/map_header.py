from dataclasses import dataclass

from nuuops_sim.importer.map_fields import NumberedLine, to_float, to_int
from nuuops_sim.importer.map_format_error import MapFormatError

MIN_POS_KEY = "MinPos"
MAX_POS_KEY = "MaxPos"
NUM_POINTS_KEY = "NumPoints"
NUM_LINES_KEY = "NumLines"
KEY_SEPARATOR = ": "
FIRST_LINE_NUMBER = 1
POSITION_FIELDS = 2


@dataclass(frozen=True, slots=True)
class MapHeader:
    min_corner_mm: tuple[float, float]
    max_corner_mm: tuple[float, float]
    point_count: int
    line_count: int


def _header_values(preamble: list[NumberedLine]) -> dict[str, NumberedLine]:
    wanted = {MIN_POS_KEY, MAX_POS_KEY, NUM_POINTS_KEY, NUM_LINES_KEY}
    values: dict[str, NumberedLine] = {}
    for line_number, text in preamble:
        key, separator, value = text.partition(KEY_SEPARATOR)
        if separator and key in wanted:
            values[key] = (line_number, value)
    return values


def _required(values: dict[str, NumberedLine], key: str) -> NumberedLine:
    if key not in values:
        raise MapFormatError(FIRST_LINE_NUMBER, f"header field {key} missing")
    return values[key]


def _position(values: dict[str, NumberedLine], key: str) -> tuple[float, float]:
    line_number, value = _required(values, key)
    fields = value.split()
    if len(fields) != POSITION_FIELDS:
        raise MapFormatError(line_number, f"{key} needs x and y")
    return (to_float(fields[0], line_number), to_float(fields[1], line_number))


def _count(values: dict[str, NumberedLine], key: str) -> int:
    line_number, value = _required(values, key)
    return to_int(value.strip(), line_number)


def read_header(preamble: list[NumberedLine]) -> MapHeader:
    values = _header_values(preamble)
    return MapHeader(
        min_corner_mm=_position(values, MIN_POS_KEY),
        max_corner_mm=_position(values, MAX_POS_KEY),
        point_count=_count(values, NUM_POINTS_KEY),
        line_count=_count(values, NUM_LINES_KEY),
    )
