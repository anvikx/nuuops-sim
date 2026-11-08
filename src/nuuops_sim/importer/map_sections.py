from dataclasses import dataclass

from nuuops_sim.importer.map_fields import NumberedLine
from nuuops_sim.importer.map_format_error import MapFormatError

MAP_MAGIC = "2D-Map-Ex4"
LINES_MARKER = "LINES"
DATA_MARKER = "DATA"
FIRST_LINE_NUMBER = 1


@dataclass(frozen=True, slots=True)
class MapSections:
    preamble: list[NumberedLine]
    segment_rows: list[NumberedLine]
    point_rows: list[NumberedLine]
    lines_marker_number: int
    data_marker_number: int


def _marker_index(rows: list[NumberedLine], marker: str, start: int) -> int:
    for index in range(start, len(rows)):
        if rows[index][1].strip() == marker:
            return index
    raise MapFormatError(rows[-1][0] if rows else FIRST_LINE_NUMBER, f"section {marker} missing")


def split_sections(rows: list[NumberedLine]) -> MapSections:
    """Splits the file at the LINES and DATA markers.

    The header, Cairn and route lines all sit before LINES, so one split gives each parser
    its own slice and no parser needs to track which section it is in.
    """
    if not rows or rows[0][1].strip() != MAP_MAGIC:
        raise MapFormatError(FIRST_LINE_NUMBER, f"first line must be {MAP_MAGIC}")

    lines_index = _marker_index(rows, LINES_MARKER, 1)
    data_index = _marker_index(rows, DATA_MARKER, lines_index + 1)
    return MapSections(
        preamble=rows[:lines_index],
        segment_rows=rows[lines_index + 1 : data_index],
        point_rows=rows[data_index + 1 :],
        lines_marker_number=rows[lines_index][0],
        data_marker_number=rows[data_index][0],
    )
