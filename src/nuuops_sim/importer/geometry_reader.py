import numpy as np
from numpy.typing import NDArray

from nuuops_sim.importer.map_fields import NumberedLine, to_float
from nuuops_sim.importer.map_format_error import MapFormatError

SEGMENT_COLUMNS = 4
POINT_COLUMNS = 2


def _read_rows(rows: list[NumberedLine], columns: int, label: str) -> NDArray[np.float64]:
    values: list[list[float]] = []
    for line_number, text in rows:
        fields = text.split()
        if not fields:
            continue
        if len(fields) != columns:
            raise MapFormatError(line_number, f"{label} row needs {columns} numbers")
        values.append([to_float(field, line_number) for field in fields])
    return np.array(values, dtype=np.float64).reshape(-1, columns)


def read_segments(rows: list[NumberedLine]) -> NDArray[np.float64]:
    """Returns shape (N, 4): x1, y1, x2, y2 in mm."""
    return _read_rows(rows, SEGMENT_COLUMNS, "line")


def read_points(rows: list[NumberedLine]) -> NDArray[np.float64]:
    """Returns shape (M, 2): x, y in mm."""
    return _read_rows(rows, POINT_COLUMNS, "point")
