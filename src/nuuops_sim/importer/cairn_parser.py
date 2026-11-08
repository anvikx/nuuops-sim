import math
from collections.abc import Iterator

from nuuops_sim.importer.map_fields import NumberedLine, split_fields, to_float
from nuuops_sim.importer.map_format_error import MapFormatError
from nuuops_sim.model import Dock, ForbiddenArea, Goal, Pose

CAIRN_PREFIX = "Cairn: "
GOAL_TYPE = "GoalWithHeading"
DOCK_TYPE = "DockLynx"
FORBIDDEN_AREA_TYPE = "ForbiddenArea"

# Cairn: <type> <x_mm> <y_mm> <heading_deg> "<label>" ICON "<name>" [extra fields]
TYPE_INDEX = 0
X_INDEX = 1
Y_INDEX = 2
HEADING_INDEX = 3
NAME_INDEX = 6
CORNER_X1_INDEX = 7
CORNER_Y1_INDEX = 8
CORNER_X2_INDEX = 9
CORNER_Y2_INDEX = 10
POSE_FIELD_COUNT = NAME_INDEX + 1
FORBIDDEN_AREA_FIELD_COUNT = CORNER_Y2_INDEX + 1


def _entries(rows: list[NumberedLine], cairn_type: str) -> Iterator[tuple[int, list[str]]]:
    for line_number, text in rows:
        if not text.startswith(CAIRN_PREFIX):
            continue
        fields = split_fields(text.removeprefix(CAIRN_PREFIX), line_number)
        if fields and fields[TYPE_INDEX] == cairn_type:
            yield line_number, fields


def _pose(fields: list[str], line_number: int) -> Pose:
    if len(fields) < POSE_FIELD_COUNT:
        raise MapFormatError(line_number, f"{fields[TYPE_INDEX]} needs {POSE_FIELD_COUNT} fields")
    return Pose(
        x_mm=to_float(fields[X_INDEX], line_number),
        y_mm=to_float(fields[Y_INDEX], line_number),
        heading_deg=to_float(fields[HEADING_INDEX], line_number),
    )


def _name(fields: list[str]) -> str:
    return fields[NAME_INDEX]


def _rotated_corner(
    pose: Pose, corner_offset_x_mm: float, corner_offset_y_mm: float
) -> tuple[float, float]:
    heading_rad = math.radians(pose.heading_deg)
    cosine = math.cos(heading_rad)
    sine = math.sin(heading_rad)
    return (
        pose.x_mm + corner_offset_x_mm * cosine - corner_offset_y_mm * sine,
        pose.y_mm + corner_offset_x_mm * sine + corner_offset_y_mm * cosine,
    )


class CairnParser:
    """Reads the Cairn object lines of a map preamble."""

    def goals(self, rows: list[NumberedLine]) -> tuple[Goal, ...]:
        return tuple(
            Goal(pose=_pose(fields, line_number), name=_name(fields))
            for line_number, fields in _entries(rows, GOAL_TYPE)
        )

    def docks(self, rows: list[NumberedLine]) -> tuple[Dock, ...]:
        return tuple(
            Dock(pose=_pose(fields, line_number), name=_name(fields))
            for line_number, fields in _entries(rows, DOCK_TYPE)
        )

    def forbidden_areas(self, rows: list[NumberedLine]) -> tuple[ForbiddenArea, ...]:
        return tuple(
            self._forbidden_area(line_number, fields)
            for line_number, fields in _entries(rows, FORBIDDEN_AREA_TYPE)
        )

    def _forbidden_area(self, line_number: int, fields: list[str]) -> ForbiddenArea:
        """Builds the keep-out polygon.

        Why this layout: the file gives a pose and two corner offsets x1 y1 x2 y2 in the pose
        frame. The file does not state the turn direction. Checked on robomo.map: rotating
        counter clockwise puts the heading 90 areas on the east wall, the opposite direction
        puts them at negative x, outside the walls. An area may still reach past the header
        MinPos/MaxPos box (Forbidden Area7 does). The four corners run
        (x1,y1), (x2,y1), (x2,y2), (x1,y2) so the polygon is simple for any offset order.
        """
        pose = _pose(fields, line_number)
        if len(fields) < FORBIDDEN_AREA_FIELD_COUNT:
            raise MapFormatError(line_number, "ForbiddenArea needs two corner offsets")
        x1_mm = to_float(fields[CORNER_X1_INDEX], line_number)
        y1_mm = to_float(fields[CORNER_Y1_INDEX], line_number)
        x2_mm = to_float(fields[CORNER_X2_INDEX], line_number)
        y2_mm = to_float(fields[CORNER_Y2_INDEX], line_number)
        offsets_mm = ((x1_mm, y1_mm), (x2_mm, y1_mm), (x2_mm, y2_mm), (x1_mm, y2_mm))
        return ForbiddenArea(
            name=fields[NAME_INDEX],
            corners_mm=tuple(_rotated_corner(pose, x, y) for x, y in offsets_mm),
        )
