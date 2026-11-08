from pathlib import Path

from nuuops_sim.importer.cairn_parser import CairnParser
from nuuops_sim.importer.geometry_reader import read_points, read_segments
from nuuops_sim.importer.map_format_error import MapFormatError
from nuuops_sim.importer.map_header import MapHeader, read_header
from nuuops_sim.importer.map_sections import MapSections, split_sections
from nuuops_sim.importer.route_collector import RouteCollector
from nuuops_sim.model import WorldModel

FIRST_LINE_NUMBER = 1


def _check_count(label: str, expected_count: int, actual_count: int, line_number: int) -> None:
    if expected_count == actual_count:
        return
    reason = f"header says {expected_count} {label} but the file has {actual_count}"
    raise MapFormatError(line_number, reason)


class AriaMapImporter:
    """Loads an ARIA 2D-Map-Ex4 file as a WorldModel."""

    def __init__(
        self,
        cairn_parser: CairnParser | None = None,
        route_collector: RouteCollector | None = None,
    ) -> None:
        self._cairn_parser = cairn_parser or CairnParser()
        self._route_collector = route_collector or RouteCollector()

    def load(self, path: Path) -> WorldModel:
        text = path.read_text(encoding="utf-8", errors="replace")
        sections = split_sections(list(enumerate(text.splitlines(), start=FIRST_LINE_NUMBER)))
        header = read_header(sections.preamble)
        segments_mm = read_segments(sections.segment_rows)
        points_mm = read_points(sections.point_rows)
        self._check_counts(sections, header, len(segments_mm), len(points_mm))
        return WorldModel(
            line_segments_mm=segments_mm,
            points_mm=points_mm,
            goals=self._cairn_parser.goals(sections.preamble),
            docks=self._cairn_parser.docks(sections.preamble),
            forbidden_areas=self._cairn_parser.forbidden_areas(sections.preamble),
            routes=self._route_collector.routes(sections.preamble),
            min_corner_mm=header.min_corner_mm,
            max_corner_mm=header.max_corner_mm,
        )

    def _check_counts(
        self, sections: MapSections, header: MapHeader, segment_count: int, point_count: int
    ) -> None:
        _check_count("lines", header.line_count, segment_count, sections.lines_marker_number)
        _check_count("points", header.point_count, point_count, sections.data_marker_number)
