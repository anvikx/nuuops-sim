from pathlib import Path

import pytest

from nuuops_sim.importer import AriaMapImporter, MapFormatError
from nuuops_sim.model import Goal, Pose

ROBOMO_MAP = Path(__file__).parents[3] / "maps" / "robomo.map"
EXPECTED_GOAL_NAMES = {
    "VisionArm",
    "Infront Of Dock",
    "Stage",
    "InnerLab",
    "HallwayMid",
    "Lab Entrance",
}


def write_map(
    tmp_path: Path,
    cairn_lines: tuple[str, ...] = (),
    segments: tuple[str, ...] = ("0 0 10 0",),
    points: tuple[str, ...] = ("1 2", "3 4"),
    line_count: int | None = None,
    point_count: int | None = None,
) -> Path:
    line_count = len(segments) if line_count is None else line_count
    point_count = len(points) if point_count is None else point_count
    rows = [
        "2D-Map-Ex4",
        "MinPos: -5 -6",
        "MaxPos: 70 80",
        f"NumPoints: {point_count}",
        f"NumLines: {line_count}",
        *cairn_lines,
        "LINES",
        *segments,
        "DATA",
        *points,
    ]
    path = tmp_path / "synthetic.map"
    path.write_text("\n".join(rows) + "\n")
    return path


@pytest.fixture(scope="module")
def robomo():
    return AriaMapImporter().load(ROBOMO_MAP)


def test_robomo_geometry_counts_and_header(robomo):
    assert robomo.line_segments_mm.shape == (114, 4)
    assert robomo.points_mm.shape == (16371, 2)
    assert robomo.min_corner_mm == (-6593.0, -4387.0)
    assert robomo.max_corner_mm == (23788.0, 8554.0)
    assert tuple(robomo.line_segments_mm[0]) == (-2516.0, 3806.0, -774.0, 3813.0)
    assert tuple(robomo.points_mm[-1]) == (23788.0, 6714.0)


def test_robomo_goals_keep_names_with_spaces_and_poses(robomo):
    assert set(robomo.goal_names()) == EXPECTED_GOAL_NAMES
    assert robomo.goal("Infront Of Dock").pose == Pose(5892, -2549, 88.013863)


def test_robomo_dock_is_not_a_goal(robomo):
    assert [dock.name for dock in robomo.docks] == ["LD/Lynx Dock1"]
    assert "LD/Lynx Dock1" not in robomo.goal_names()


def test_robomo_routes(robomo):
    routes = {route.name: route.goal_names for route in robomo.routes}
    assert routes == {
        "Hallway": ("InnerLab", "HallwayMid", "Lab Entrance"),
        "Workspace": ("Stage", "VisionArm"),
    }


def test_robomo_forbidden_areas_contain_their_center(robomo):
    assert len(robomo.forbidden_areas) == 11
    for area in robomo.forbidden_areas:
        center_x_mm = (area.corners_mm[0][0] + area.corners_mm[2][0]) / 2
        center_y_mm = (area.corners_mm[0][1] + area.corners_mm[2][1]) / 2
        assert area.contains(center_x_mm, center_y_mm), area.name


def test_robomo_heading_90_area_lands_east(robomo):
    # Wrong rotation direction would put Forbidden Area5 (heading 90, along the east wall,
    # x up to 18040 mm) at negative x.
    area = next(a for a in robomo.forbidden_areas if a.name == "Forbidden Area5")
    assert max(x for x, _ in area.corners_mm) == pytest.approx(18040)
    assert min(x for x, _ in area.corners_mm) == pytest.approx(16238)


def test_line_count_mismatch_names_the_header(tmp_path):
    path = write_map(tmp_path, line_count=3)
    with pytest.raises(MapFormatError, match=r"header says 3 lines but the file has 1"):
        AriaMapImporter().load(path)


def test_point_count_mismatch_is_an_error(tmp_path):
    path = write_map(tmp_path, point_count=5)
    with pytest.raises(MapFormatError, match=r"header says 5 points but the file has 2"):
        AriaMapImporter().load(path)


def test_malformed_goal_line_reports_line_number(tmp_path):
    path = write_map(tmp_path, cairn_lines=('Cairn: GoalWithHeading 100 abc 0.0 "" ICON "Bad"',))
    with pytest.raises(MapFormatError, match=r"map line 6: expected a number") as caught:
        AriaMapImporter().load(path)
    assert caught.value.line_number == 6


def test_truncated_goal_line_is_an_error(tmp_path):
    path = write_map(tmp_path, cairn_lines=("Cairn: GoalWithHeading 100 200",))
    with pytest.raises(MapFormatError, match=r"map line 6"):
        AriaMapImporter().load(path)


def test_wrong_magic_line_is_an_error(tmp_path):
    path = tmp_path / "wrong.map"
    path.write_text("not a map\n")
    with pytest.raises(MapFormatError, match=r"map line 1"):
        AriaMapImporter().load(path)


def test_missing_data_section_is_an_error(tmp_path):
    path = tmp_path / "short.map"
    path.write_text("2D-Map-Ex4\nLINES\n0 0 1 1\n")
    with pytest.raises(MapFormatError, match=r"DATA"):
        AriaMapImporter().load(path)


def test_bad_segment_row_reports_line_number(tmp_path):
    path = write_map(tmp_path, segments=("0 0 10",))
    with pytest.raises(MapFormatError, match=r"map line 7: line row needs 4 numbers"):
        AriaMapImporter().load(path)


def test_forbidden_area_rotates_corners_by_heading(tmp_path):
    path = write_map(
        tmp_path,
        cairn_lines=('Cairn: ForbiddenArea 100 200 90.000000 "" ICON "Keep Out" 10 20 30 50',),
    )

    area = AriaMapImporter().load(path).forbidden_areas[0]

    # Offsets (x, y) turn counter clockwise by 90 degrees to (-y, x), then add the pose.
    expected_corners_mm = ((80, 210), (80, 230), (50, 230), (50, 210))
    assert area.name == "Keep Out"
    assert len(area.corners_mm) == len(expected_corners_mm)
    for actual, expected in zip(area.corners_mm, expected_corners_mm, strict=True):
        assert actual == pytest.approx(expected)


def test_unknown_lines_are_skipped(tmp_path):
    path = write_map(
        tmp_path,
        cairn_lines=(
            'Cairn: RobotArrivalHandler 0 0 0.000000 "" ICON "Queuing Manager" 0 0 0 0',
            "TaskInfo: whatever",
            'Cairn: GoalWithHeading 1 2 180.0 "" ICON "Only Goal"',
        ),
    )

    world = AriaMapImporter().load(path)

    assert world.goals == (Goal("Only Goal", Pose(1, 2, 180)),)
    assert world.docks == ()
    assert world.forbidden_areas == ()
    assert world.routes == ()


def test_route_goal_task_without_goal_name_is_an_error(tmp_path):
    path = write_map(tmp_path, cairn_lines=('RouteInfo: Route "R"', 'RouteInfo: GoalTask "goto"'))
    with pytest.raises(MapFormatError, match=r"map line 7"):
        AriaMapImporter().load(path)


def test_route_without_name_is_an_error(tmp_path):
    path = write_map(tmp_path, cairn_lines=("RouteInfo: Route",))
    with pytest.raises(MapFormatError, match=r"map line 6"):
        AriaMapImporter().load(path)


def test_unbalanced_quote_is_an_error(tmp_path):
    path = write_map(tmp_path, cairn_lines=('Cairn: GoalWithHeading 1 2 0 "" ICON "Open',))
    with pytest.raises(MapFormatError, match=r"map line 6: bad quoting"):
        AriaMapImporter().load(path)


def test_missing_header_field_is_an_error(tmp_path):
    path = tmp_path / "nohead.map"
    path.write_text("2D-Map-Ex4\nLINES\nDATA\n")
    with pytest.raises(MapFormatError, match=r"header field MinPos missing"):
        AriaMapImporter().load(path)


def test_bad_position_header_is_an_error(tmp_path):
    path = tmp_path / "badpos.map"
    path.write_text("2D-Map-Ex4\nMinPos: 1\nLINES\nDATA\n")
    with pytest.raises(MapFormatError, match=r"map line 2: MinPos needs x and y"):
        AriaMapImporter().load(path)


def test_non_integer_count_header_is_an_error(tmp_path):
    path = tmp_path / "badcount.map"
    path.write_text("2D-Map-Ex4\nMinPos: 0 0\nMaxPos: 1 1\nNumPoints: x\nLINES\nDATA\n")
    with pytest.raises(MapFormatError, match=r"map line 4: expected an integer"):
        AriaMapImporter().load(path)
