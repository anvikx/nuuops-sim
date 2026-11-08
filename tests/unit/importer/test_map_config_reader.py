from pathlib import Path

import pytest

from nuuops_sim.importer import MapConfigReader, MapFormatError

ROBOMO_MAP = Path(__file__).parents[3] / "maps" / "robomo.map"


def _line(name: str, parent: str, value: str) -> str:
    return f'CustomInfo: ConfigParam "Name={name}" "Parent={parent}" "Type=double" "Value={value}"'


def _write(tmp_path: Path, *rows: str) -> Path:
    path = tmp_path / "config.map"
    path.write_text("\n".join(rows) + "\n", encoding="utf-8")
    return path


def test_same_name_under_two_parents_stays_two_values(tmp_path: Path) -> None:
    path = _write(
        tmp_path,
        _line("FrontClearance", "Docking", "50"),
        _line("FrontClearance", "Path Planning Settings", "100"),
    )

    config = MapConfigReader().read(path)

    assert config[("Docking", "FrontClearance")] == "50"
    assert config[("Path Planning Settings", "FrontClearance")] == "100"


def test_identical_duplicate_lines_are_accepted(tmp_path: Path) -> None:
    line = _line("MaxSpeed", "Path Planning Settings", "1000")

    config = MapConfigReader().read(_write(tmp_path, line, line, line))

    assert config == {("Path Planning Settings", "MaxSpeed"): "1000"}


def test_same_key_with_another_value_fails_with_both_lines(tmp_path: Path) -> None:
    path = _write(tmp_path, _line("MaxSpeed", "P", "1000"), _line("MaxSpeed", "P", "900"))

    with pytest.raises(MapFormatError, match=r"map line 2: P/MaxSpeed.*line 1"):
        MapConfigReader().read(path)


def test_lines_without_name_or_value_are_skipped(tmp_path: Path) -> None:
    path = _write(
        tmp_path,
        'CustomInfo: ConfigParam "Name=" "Parent=P" "Type=unknown" "Desc="',
        'CustomInfo: ConfigParam "Name=NoValue" "Parent=P" "Type=int"',
        'CustomInfo: ConfigSection "Name=P"',
    )

    assert dict(MapConfigReader().read(path)) == {}


def test_robomo_map_holds_the_design_table_values() -> None:
    config = MapConfigReader().read(ROBOMO_MAP)

    assert config[("Path Planning Settings", "MaxSpeed")] == "1000"
    assert config[("Laser_2", "LaserIgnore")] == "-63:-180,180:63"
    assert len(config) > 1000
