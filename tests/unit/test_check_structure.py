import subprocess
import sys
from pathlib import Path

import pytest

CHECKER = Path(__file__).resolve().parents[2] / "tools" / "check_structure.py"

# One sample per rule. Each sample breaks exactly that rule, so a checker that
# stops reporting it lets the bad structure into the repo.
VIOLATIONS = {
    "NS001": ("pose.py", "class Pose:\n    pass\n\n\nclass Twist:\n    pass\n"),
    "NS002": ("pose.py", "class Pose:\n    class Inner:\n        pass\n"),
    "NS003": ("pose.py", "def this_function_name_is_far_too_long() -> None:\n    pass\n"),
    "NS004": (
        "angle_math.py",
        "class AngleMath:\n    @staticmethod\n    def wrap() -> None:\n        pass\n",
    ),
    "NS005": ("__init__.py", "X = 1\n"),
    "NS006": ("wrong_name.py", "class Pose:\n    pass\n"),
}


def run_checker(root: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(  # noqa: S603
        [sys.executable, str(CHECKER), str(root)],
        capture_output=True,
        text=True,
        check=False,
        cwd=root,
    )


@pytest.mark.parametrize(("code", "sample"), VIOLATIONS.items())
def test_reports_violation(tmp_path: Path, code: str, sample: tuple[str, str]) -> None:
    file_name, source = sample
    (tmp_path / file_name).write_text(source)

    result = run_checker(tmp_path)

    assert result.returncode == 1
    assert code in result.stdout


def test_passes_clean_module(tmp_path: Path) -> None:
    (tmp_path / "__init__.py").write_text("__all__: list[str] = []\n")
    (tmp_path / "pose.py").write_text(
        "class Pose:\n    def heading(self) -> float:\n        return 0.0\n"
    )

    result = run_checker(tmp_path)

    assert result.returncode == 0, result.stdout
