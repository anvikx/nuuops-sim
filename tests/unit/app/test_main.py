import logging
from pathlib import Path

import pytest

from nuuops_sim.app import main as main_module
from nuuops_sim.app.main import DEFAULT_SCENARIO_PATH, EXIT_CODE_BAD_INPUT, main
from nuuops_sim.app.sim_options import SimOptions
from nuuops_sim.config import ScenarioLoader
from nuuops_sim.engine import RenderMode

REPO_ROOT = Path(__file__).resolve().parents[3]


def _run_main_with_missing_scenario(tmp_path: Path) -> int:
    return main(["--scenario", str(tmp_path / "absent.yaml"), "--mode", "free_run"])


def test_missing_scenario_file_exits_with_bad_input_code(tmp_path: Path) -> None:
    assert _run_main_with_missing_scenario(tmp_path) == EXIT_CODE_BAD_INPUT


@pytest.fixture
def restored_root_logger():
    root = logging.getLogger()
    saved_level, saved_handlers = root.level, root.handlers[:]
    yield root
    root.handlers[:] = saved_handlers
    root.setLevel(saved_level)


def test_main_undoes_the_debug_root_logger_of_pysocialforce(
    tmp_path: Path, restored_root_logger: logging.Logger
) -> None:
    # pysocialforce sets the process root logger to DEBUG on import, so numba printed hundreds
    # of compiler lines and a caught TypingError traceback at every start.
    pysocialforce_handler = logging.StreamHandler()
    restored_root_logger.addHandler(pysocialforce_handler)
    restored_root_logger.setLevel(logging.DEBUG)

    _run_main_with_missing_scenario(tmp_path)

    assert restored_root_logger.level == logging.WARNING
    assert pysocialforce_handler not in restored_root_logger.handlers


def _recorder_of(seen_options: list[SimOptions]) -> type:
    """Stands in for SimApplication: keeps the options and fails start like a missing file."""

    class OptionsRecorder:
        def __init__(self, options: SimOptions) -> None:
            seen_options.append(options)

        async def run(self) -> None:
            raise OSError

    return OptionsRecorder


@pytest.mark.parametrize(
    ("extra_arguments", "expected_mode"),
    [([], RenderMode.HEADLESS), (["--view"], RenderMode.WINDOW)],
)
def test_view_flag_opens_the_window_only_when_given(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    extra_arguments: list[str],
    expected_mode: RenderMode,
) -> None:
    # Docker and CI have no display, so the window must stay off by default.
    seen_options: list[SimOptions] = []
    monkeypatch.setattr(main_module, "SimApplication", _recorder_of(seen_options))

    main(["--scenario", str(tmp_path / "any.yaml"), *extra_arguments])

    assert seen_options[0].render_mode is expected_mode


def test_scenario_defaults_to_the_idle_scenario_under_root(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # The idle scenario has no checks, so NuuOps drives the robot until the sim is stopped.
    seen_options: list[SimOptions] = []
    monkeypatch.setattr(main_module, "SimApplication", _recorder_of(seen_options))

    main(["--root", str(tmp_path)])

    assert seen_options[0].scenario_path == tmp_path / "scenarios" / "idle.yaml"


def test_shipped_idle_scenario_runs_until_stopped() -> None:
    spec = ScenarioLoader().load(REPO_ROOT / DEFAULT_SCENARIO_PATH)

    assert spec.checks == ()
    assert spec.commands == ()
