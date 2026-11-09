import logging
from pathlib import Path

import pytest

from nuuops_sim.app.main import EXIT_CODE_BAD_INPUT, main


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
