import asyncio
from dataclasses import replace
from pathlib import Path

import matplotlib
import pytest
from matplotlib import pyplot
from matplotlib.backend_bases import CloseEvent

from nuuops_sim.app.run_mode import RunMode
from nuuops_sim.app.sim_application import SimApplication
from nuuops_sim.app.sim_options import SimOptions
from nuuops_sim.engine import IRSimEngine, RenderMode
from nuuops_sim.runtime.sim_runtime import SimRuntime
from nuuops_sim.scenario.scenario_result import ScenarioResult

REPO = Path(__file__).resolve().parents[3]
LOGIN_SECRET = "secret"  # noqa: S105
UNREACHABLE_ORION_URL = "http://127.0.0.1:9"
TICK_FAILURE = "tick failed"
# goto-arrive needs about 6 s to arrive, so a close at tick 10 comes first.
CLOSE_AT_TICK = 10


@pytest.fixture
def root_dir(tmp_path: Path) -> Path:
    """Shipped profiles and map, but run logs go to a temporary root."""
    (tmp_path / "profiles").symlink_to(REPO / "profiles")
    (tmp_path / "maps").symlink_to(REPO / "maps")
    return tmp_path


def _run(options: SimOptions) -> ScenarioResult:
    return asyncio.run(SimApplication(options).run())


def _options(root_dir: Path, scenario: str, run_log: Path | None = None) -> SimOptions:
    return SimOptions(
        scenario_path=REPO / "scenarios" / f"{scenario}.yaml",
        root_dir=root_dir,
        mode=RunMode.FREE_RUN,
        arcl_host="127.0.0.1",
        arcl_port=0,
        arcl_password=LOGIN_SECRET,
        run_log_path=run_log,
    )


def test_goto_arrive_passes_in_free_run(root_dir: Path) -> None:
    result = _run(_options(root_dir, "goto-arrive"))

    assert result.exit_code() == 0


def test_unreachable_orion_does_not_fail_or_change_the_run(root_dir: Path) -> None:
    plain, with_orion = root_dir / "plain.jsonl", root_dir / "orion.jsonl"
    options = _options(root_dir, "goto-arrive", with_orion)

    _run(_options(root_dir, "goto-arrive", plain))
    result = _run(replace(options, orion_url=UNREACHABLE_ORION_URL))

    assert result.exit_code() == 0
    assert plain.read_text() == with_orion.read_text()


def test_same_seed_gives_identical_run_logs(root_dir: Path) -> None:
    first, second = root_dir / "first.jsonl", root_dir / "second.jsonl"

    _run(_options(root_dir, "goto-arrive", first))
    _run(_options(root_dir, "goto-arrive", second))

    assert first.read_text() == second.read_text()


def test_tick_exception_still_closes_the_run_log(
    root_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    run_log = root_dir / "failed.jsonl"

    def fail_tick(*_: object) -> None:
        raise RuntimeError(TICK_FAILURE)

    monkeypatch.setattr(SimRuntime, "_tick", fail_tick)

    with pytest.raises(RuntimeError, match=TICK_FAILURE):
        _run(_options(root_dir, "goto-arrive", run_log))

    assert run_log.exists()


def test_stop_interrupts_goto_passes_in_free_run(root_dir: Path) -> None:
    result = _run(_options(root_dir, "stop-interrupts-goto"))

    assert result.exit_code() == 0


def test_people_cross_path_passes_in_free_run(root_dir: Path) -> None:
    result = _run(_options(root_dir, "people-cross-path"))

    assert result.exit_code() == 0


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_window_shows_the_planned_path(root_dir: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    matplotlib.use("Agg")
    shown_paths: list[tuple[tuple[float, float], ...]] = []

    def record(_engine: IRSimEngine, waypoints_mm: tuple[tuple[float, float], ...]) -> None:
        shown_paths.append(tuple(waypoints_mm))

    monkeypatch.setattr(IRSimEngine, "show_planned_path", record)
    # goto-arrive starts at the dock approach, so the path starts there too.
    options = replace(_options(root_dir, "goto-arrive"), render_mode=RenderMode.WINDOW)

    try:
        result = _run(options)
    finally:
        pyplot.close("all")

    assert result.exit_code() == 0
    goto_paths = [path for path in shown_paths if path]
    assert goto_paths
    assert goto_paths[0][0] == (5892.0, -2549.0)


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_closing_the_window_ends_the_run(root_dir: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    matplotlib.use("Agg")
    step_count = 0
    engine_step = IRSimEngine.step

    def step_then_close(engine: IRSimEngine, dt_s: float) -> None:
        nonlocal step_count
        engine_step(engine, dt_s)
        step_count += 1
        if step_count == CLOSE_AT_TICK:
            CloseEvent("close_event", pyplot.gcf().canvas)._process()

    monkeypatch.setattr(IRSimEngine, "step", step_then_close)
    options = replace(_options(root_dir, "goto-arrive"), render_mode=RenderMode.WINDOW)

    try:
        result = _run(options)
    finally:
        pyplot.close("all")

    assert step_count == CLOSE_AT_TICK
    assert result.outcomes == ()
