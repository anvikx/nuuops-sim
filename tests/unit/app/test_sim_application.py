import asyncio
import json
import math
import threading
from dataclasses import replace
from pathlib import Path

import matplotlib
import pytest
from matplotlib import pyplot
from matplotlib.backend_bases import CloseEvent, MouseButton, MouseEvent

from nuuops_sim.app import sim_application
from nuuops_sim.app.run_mode import RunMode
from nuuops_sim.app.sim_application import SimApplication
from nuuops_sim.app.sim_options import SimOptions
from nuuops_sim.engine import IRSimEngine, PlacementKind, RenderMode
from nuuops_sim.engine.placement_buttons import BUTTON_LABELS
from nuuops_sim.importer import AriaMapImporter
from nuuops_sim.log.run_log_writer import RunLogWriter
from nuuops_sim.model import ObstaclePose
from nuuops_sim.protocol.mqtt_connection import MqttConnection
from nuuops_sim.protocol.mqtt_message import MqttMessage
from nuuops_sim.protocol.mqtt_settings import MqttSettings
from nuuops_sim.protocol.mqtt_topics import STATUS_TOPIC
from nuuops_sim.runtime.free_run_pacer import FreeRunPacer
from nuuops_sim.runtime.sim_runtime import SimRuntime
from nuuops_sim.scenario.scenario_result import ScenarioResult

REPO = Path(__file__).resolve().parents[3]
LOGIN_SECRET = "secret"  # noqa: S105
UNREACHABLE_ORION_URL = "http://127.0.0.1:9"
TICK_FAILURE = "tick failed"
# goto-arrive needs about 6 s to arrive, so a close at tick 10 comes first.
CLOSE_AT_TICK = 10
PLACE_AT_TICK = 5
# Clear floor away from the goto-arrive path, inside the map view.
PLACED_BOX_M = (1.0, -3.0)
MQTT_STOP_FAILURE = "mqtt stop failed"
BROKER = MqttSettings("127.0.0.1", 18883, "sim", LOGIN_SECRET, Path("ca.crt"))


class RecordingMqttConnection(MqttConnection):
    """Stands in for PahoMqttConnection: records what the app does with the connection."""

    def __init__(self, *, is_stop_failing: bool = False) -> None:
        self.published: list[MqttMessage] = []
        self.calls: list[str] = []
        self.stop_thread: threading.Thread | None = None
        self._is_stop_failing = is_stop_failing

    def start(self) -> None:
        self.calls.append("start")

    def stop(self) -> None:
        self.calls.append("stop")
        self.stop_thread = threading.current_thread()
        if self._is_stop_failing:
            raise RuntimeError(MQTT_STOP_FAILURE)

    def publish(self, topic: str, payload: bytes) -> None:
        self.published.append(MqttMessage(topic, payload))

    def take_messages(self) -> list[MqttMessage]:
        return []


def _use_mqtt_connection(
    monkeypatch: pytest.MonkeyPatch, connection: RecordingMqttConnection
) -> None:
    monkeypatch.setattr(sim_application, "PahoMqttConnection", lambda *_: connection)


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


def test_goto_arrive_passes_in_real_time_with_no_client(
    root_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # The mode changes only the pacing, so the checks must see the same lines. Free run pacing
    # keeps the test fast and leaves the real time wiring under test.
    monkeypatch.setattr(sim_application, "RealTimePacer", FreeRunPacer)
    options = replace(_options(root_dir, "goto-arrive"), mode=RunMode.REAL_TIME)

    result = _run(options)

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


def test_mqtt_publishes_without_changing_the_run(
    root_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    plain, with_mqtt = root_dir / "plain.jsonl", root_dir / "mqtt.jsonl"
    connection = RecordingMqttConnection()
    _use_mqtt_connection(monkeypatch, connection)

    _run(_options(root_dir, "goto-arrive", plain))
    result = _run(replace(_options(root_dir, "goto-arrive", with_mqtt), mqtt_settings=BROKER))

    assert result.exit_code() == 0
    assert plain.read_text() == with_mqtt.read_text()
    assert any(message.topic == STATUS_TOPIC for message in connection.published)
    assert connection.calls == ["start", "stop"]


def test_mqtt_stop_runs_off_the_event_loop(root_dir: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    # paho joins its network thread on stop, which waits out a pending connect.
    connection = RecordingMqttConnection()
    _use_mqtt_connection(monkeypatch, connection)

    _run(replace(_options(root_dir, "goto-arrive"), mqtt_settings=BROKER))

    assert connection.stop_thread is not None
    assert connection.stop_thread is not threading.main_thread()


def test_mqtt_stop_failure_still_closes_the_run_log(
    root_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # The run log closes last, so a close proves that every other stop ran too.
    closed_logs: list[RunLogWriter] = []
    close = RunLogWriter.close

    def record_close(run_log: RunLogWriter) -> None:
        closed_logs.append(run_log)
        close(run_log)

    monkeypatch.setattr(RunLogWriter, "close", record_close)
    _use_mqtt_connection(monkeypatch, RecordingMqttConnection(is_stop_failing=True))

    with pytest.raises(RuntimeError, match=MQTT_STOP_FAILURE):
        _run(replace(_options(root_dir, "goto-arrive"), mqtt_settings=BROKER))

    assert len(closed_logs) == 1


def test_stop_interrupts_goto_passes_in_free_run(root_dir: Path) -> None:
    result = _run(_options(root_dir, "stop-interrupts-goto"))

    assert result.exit_code() == 0


def test_people_cross_path_passes_in_free_run(root_dir: Path) -> None:
    result = _run(_options(root_dir, "people-cross-path"))

    assert result.exit_code() == 0


def test_obstacles_block_path_passes_in_free_run(root_dir: Path) -> None:
    # The robot arrives only if the scheduler removes the box at until_s.
    result = _run(_options(root_dir, "obstacles-block-path"))

    assert result.exit_code() == 0


def test_reroute_around_box_drives_beside_the_box(root_dir: Path) -> None:
    run_log = root_dir / "reroute.jsonl"
    # The box in reroute-around-box.yaml: 600 mm square at (6157, -600).
    box_west_edge_x_mm, box_east_edge_x_mm = 5857.0, 6457.0
    box_south_y_mm, box_north_y_mm = -900.0, -300.0
    robot_half_width_mm = 250.0

    result = _run(_options(root_dir, "reroute-around-box", run_log))

    records = [json.loads(line) for line in run_log.read_text().splitlines()]
    poses = [record["payload"] for record in records if record["type"] == "tick"]
    beside_box = [pose for pose in poses if box_south_y_mm < pose["y_mm"] < box_north_y_mm]
    # Either side is a correct detour. IR-SIM lets the body pass through the box, so only
    # the poses show that the robot drove round it.
    through_box = [
        pose
        for pose in beside_box
        if box_west_edge_x_mm - robot_half_width_mm
        < pose["x_mm"]
        < box_east_edge_x_mm + robot_half_width_mm
    ]
    assert result.exit_code() == 0
    assert beside_box
    assert not through_box


def test_goto_point_fails_when_a_box_stands_on_the_target(root_dir: Path) -> None:
    result = _run(_options(root_dir, "scan-goal-occupied"))

    assert result.exit_code() == 0


def test_goto_reaches_a_spot_only_the_half_width_fits(root_dir: Path) -> None:
    result = _run(_options(root_dir, "goto-tight-spot"))

    assert result.exit_code() == 0


def test_goto_keeps_the_body_out_of_forbidden_areas(root_dir: Path) -> None:
    # Before the fix the body went 129 mm into Forbidden Area9 on this drive.
    run_log = root_dir / "forbidden.jsonl"
    # The circumscribed radius of the 696 x 500 mm LD-90 footprint: any heading fits in it.
    body_radius_mm = math.hypot(696.0, 500.0) / 2
    rim_angles_rad = [math.tau * step / 16 for step in range(16)]
    areas = AriaMapImporter().load(REPO / "maps" / "robomo.map").forbidden_areas

    result = _run(_options(root_dir, "goto-past-forbidden-area", run_log))

    records = [json.loads(line) for line in run_log.read_text().splitlines()]
    poses = [record["payload"] for record in records if record["type"] == "tick"]
    rim_points_mm = [
        (
            pose["x_mm"] + body_radius_mm * math.cos(angle_rad),
            pose["y_mm"] + body_radius_mm * math.sin(angle_rad),
        )
        for pose in poses
        for angle_rad in rim_angles_rad
    ]
    assert result.exit_code() == 0
    assert not [
        point_mm for point_mm in rim_points_mm for area in areas if area.contains(*point_mm)
    ]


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
def test_window_run_draws_frames(root_dir: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    matplotlib.use("Agg")
    draw_count = 0

    def count_draw(_engine: IRSimEngine) -> None:
        nonlocal draw_count
        draw_count += 1

    monkeypatch.setattr(IRSimEngine, "draw_frame", count_draw)
    options = replace(_options(root_dir, "goto-arrive"), render_mode=RenderMode.WINDOW)

    try:
        result = _run(options)
    finally:
        pyplot.close("all")

    assert result.exit_code() == 0
    assert draw_count > 0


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


def _left_click(x_px: float, y_px: float) -> None:
    canvas = pyplot.gcf().canvas
    MouseEvent("button_press_event", canvas, x_px, y_px, MouseButton.LEFT)._process()
    MouseEvent("button_release_event", canvas, x_px, y_px, MouseButton.LEFT)._process()


def _place_box_with_the_mouse() -> None:
    figure = pyplot.gcf()
    (box_button_axes,) = [
        axes
        for axes in figure.axes
        if any(text.get_text() == BUTTON_LABELS[PlacementKind.BOX] for text in axes.texts)
    ]
    _left_click(*box_button_axes.transAxes.transform((0.5, 0.5)))
    _left_click(*figure.gca().transData.transform(PLACED_BOX_M))


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_box_placed_in_the_window_reaches_the_engine(
    root_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    matplotlib.use("Agg")
    step_count = 0
    engine_step = IRSimEngine.step
    engine_poses = IRSimEngine.set_obstacle_poses
    shown_ids: set[str] = set()

    def step_then_place(engine: IRSimEngine, dt_s: float) -> None:
        nonlocal step_count
        engine_step(engine, dt_s)
        step_count += 1
        if step_count == PLACE_AT_TICK:
            _place_box_with_the_mouse()

    def record_poses(engine: IRSimEngine, obstacles: tuple[ObstaclePose, ...]) -> None:
        shown_ids.update(obstacle.obstacle_id for obstacle in obstacles)
        engine_poses(engine, obstacles)

    monkeypatch.setattr(IRSimEngine, "step", step_then_place)
    monkeypatch.setattr(IRSimEngine, "set_obstacle_poses", record_poses)
    options = replace(_options(root_dir, "goto-arrive"), render_mode=RenderMode.WINDOW)

    try:
        result = _run(options)
    finally:
        pyplot.close("all")

    assert result.exit_code() == 0
    assert "box-clicked-1" in shown_ids
