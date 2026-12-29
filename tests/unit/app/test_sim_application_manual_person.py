import asyncio
import json
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

import matplotlib
import pytest
from matplotlib import pyplot
from matplotlib.backend_bases import CloseEvent, KeyEvent, MouseButton, MouseEvent

from nuuops_sim.app.manual_person_recorder import MANUAL_PERSON_RECORD_TYPE
from nuuops_sim.app.robot_contact_check import ROBOT_CONTACT_CHECK_NAME
from nuuops_sim.app.run_mode import RunMode
from nuuops_sim.app.sim_application import SimApplication
from nuuops_sim.app.sim_options import SimOptions
from nuuops_sim.engine import IRSimEngine, PlacementKind, RenderMode
from nuuops_sim.engine.placement_buttons import (
    BUTTON_LABELS,
    REMOVE_ALL_LABEL,
    WALKING_SPEED_LABELS,
)
from nuuops_sim.model import ObstaclePose, WalkingSpeedChange
from nuuops_sim.scenario.scenario_result import ScenarioResult

REPO = Path(__file__).resolve().parents[3]
LOGIN_SECRET = "secret"  # noqa: S105
# The robot waits 1 s, drives 3.4 m along the hallway and then waits again. The run has no
# check, so the test closes the window to end it.
GOTO_SCENARIO = """\
name: {name}
seed: 1
map_name: robomo
robot_profile_name: ld90-nuusku
start_pose: {{x_mm: 10320, y_mm: 4273, heading_deg: 0}}  # goal "HallwayMid"
people: []
faults: {faults}
commands: {commands}
checks: []
"""
GOTO_COMMANDS = '[{at_s: 1, line: "goto Lab Entrance"}]'
NO_COMMANDS = "[]"
NO_FAULTS = "[]"
# Without its lasers the robot does not see the legs, so the goto drives it into the person.
BLIND_LASERS = (
    "[{at_s: 0, body: {type: blind_laser, laser_name: Laser_1, hold_s: 60}},"
    " {at_s: 0, body: {type: blind_laser, laser_name: Laser_2, hold_s: 60}}]"
)
# The goto comes in tick 10 and the drive ends near tick 85. The run goes on to tick 100,
# so the robot is at rest with keys held for this many ticks at each end.
REST_TICKS = 9
GOTO_RUN_TICKS = 100
IDLE_RUN_TICKS = 45
ROBOT_KEYS = ("down", "left", "s", "a")
# 1.5 m ahead of the robot, in the hallway: the acquisition distance of the Follow Me demo.
PERSON_START_M = (11.82, 4.273)
PERSON_START_MM = (11820.0, 4273.0)
# 1.5 m behind the robot, off the way of the goto.
BEHIND_ROBOT_M = (8.82, 4.273)
PLACE_AT_TICK = 5
EARLY_PLACE_AT_TICK = 2
# A key that is down at the placement does nothing until its release, so the walk key
# goes down one tick later.
WALK_FROM_TICK = PLACE_AT_TICK + 1
RELEASE_AT_TICK = 30
REMOVE_ALL_AT_TICK = 15
PLACE_AGAIN_AT_TICK = 20
SPEED_UP_AT_TICK = 15
WALK_SPEED_MM_PER_TICK = 40.0
FASTER_WALK_SPEED_MM_PER_TICK = 60.0
PERSON_ID = "walked-person-clicked-1"
LEG_IDS = {"walked-person-clicked-1-leg-1", "walked-person-clicked-1-leg-2"}


@dataclass(frozen=True, slots=True)
class WindowScript:
    """What the test does to the window, by tick."""

    close_at_tick: int
    held_keys: tuple[str, ...] = ()
    hold_keys_from_tick: int = 1
    release_keys_at_tick: int | None = None
    place_person_at_tick: int | None = None
    remove_all_at_tick: int | None = None
    place_again_at_tick: int | None = None
    speed_up_at_tick: int | None = None
    person_start_m: tuple[float, float] = PERSON_START_M
    person_kind: PlacementKind = PlacementKind.WALKED_PERSON


@dataclass(frozen=True, slots=True)
class WindowRun:
    """What one run gave: the scenario result and what the engine got."""

    result: ScenarioResult
    first_tick_by_engine_id: dict[str, int]


@pytest.fixture(autouse=True)
def offscreen_figures() -> Iterator[None]:
    # Agg keeps the window off the screen in tests.
    matplotlib.use("Agg")
    yield
    pyplot.close("all")


@pytest.fixture
def root_dir(tmp_path: Path) -> Path:
    """Shipped profiles and map, but run logs go to a temporary root."""
    (tmp_path / "profiles").symlink_to(REPO / "profiles")
    (tmp_path / "maps").symlink_to(REPO / "maps")
    return tmp_path


def _options(
    root_dir: Path,
    name: str,
    commands: str,
    faults: str = NO_FAULTS,
) -> SimOptions:
    scenario_path = root_dir / f"{name}.yaml"
    scenario_path.write_text(GOTO_SCENARIO.format(name=name, commands=commands, faults=faults))
    return SimOptions(
        scenario_path=scenario_path,
        root_dir=root_dir,
        mode=RunMode.FREE_RUN,
        arcl_host="127.0.0.1",
        arcl_port=0,
        arcl_password=LOGIN_SECRET,
        run_log_path=root_dir / f"{name}.jsonl",
        render_mode=RenderMode.WINDOW,
    )


def _left_click(x_px: float, y_px: float) -> None:
    canvas = pyplot.gcf().canvas
    MouseEvent("button_press_event", canvas, x_px, y_px, MouseButton.LEFT)._process()
    MouseEvent("button_release_event", canvas, x_px, y_px, MouseButton.LEFT)._process()


def _place_with_the_mouse(kind: PlacementKind, start_m: tuple[float, float]) -> None:
    _press_button(BUTTON_LABELS[kind])
    _left_click(*pyplot.gcf().gca().transData.transform(start_m))


def _press_button(label: str) -> None:
    (button_axes,) = [
        axes for axes in pyplot.gcf().axes if any(text.get_text() == label for text in axes.texts)
    ]
    _left_click(*button_axes.transAxes.transform((0.5, 0.5)))


def _run_window(
    options: SimOptions, script: WindowScript, monkeypatch: pytest.MonkeyPatch
) -> WindowRun:
    """Runs the scenario with the scripted keys and clicks.

    The run has the ids the engine got, each with the first tick in which the engine got it.
    """
    tick_count = 0
    engine_step = IRSimEngine.step
    engine_poses = IRSimEngine.set_obstacle_poses
    first_tick_by_engine_id: dict[str, int] = {}

    def step_then_act(engine: IRSimEngine, dt_s: float) -> None:
        nonlocal tick_count
        engine_step(engine, dt_s)
        tick_count += 1
        canvas = pyplot.gcf().canvas
        is_released = (
            script.release_keys_at_tick is not None and tick_count >= script.release_keys_at_tick
        )
        held_keys = script.held_keys if tick_count >= script.hold_keys_from_tick else ()
        for key in held_keys:
            # A held key repeats its press, as the operating system does.
            event_name = "key_release_event" if is_released else "key_press_event"
            KeyEvent(event_name, canvas, key)._process()
        if tick_count == script.remove_all_at_tick:
            _press_button(REMOVE_ALL_LABEL)
        if tick_count in (script.place_person_at_tick, script.place_again_at_tick):
            _place_with_the_mouse(script.person_kind, script.person_start_m)
        if tick_count == script.speed_up_at_tick:
            _press_button(WALKING_SPEED_LABELS[WalkingSpeedChange.FASTER])
        if tick_count == script.close_at_tick:
            CloseEvent("close_event", canvas)._process()

    def record_poses(engine: IRSimEngine, obstacles: tuple[ObstaclePose, ...]) -> None:
        # The engine gets the poses before its step, which is where the tick count goes up.
        for obstacle in obstacles:
            first_tick_by_engine_id.setdefault(obstacle.obstacle_id, tick_count + 1)
        engine_poses(engine, obstacles)

    with monkeypatch.context() as patch:
        patch.setattr(IRSimEngine, "step", step_then_act)
        patch.setattr(IRSimEngine, "set_obstacle_poses", record_poses)
        result = asyncio.run(SimApplication(options).run())
    pyplot.close("all")
    return WindowRun(result, first_tick_by_engine_id)


def _payloads(options: SimOptions, record_type: str) -> list[dict[str, object]]:
    assert options.run_log_path is not None
    records = [json.loads(line) for line in options.run_log_path.read_text().splitlines()]
    return [record["payload"] for record in records if record["type"] == record_type]


def _robot_poses(options: SimOptions) -> list[tuple[object, object, object]]:
    return [
        (tick["x_mm"], tick["y_mm"], tick["heading_deg"]) for tick in _payloads(options, "tick")
    ]


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
@pytest.mark.parametrize("keys", [("down", "left"), ("s", "a")])
def test_keys_drive_the_robot_while_no_person_is_placed(
    root_dir: Path, monkeypatch: pytest.MonkeyPatch, keys: tuple[str, ...]
) -> None:
    # The tester drives the robot to the start of a rehearsal before a person exists.
    options = _options(root_dir, "drive-first", NO_COMMANDS)

    _run_window(options, WindowScript(IDLE_RUN_TICKS, keys), monkeypatch)

    poses = _robot_poses(options)
    assert poses[0] != poses[-1]


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_no_key_drives_the_robot_while_a_person_is_placed(
    root_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # NuuOps drives the robot through ARCL in a rehearsal. A key that the tester holds to
    # walk the person must not change the robot path before, during or after a goto.
    with_keys = _options(root_dir, "with-keys", GOTO_COMMANDS)
    no_keys = _options(root_dir, "no-keys", GOTO_COMMANDS)
    placement = {"place_person_at_tick": EARLY_PLACE_AT_TICK, "person_start_m": BEHIND_ROBOT_M}

    _run_window(
        with_keys,
        WindowScript(GOTO_RUN_TICKS, ROBOT_KEYS, hold_keys_from_tick=3, **placement),
        monkeypatch,
    )
    _run_window(no_keys, WindowScript(GOTO_RUN_TICKS, **placement), monkeypatch)

    poses = _robot_poses(with_keys)
    assert _payloads(with_keys, MANUAL_PERSON_RECORD_TYPE)
    assert poses == _robot_poses(no_keys)
    assert len(set(poses[:REST_TICKS])) == 1
    assert len(set(poses[-REST_TICKS:])) == 1
    assert poses[0] != poses[-1]


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_a_key_held_through_the_placement_stops_the_robot_and_walks_nobody(
    root_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # The tester pressed the key to drive the robot. After the click that places the
    # person, the robot must stand and the new person must not walk off under that key.
    options = _options(root_dir, "handover", NO_COMMANDS)
    script = WindowScript(
        close_at_tick=IDLE_RUN_TICKS, held_keys=("left",), place_person_at_tick=PLACE_AT_TICK
    )

    _run_window(options, script, monkeypatch)

    poses = _robot_poses(options)
    people = _payloads(options, MANUAL_PERSON_RECORD_TYPE)
    assert poses[0] != poses[PLACE_AT_TICK]
    assert len(set(poses[-REST_TICKS:])) == 1
    places = {(person["x_mm"], person["y_mm"]) for person in people}
    assert len(places) == 1
    assert places.pop() == pytest.approx(PERSON_START_MM)


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_a_wandering_person_leaves_the_keys_to_the_robot(
    root_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # Add person and Walk person are separate. Only the walked person takes the keys, has
    # a ground truth record and can fail the run.
    options = _options(root_dir, "wanderer", NO_COMMANDS)
    script = WindowScript(
        close_at_tick=IDLE_RUN_TICKS,
        held_keys=("left",),
        place_person_at_tick=PLACE_AT_TICK,
        person_kind=PlacementKind.PERSON,
    )

    run = _run_window(options, script, monkeypatch)

    poses = _robot_poses(options)
    assert set(run.first_tick_by_engine_id) == {"person-clicked-1"}
    assert poses[-REST_TICKS] != poses[-1]
    assert _payloads(options, MANUAL_PERSON_RECORD_TYPE) == []
    assert run.result.outcomes == ()


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_the_keys_drive_the_robot_again_after_remove_all(
    root_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    options = _options(root_dir, "robot-again", NO_COMMANDS)
    script = WindowScript(
        close_at_tick=IDLE_RUN_TICKS,
        held_keys=("left",),
        hold_keys_from_tick=PLACE_AGAIN_AT_TICK,
        place_person_at_tick=PLACE_AT_TICK,
        remove_all_at_tick=REMOVE_ALL_AT_TICK,
    )

    _run_window(options, script, monkeypatch)

    poses = _robot_poses(options)
    assert len(set(poses[:REMOVE_ALL_AT_TICK])) == 1
    assert poses[REMOVE_ALL_AT_TICK] != poses[-1]


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_clicked_person_walks_with_the_arrows_and_the_robot_stays(
    root_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    options = _options(root_dir, "walk", NO_COMMANDS)
    script = WindowScript(
        close_at_tick=IDLE_RUN_TICKS,
        held_keys=("right",),
        hold_keys_from_tick=WALK_FROM_TICK,
        release_keys_at_tick=RELEASE_AT_TICK,
        place_person_at_tick=PLACE_AT_TICK,
    )

    run = _run_window(options, script, monkeypatch)
    first_tick_by_engine_id = run.first_tick_by_engine_id

    people = _payloads(options, MANUAL_PERSON_RECORD_TYPE)
    x_by_tick = {person["tick_count"]: person["x_mm"] for person in people}
    walked_ticks = RELEASE_AT_TICK - WALK_FROM_TICK
    # The engine gets the two legs for the laser. The body is not a laser target.
    assert set(first_tick_by_engine_id) == LEG_IDS
    assert {person["person_id"] for person in people} == {PERSON_ID}
    # The click comes after the scan of its tick. The ground truth starts with the first
    # tick in which the laser can see the legs, or it would name a person that no scan has.
    assert set(first_tick_by_engine_id.values()) == {PLACE_AT_TICK + 1}
    assert min(x_by_tick) == PLACE_AT_TICK + 1
    assert (people[0]["x_mm"], people[0]["y_mm"]) == pytest.approx(PERSON_START_MM)
    # The person walks at the set speed while the key is down and stands from the tick
    # after the release.
    assert x_by_tick[RELEASE_AT_TICK] == pytest.approx(
        PERSON_START_MM[0] + walked_ticks * WALK_SPEED_MM_PER_TICK
    )
    assert x_by_tick[IDLE_RUN_TICKS] == x_by_tick[RELEASE_AT_TICK]
    assert {person["y_mm"] for person in people} == {people[0]["y_mm"]}
    assert not any(person["is_touching_robot"] for person in people)
    assert len(set(_robot_poses(options))) == 1
    # A rehearsal with no contact has no failed outcome.
    assert run.result.outcomes == ()


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_a_robot_that_drives_into_the_person_fails_the_run(
    root_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # Follow Me must never touch the person. A rehearsal with a contact must not end with
    # exit code 0, or an automated run would count it as passed.
    options = _options(root_dir, "contact", GOTO_COMMANDS, BLIND_LASERS)
    script = WindowScript(close_at_tick=GOTO_RUN_TICKS, place_person_at_tick=EARLY_PLACE_AT_TICK)

    run = _run_window(options, script, monkeypatch)

    people = _payloads(options, MANUAL_PERSON_RECORD_TYPE)
    contact_ticks = [person["tick_count"] for person in people if person["is_touching_robot"]]
    assert contact_ticks
    (outcome,) = run.result.outcomes
    assert (outcome.check_name, outcome.is_passed) == (ROBOT_CONTACT_CHECK_NAME, False)
    assert outcome.reason == f"the robot touched person {PERSON_ID} at tick {contact_ticks[0]}"
    assert run.result.exit_code() == 1


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_remove_all_makes_room_for_a_new_person_without_a_restart(
    root_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # Only one key-walked person can exist, so a wrong click otherwise costs a restart.
    options = _options(root_dir, "remove-all", NO_COMMANDS)
    script = WindowScript(
        close_at_tick=IDLE_RUN_TICKS,
        place_person_at_tick=PLACE_AT_TICK,
        remove_all_at_tick=REMOVE_ALL_AT_TICK,
        place_again_at_tick=PLACE_AGAIN_AT_TICK,
    )

    _run_window(options, script, monkeypatch)

    ticks_by_person: dict[object, list[object]] = {}
    for person in _payloads(options, MANUAL_PERSON_RECORD_TYPE):
        ticks_by_person.setdefault(person["person_id"], []).append(person["tick_count"])
    assert ticks_by_person == {
        PERSON_ID: list(range(PLACE_AT_TICK + 1, REMOVE_ALL_AT_TICK + 1)),
        "walked-person-clicked-2": list(range(PLACE_AGAIN_AT_TICK + 1, IDLE_RUN_TICKS + 1)),
    }


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_the_plus_button_makes_the_walking_person_faster(
    root_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    options = _options(root_dir, "faster", NO_COMMANDS)
    script = WindowScript(
        close_at_tick=RELEASE_AT_TICK,
        held_keys=("right",),
        hold_keys_from_tick=WALK_FROM_TICK,
        place_person_at_tick=PLACE_AT_TICK,
        speed_up_at_tick=SPEED_UP_AT_TICK,
    )

    _run_window(options, script, monkeypatch)

    people = _payloads(options, MANUAL_PERSON_RECORD_TYPE)
    x_by_tick = {person["tick_count"]: person["x_mm"] for person in people}
    before_mm = x_by_tick[SPEED_UP_AT_TICK] - x_by_tick[SPEED_UP_AT_TICK - 1]
    after_mm = x_by_tick[SPEED_UP_AT_TICK + 1] - x_by_tick[SPEED_UP_AT_TICK]
    assert before_mm == pytest.approx(WALK_SPEED_MM_PER_TICK)
    assert after_mm == pytest.approx(FASTER_WALK_SPEED_MM_PER_TICK)
