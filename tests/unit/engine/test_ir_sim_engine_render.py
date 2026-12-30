from collections.abc import Iterator

import matplotlib
import pytest
from engine_helpers import CENTRE_LASER, WALL_X_MM, make_body, make_world
from matplotlib import pyplot
from matplotlib.backend_bases import CloseEvent, KeyEvent, LocationEvent
from matplotlib.collections import LineCollection, PathCollection
from matplotlib.patches import Circle, Polygon

from nuuops_sim.engine import IRSimEngine, IRSimSceneBuilder, KeyboardDriveInput, RenderMode
from nuuops_sim.engine.ir_sim_scene_builder import PLANNED_PATH_LABEL, STEP_TIME_S
from nuuops_sim.model import (
    CircleShape,
    Dock,
    ForbiddenArea,
    Goal,
    ManualDriveRequest,
    ObstaclePose,
    Pose,
    Twist,
    WorldModel,
)
from nuuops_sim.service import StaticMapRayCaster

START = Pose(0.0, 0.0, 0.0)
CURVE = Twist(linear_mm_s=400.0, angular_deg_s=20.0)
STEP_COUNT = 20
IRSIM_KEYBOARD_CLOSE = "irsim.gui.keyboard_control.KeyboardControl.close"
IRSIM_RENDER = "irsim.env.env_base.EnvBase.render"
L_SHAPED_PATH_MM = ((0.0, 0.0), (1000.0, 0.0), (1000.0, 1000.0))
PERSON_RADIUS_MM = 250.0


@pytest.fixture(autouse=True)
def offscreen_figures() -> Iterator[None]:
    # Agg keeps the window off the screen in tests. IR-SIM draws the same artists either way.
    matplotlib.use("Agg")
    yield
    pyplot.close("all")


def _world_with_features() -> WorldModel:
    world = make_world()
    return WorldModel(
        line_segments_mm=world.line_segments_mm,
        points_mm=world.points_mm,
        goals=(Goal("Stage", Pose(1000.0, 0.0, 90.0)),),
        docks=(Dock("Dock1", Pose(0.0, 1000.0, 0.0)),),
        forbidden_areas=(ForbiddenArea("Stairs", ((0.0, 0.0), (500.0, 0.0), (500.0, 500.0))),),
        routes=world.routes,
        min_corner_mm=world.min_corner_mm,
        max_corner_mm=world.max_corner_mm,
    )


def _pose_after_curve(render_mode: RenderMode) -> Pose:
    engine = IRSimEngine(IRSimSceneBuilder(render_mode))
    engine.reset(make_world(), make_body(CENTRE_LASER), START)
    for _ in range(STEP_COUNT):
        engine.set_body_velocity(CURVE)
        engine.step(STEP_TIME_S)
    return engine.true_pose()


def test_window_frames_the_whole_map() -> None:
    IRSimSceneBuilder(RenderMode.WINDOW).build(make_world(), make_body(CENTRE_LASER), START)

    axes = pyplot.gca()
    assert axes.get_xlim() == pytest.approx((-1.0, 6.0))
    assert axes.get_ylim() == pytest.approx((-6.0, 6.0))


def test_window_draws_map_points() -> None:
    # IR-SIM draws no point map, yet the lasers hit it, so without these the rays stop at
    # walls nobody can see.
    world = make_world()
    IRSimSceneBuilder(RenderMode.WINDOW).build(world, make_body(CENTRE_LASER), START)

    offsets = [
        collection.get_offsets()
        for collection in pyplot.gca().collections
        if isinstance(collection, PathCollection)
    ]
    assert any(len(points) == len(world.points_mm) for points in offsets)


def test_window_labels_goals_and_docks() -> None:
    IRSimSceneBuilder(RenderMode.WINDOW).build(
        _world_with_features(), make_body(CENTRE_LASER), START
    )

    labels = {text.get_text() for text in pyplot.gca().texts}
    assert {"Stage", "Dock1"} <= labels


def test_window_shades_forbidden_areas() -> None:
    IRSimSceneBuilder(RenderMode.WINDOW).build(
        _world_with_features(), make_body(CENTRE_LASER), START
    )

    areas = [patch for patch in pyplot.gca().patches if patch.get_label() == "Stairs"]
    assert len(areas) == 1
    assert isinstance(areas[0], Polygon)


def test_window_ignores_ir_sim_keys(monkeypatch: pytest.MonkeyPatch) -> None:
    # IR-SIM keys pause, reset or quit its world behind the sim, so the robot would freeze
    # or jump while the sim clock runs on. Matplotlib holds its handlers weakly, so keep
    # the IR-SIM keyboard alive and never closed: the keys must stay off without help from
    # garbage collection or from close().
    kept_alive: list[object] = []

    def keep_open(keyboard: object) -> None:
        kept_alive.append(keyboard)

    monkeypatch.setattr(IRSIM_KEYBOARD_CLOSE, keep_open)
    scene = IRSimSceneBuilder(RenderMode.WINDOW).build(make_world(), make_body(CENTRE_LASER), START)
    canvas = pyplot.gcf().canvas

    LocationEvent("figure_enter_event", canvas, 0, 0)._process()
    KeyEvent("key_press_event", canvas, " ")._process()
    KeyEvent("key_release_event", canvas, " ")._process()

    assert len(kept_alive) == 1
    assert "Pause" not in scene.irsim_environment.status


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_window_draws_the_trail() -> None:
    engine = IRSimEngine(IRSimSceneBuilder(RenderMode.WINDOW))
    engine.reset(make_world(), make_body(CENTRE_LASER), START)
    for _ in range(STEP_COUNT):
        engine.set_body_velocity(CURVE)
        engine.step(STEP_TIME_S)
    engine.draw_frame()

    pose = engine.true_pose()
    trail_ends = [
        (line.get_xydata()[-1], len(line.get_xydata()))
        for line in pyplot.gca().get_lines()
        if len(line.get_xydata()) > 1
    ]
    assert any(
        point_count > STEP_COUNT // 2 and end == pytest.approx((pose.x_mm / 1000, pose.y_mm / 1000))
        for end, point_count in trail_ends
    )


def test_only_draw_frame_draws_the_window(monkeypatch: pytest.MonkeyPatch) -> None:
    # The tick loop draws after it sends the ARCL replies, so a step must not draw.
    draw_count = 0

    def count_draw(*_args: object, **_kwargs: object) -> None:
        nonlocal draw_count
        draw_count += 1

    monkeypatch.setattr(IRSIM_RENDER, count_draw)
    engine = IRSimEngine(IRSimSceneBuilder(RenderMode.WINDOW))
    engine.reset(make_world(), make_body(CENTRE_LASER), START)

    engine.step(STEP_TIME_S)
    assert draw_count == 0

    engine.draw_frame()
    assert draw_count == 1


def test_window_draws_the_planned_path() -> None:
    engine = IRSimEngine(IRSimSceneBuilder(RenderMode.WINDOW))
    engine.reset(make_world(), make_body(CENTRE_LASER), START)

    engine.show_planned_path(L_SHAPED_PATH_MM)

    (path_line,) = [
        line for line in pyplot.gca().get_lines() if line.get_label() == PLANNED_PATH_LABEL
    ]
    assert path_line.get_xydata().tolist() == [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]

    engine.show_planned_path(())

    assert len(path_line.get_xydata()) == 0


def _person_at(x_mm: float) -> ObstaclePose:
    return ObstaclePose("person_1", x_mm, 1000.0, 0.0, CircleShape(PERSON_RADIUS_MM))


def _person_circle_centre() -> tuple[float, float]:
    axes = pyplot.gca()
    (circle,) = [
        patch
        for patch in axes.patches
        if isinstance(patch, Circle) and patch.get_radius() == PERSON_RADIUS_MM / 1000
    ]
    # IR-SIM draws the circle once and moves it with a patch transform, so read the centre
    # through that transform, in map metres.
    centre_px = circle.get_transform().transform(circle.get_center())
    x_m, y_m = axes.transData.inverted().transform(centre_px)
    return float(x_m), float(y_m)


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_window_redraws_a_moved_obstacle() -> None:
    # The obstacles move by pose each tick, so the window must draw each new pose.
    engine = IRSimEngine(IRSimSceneBuilder(RenderMode.WINDOW))
    engine.reset(make_world(), make_body(CENTRE_LASER), START)
    engine.set_obstacle_poses([_person_at(1000.0)])
    engine.step(STEP_TIME_S)

    engine.set_obstacle_poses([_person_at(2000.0)])
    engine.step(STEP_TIME_S)

    assert _person_circle_centre() == pytest.approx((2.0, 1.0))


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_drawn_beams_stop_at_the_wall() -> None:
    # IR-SIM draws the beams, but it does not see the map when a map ray caster is given.
    engine = IRSimEngine(
        IRSimSceneBuilder(RenderMode.WINDOW, map_ray_caster_type=StaticMapRayCaster)
    )
    engine.reset(make_world(), make_body(CENTRE_LASER), START)
    engine.step(STEP_TIME_S)

    engine.draw_frame()

    (beams,) = [
        collection
        for collection in pyplot.gca().collections
        if isinstance(collection, LineCollection)
        and len(collection.get_segments()) == CENTRE_LASER.beam_count
    ]
    beam_end_x_m, _ = beams.get_segments()[CENTRE_LASER.beam_count // 2][-1]
    # Beam points are in the laser frame.
    assert beam_end_x_m == pytest.approx((WALL_X_MM - CENTRE_LASER.mount_x_mm) / 1000)


def test_headless_ignores_the_planned_path() -> None:
    engine = IRSimEngine(IRSimSceneBuilder(RenderMode.HEADLESS))
    engine.reset(make_world(), make_body(CENTRE_LASER), START)

    engine.show_planned_path(L_SHAPED_PATH_MM)

    assert pyplot.get_fignums() == []


def test_closing_the_window_tells_the_listener() -> None:
    engine = IRSimEngine(IRSimSceneBuilder(RenderMode.WINDOW))
    engine.reset(make_world(), make_body(CENTRE_LASER), START)
    close_count = 0

    def count_close() -> None:
        nonlocal close_count
        close_count += 1

    engine.on_window_closed(count_close)
    CloseEvent("close_event", pyplot.gcf().canvas)._process()

    assert close_count == 1


def test_headless_has_no_window_to_close() -> None:
    engine = IRSimEngine(IRSimSceneBuilder(RenderMode.HEADLESS))
    engine.reset(make_world(), make_body(CENTRE_LASER), START)

    engine.on_window_closed(lambda: None)

    assert pyplot.get_fignums() == []


def test_window_hands_its_keys_to_the_keyboard() -> None:
    keyboard = KeyboardDriveInput()
    IRSimSceneBuilder(RenderMode.WINDOW, keyboard).build(
        make_world(), make_body(CENTRE_LASER), START
    )

    KeyEvent("key_press_event", pyplot.gcf().canvas, "w")._process()

    assert keyboard.request() == ManualDriveRequest(linear_sign=1, angular_sign=0)


def test_headless_draws_no_figure() -> None:
    IRSimSceneBuilder(RenderMode.HEADLESS).build(make_world(), make_body(CENTRE_LASER), START)

    assert pyplot.get_fignums() == []


@pytest.mark.filterwarnings("ignore:FigureCanvasAgg is non-interactive")
def test_rendering_does_not_change_the_motion() -> None:
    assert _pose_after_curve(RenderMode.WINDOW) == _pose_after_curve(RenderMode.HEADLESS)
