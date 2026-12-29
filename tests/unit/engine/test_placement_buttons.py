from collections.abc import Iterator
from itertools import pairwise

import matplotlib
import pytest
from matplotlib import pyplot
from matplotlib.axes import Axes
from matplotlib.backend_bases import MouseButton, MouseEvent, NavigationToolbar2
from matplotlib.figure import Figure

from nuuops_sim.engine import Placement, PlacementButtons, PlacementKind
from nuuops_sim.engine.placement_buttons import (
    ARMED_COLOR,
    BUTTON_LABELS,
    IDLE_COLOR,
    REMOVE_ALL_LABEL,
    WALKING_SPEED_LABELS,
)
from nuuops_sim.model import WalkingSpeedChange

MAP_LIMITS_M = (0.0, 10.0)


@pytest.fixture(autouse=True)
def offscreen_figures() -> Iterator[None]:
    matplotlib.use("Agg")
    yield
    pyplot.close("all")


@pytest.fixture
def map_axes() -> Axes:
    axes = pyplot.figure().add_axes((0.1, 0.2, 0.8, 0.7))
    axes.set_xlim(*MAP_LIMITS_M)
    axes.set_ylim(*MAP_LIMITS_M)
    return axes


@pytest.fixture
def buttons(map_axes: Axes) -> PlacementButtons:
    placement_buttons = PlacementButtons()
    placement_buttons.attach(_figure(map_axes), map_axes)
    return placement_buttons


def _figure(axes: Axes) -> Figure:
    figure = axes.figure
    assert isinstance(figure, Figure)
    return figure


def _button_axes(map_axes: Axes, label: str) -> Axes:
    figure = _figure(map_axes)
    return next(
        axes for axes in figure.axes if any(text.get_text() == label for text in axes.texts)
    )


def _press_button(map_axes: Axes, kind: PlacementKind) -> None:
    _press_label(map_axes, BUTTON_LABELS[kind])


def _press_label(map_axes: Axes, label: str) -> None:
    button_axes = _button_axes(map_axes, label)
    x_px, y_px = button_axes.transAxes.transform((0.5, 0.5))
    canvas = _figure(map_axes).canvas
    MouseEvent("button_press_event", canvas, x_px, y_px, MouseButton.LEFT)._process()
    MouseEvent("button_release_event", canvas, x_px, y_px, MouseButton.LEFT)._process()


def _click_map(
    map_axes: Axes, x_m: float, y_m: float, mouse_button: MouseButton = MouseButton.LEFT
) -> None:
    x_px, y_px = map_axes.transData.transform((x_m, y_m))
    canvas = _figure(map_axes).canvas
    MouseEvent("button_press_event", canvas, x_px, y_px, mouse_button)._process()


def _only_point_mm(placements: tuple[Placement, ...]) -> tuple[float, float]:
    (placement,) = placements
    (point_mm,) = placement.points_mm
    return point_mm


def test_map_click_without_an_armed_button_places_nothing(
    buttons: PlacementButtons, map_axes: Axes
) -> None:
    _click_map(map_axes, 2.0, 3.0)

    assert buttons.take_placements() == ()


@pytest.mark.parametrize(
    "kind", [PlacementKind.BOX, PlacementKind.PERSON, PlacementKind.WALKED_PERSON]
)
def test_one_click_places_one_obstacle_in_mm(
    buttons: PlacementButtons, map_axes: Axes, kind: PlacementKind
) -> None:
    _press_button(map_axes, kind)
    _click_map(map_axes, 2.0, 3.0)

    placements = buttons.take_placements()
    assert placements[0].kind is kind
    assert _only_point_mm(placements) == pytest.approx((2000.0, 3000.0))


def test_button_disarms_after_one_placement(buttons: PlacementButtons, map_axes: Axes) -> None:
    # One click on the button places one obstacle, so a later click to pan or look places none.
    _press_button(map_axes, PlacementKind.BOX)
    _click_map(map_axes, 2.0, 3.0)
    _click_map(map_axes, 5.0, 5.0)

    assert len(buttons.take_placements()) == 1


def test_cart_takes_the_start_and_end_of_its_path(
    buttons: PlacementButtons, map_axes: Axes
) -> None:
    _press_button(map_axes, PlacementKind.CART)
    _click_map(map_axes, 1.0, 1.0)

    assert buttons.take_placements() == ()

    _click_map(map_axes, 6.0, 1.0)

    (placement,) = buttons.take_placements()
    assert placement.kind is PlacementKind.CART
    assert list(placement.points_mm) == [
        pytest.approx((1000.0, 1000.0)),
        pytest.approx((6000.0, 1000.0)),
    ]


def test_repeated_cart_click_does_not_end_the_path(
    buttons: PlacementButtons, map_axes: Axes
) -> None:
    # A path with one point twice has no length, and CartPlan rejects it in the tick.
    _press_button(map_axes, PlacementKind.CART)
    _click_map(map_axes, 1.0, 1.0)
    _click_map(map_axes, 1.0, 1.0)

    assert buttons.take_placements() == ()


def test_second_press_disarms_and_drops_clicked_points(
    buttons: PlacementButtons, map_axes: Axes
) -> None:
    _press_button(map_axes, PlacementKind.CART)
    _click_map(map_axes, 1.0, 1.0)
    _press_button(map_axes, PlacementKind.CART)
    _press_button(map_axes, PlacementKind.CART)
    _click_map(map_axes, 6.0, 1.0)

    assert buttons.take_placements() == ()


def test_other_button_takes_over_the_armed_kind(buttons: PlacementButtons, map_axes: Axes) -> None:
    _press_button(map_axes, PlacementKind.CART)
    _click_map(map_axes, 1.0, 1.0)
    _press_button(map_axes, PlacementKind.BOX)
    _click_map(map_axes, 6.0, 1.0)

    placements = buttons.take_placements()
    assert placements[0].kind is PlacementKind.BOX
    assert _only_point_mm(placements) == pytest.approx((6000.0, 1000.0))


def test_right_click_places_nothing(buttons: PlacementButtons, map_axes: Axes) -> None:
    _press_button(map_axes, PlacementKind.BOX)
    _click_map(map_axes, 2.0, 3.0, MouseButton.RIGHT)

    assert buttons.take_placements() == ()


def test_click_while_the_toolbar_pans_places_nothing(
    buttons: PlacementButtons, map_axes: Axes
) -> None:
    # The pan and zoom tools take left clicks on the map too.
    _press_button(map_axes, PlacementKind.BOX)
    canvas = _figure(map_axes).canvas
    canvas.toolbar = NavigationToolbar2(canvas)
    canvas.toolbar.pan()
    _click_map(map_axes, 2.0, 3.0)

    assert buttons.take_placements() == ()


def test_placements_are_taken_once(buttons: PlacementButtons, map_axes: Axes) -> None:
    _press_button(map_axes, PlacementKind.BOX)
    _click_map(map_axes, 2.0, 3.0)
    buttons.take_placements()

    assert buttons.take_placements() == ()


@pytest.mark.usefixtures("buttons")
def test_armed_button_is_marked_until_the_placement(map_axes: Axes) -> None:
    box_axes = _button_axes(map_axes, BUTTON_LABELS[PlacementKind.BOX])

    _press_button(map_axes, PlacementKind.BOX)
    assert matplotlib.colors.same_color(box_axes.get_facecolor(), ARMED_COLOR)

    _click_map(map_axes, 2.0, 3.0)
    assert matplotlib.colors.same_color(box_axes.get_facecolor(), IDLE_COLOR)


def test_remove_all_is_requested_once_for_each_press(
    buttons: PlacementButtons, map_axes: Axes
) -> None:
    assert not buttons.take_removal_request()

    _press_label(map_axes, REMOVE_ALL_LABEL)

    assert buttons.take_removal_request()
    assert not buttons.take_removal_request()


def test_remove_all_drops_the_placements_that_the_world_does_not_have_yet(
    buttons: PlacementButtons, map_axes: Axes
) -> None:
    # Both clicks can come in one tick. The box clicked before the press must not appear.
    _press_button(map_axes, PlacementKind.BOX)
    _click_map(map_axes, 2.0, 3.0)
    _press_label(map_axes, REMOVE_ALL_LABEL)
    _press_button(map_axes, PlacementKind.PERSON)
    _click_map(map_axes, 5.0, 5.0)

    (placement,) = buttons.take_placements()
    assert placement.kind is PlacementKind.PERSON


def test_remove_all_cancels_the_armed_button(buttons: PlacementButtons, map_axes: Axes) -> None:
    _press_button(map_axes, PlacementKind.CART)
    _click_map(map_axes, 1.0, 1.0)
    _press_label(map_axes, REMOVE_ALL_LABEL)
    _click_map(map_axes, 6.0, 1.0)

    cart_axes = _button_axes(map_axes, BUTTON_LABELS[PlacementKind.CART])
    assert buttons.take_placements() == ()
    assert matplotlib.colors.same_color(cart_axes.get_facecolor(), IDLE_COLOR)


@pytest.mark.usefixtures("buttons")
def test_map_axes_stay_current_after_attach(map_axes: Axes) -> None:
    # IR-SIM and the overlays draw on the current axes, never on a button.
    assert _figure(map_axes).gca() is map_axes


@pytest.mark.parametrize(
    ("kind", "point_count"),
    [
        (PlacementKind.BOX, 1),
        (PlacementKind.PERSON, 1),
        (PlacementKind.WALKED_PERSON, 1),
        (PlacementKind.CART, 2),
    ],
)
def test_kind_needs_its_point_count(kind: PlacementKind, point_count: int) -> None:
    assert kind.point_count == point_count


def test_speed_buttons_ask_for_each_change_once(buttons: PlacementButtons, map_axes: Axes) -> None:
    _press_label(map_axes, WALKING_SPEED_LABELS[WalkingSpeedChange.FASTER])
    _press_label(map_axes, WALKING_SPEED_LABELS[WalkingSpeedChange.FASTER])
    _press_label(map_axes, WALKING_SPEED_LABELS[WalkingSpeedChange.SLOWER])

    assert buttons.take_walking_speed_changes() == (
        WalkingSpeedChange.FASTER,
        WalkingSpeedChange.FASTER,
        WalkingSpeedChange.SLOWER,
    )
    assert buttons.take_walking_speed_changes() == ()


def test_speed_button_keeps_the_armed_button(buttons: PlacementButtons, map_axes: Axes) -> None:
    # The tester can set the speed between the click on Walk person and the click on the map.
    _press_button(map_axes, PlacementKind.WALKED_PERSON)
    _press_label(map_axes, WALKING_SPEED_LABELS[WalkingSpeedChange.FASTER])
    _click_map(map_axes, 2.0, 3.0)

    assert len(buttons.take_placements()) == 1


def test_window_shows_the_latest_walking_speed(buttons: PlacementButtons, map_axes: Axes) -> None:
    buttons.show_walking_speed(400.0)
    buttons.show_walking_speed(600.0)

    assert [text.get_text() for text in _figure(map_axes).texts] == ["Speed 600 mm/s"]


def test_speed_set_before_the_window_exists_is_shown_in_it(map_axes: Axes) -> None:
    placement_buttons = PlacementButtons()
    placement_buttons.show_walking_speed(400.0)
    placement_buttons.attach(_figure(map_axes), map_axes)

    assert [text.get_text() for text in _figure(map_axes).texts] == ["Speed 400 mm/s"]


def test_bottom_row_has_no_overlap_and_fits_the_window(
    buttons: PlacementButtons, map_axes: Axes
) -> None:
    # The longest speed text must not cover a button.
    buttons.show_walking_speed(1400.0)
    figure = _figure(map_axes)
    figure.canvas.draw()
    row = [axes.get_window_extent() for axes in figure.axes if axes is not map_axes]
    row += [text.get_window_extent() for text in figure.texts]
    row.sort(key=lambda box: box.x0)

    assert all(left.x1 <= right.x0 for left, right in pairwise(row))
    assert row[-1].x1 <= figure.bbox.x1
