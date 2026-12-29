from functools import partial

from matplotlib.axes import Axes
from matplotlib.backend_bases import Event, MouseButton, MouseEvent
from matplotlib.figure import Figure
from matplotlib.text import Text
from matplotlib.widgets import Button

from nuuops_sim.engine.ir_sim_units import m_to_mm
from nuuops_sim.engine.placement import Placement
from nuuops_sim.engine.placement_kind import PlacementKind
from nuuops_sim.model import WalkingSpeedChange

# Figure fractions (left, bottom, width, height): a row in the bottom left corner.
FIRST_BUTTON_BOUNDS = (0.01, 0.01, 0.12, 0.05)
BUTTON_GAP = 0.01
BUTTON_LABELS = {
    PlacementKind.BOX: "Add box",
    PlacementKind.PERSON: "Add person",
    PlacementKind.WALKED_PERSON: "Walk person",
    PlacementKind.CART: "Add cart",
}
REMOVE_ALL_LABEL = "Remove all"
# To the right of the button row: the speed text, then its two buttons.
# The right end of the text, so it stays next to the buttons at any window size.
WALKING_SPEED_TEXT_POSITION = (0.89, 0.035)
WALKING_SPEED_LABELS = {
    WalkingSpeedChange.SLOWER: "-",
    WalkingSpeedChange.FASTER: "+",
}
WALKING_SPEED_BUTTON_BOUNDS = {
    WalkingSpeedChange.SLOWER: (0.90, 0.01, 0.04, 0.05),
    WalkingSpeedChange.FASTER: (0.95, 0.01, 0.04, 0.05),
}
# The matplotlib Button default, so a button that is not armed looks like any other.
IDLE_COLOR = "0.85"
ARMED_COLOR = "gold"


class PlacementButtons:
    """One button per obstacle kind in the sim window, one to remove what they placed,
    and two for the speed of the walked person.

    A click on a button arms its kind. The next left clicks on the map, as many as the kind
    needs, place one obstacle and disarm the button. A second click on the armed button
    disarms it and drops the points clicked so far. A click while the toolbar pans or zooms
    places nothing.

    The remove button also disarms, and drops the placements that nobody has taken yet.
    A speed button leaves an armed button armed.
    """

    def __init__(self) -> None:
        self._buttons: dict[PlacementKind, Button] = {}
        self._remove_all_button: Button | None = None
        self._map_axes: Axes | None = None
        self._armed_kind: PlacementKind | None = None
        self._points_mm: list[tuple[float, float]] = []
        self._placements: list[Placement] = []
        self._is_removal_requested = False
        self._walking_speed_buttons: list[Button] = []
        self._walking_speed_changes: list[WalkingSpeedChange] = []
        self._walking_speed_label = ""
        self._walking_speed_text: Text | None = None

    def attach(self, figure: Figure, map_axes: Axes) -> None:
        # Matplotlib holds widgets weakly. Without these references the buttons stop working.
        for index, kind in enumerate(PlacementKind):
            button = _add_button(figure, index, BUTTON_LABELS[kind])
            button.on_clicked(partial(self._on_button, kind))
            self._buttons[kind] = button
        self._remove_all_button = _add_button(figure, len(PlacementKind), REMOVE_ALL_LABEL)
        self._remove_all_button.on_clicked(self._on_remove_all)
        self._add_walking_speed_controls(figure)

        # add_axes makes the button current, and IR-SIM and the overlays draw on the current axes.
        figure.sca(map_axes)
        self._map_axes = map_axes
        figure.canvas.mpl_connect("button_press_event", self._on_press)

    def take_placements(self) -> tuple[Placement, ...]:
        """The placements done since the last call, oldest first."""
        placements = tuple(self._placements)
        self._placements.clear()
        return placements

    def take_removal_request(self) -> bool:
        """Whether the remove button was pressed since the last call.

        The placements still to take came after the press, so do the removal first.
        """
        is_requested = self._is_removal_requested
        self._is_removal_requested = False
        return is_requested

    def take_walking_speed_changes(self) -> tuple[WalkingSpeedChange, ...]:
        """The speed changes asked for since the last call, oldest first."""
        changes = tuple(self._walking_speed_changes)
        self._walking_speed_changes.clear()
        return changes

    def show_walking_speed(self, speed_mm_s: float) -> None:
        """Shows the speed in the window, or keeps it for a window that comes later."""
        self._walking_speed_label = f"Speed {speed_mm_s:.0f} mm/s"
        if self._walking_speed_text is None:
            return
        # A new text marks the figure as changed, and the next frame of the sim draws it.
        self._walking_speed_text.set_text(self._walking_speed_label)

    def _add_walking_speed_controls(self, figure: Figure) -> None:
        self._walking_speed_text = figure.text(
            *WALKING_SPEED_TEXT_POSITION, self._walking_speed_label, ha="right", va="center"
        )
        for change, bounds in WALKING_SPEED_BUTTON_BOUNDS.items():
            button = _add_button_at(figure, bounds, WALKING_SPEED_LABELS[change])
            button.on_clicked(partial(self._on_walking_speed, change))
            self._walking_speed_buttons.append(button)

    def _on_walking_speed(self, change: WalkingSpeedChange, _event: Event) -> None:
        self._walking_speed_changes.append(change)

    def _on_remove_all(self, _event: Event) -> None:
        self._is_removal_requested = True
        self._placements.clear()
        self._arm(None)

    def _on_button(self, kind: PlacementKind, _event: Event) -> None:
        self._arm(None if kind is self._armed_kind else kind)

    def _on_press(self, event: Event) -> None:
        kind = self._armed_kind
        point_mm = self._map_point_mm(event)
        # A cart path with one point twice has no length, so a repeated click adds nothing.
        if kind is None or point_mm is None or point_mm in self._points_mm:
            return

        self._points_mm.append(point_mm)
        if len(self._points_mm) < kind.point_count:
            return

        self._placements.append(Placement(kind, tuple(self._points_mm)))
        self._arm(None)

    def _map_point_mm(self, event: Event) -> tuple[float, float] | None:
        """The map point of a left click on the map, or None for any other event."""
        map_axes = self._map_axes
        if not isinstance(event, MouseEvent) or map_axes is None:
            return None
        if event.inaxes is not map_axes or event.button is not MouseButton.LEFT:
            return None
        # The toolbar pan and zoom also take left clicks on the map.
        if map_axes.get_navigate_mode() is not None or event.xdata is None or event.ydata is None:
            return None
        return m_to_mm(float(event.xdata)), m_to_mm(float(event.ydata))

    def _arm(self, kind: PlacementKind | None) -> None:
        self._armed_kind = kind
        self._points_mm.clear()
        for button_kind, button in self._buttons.items():
            color = ARMED_COLOR if button_kind is kind else IDLE_COLOR
            button.color = color
            button.ax.set_facecolor(color)
            button.ax.figure.canvas.draw_idle()


def _add_button(figure: Figure, index: int, label: str) -> Button:
    left, bottom, width, height = FIRST_BUTTON_BOUNDS
    button_left = left + index * (width + BUTTON_GAP)
    return _add_button_at(figure, (button_left, bottom, width, height), label)


def _add_button_at(figure: Figure, bounds: tuple[float, float, float, float], label: str) -> Button:
    return Button(figure.add_axes(bounds), label, color=IDLE_COLOR)
