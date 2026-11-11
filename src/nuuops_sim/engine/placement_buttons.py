from functools import partial

from matplotlib.axes import Axes
from matplotlib.backend_bases import Event, MouseButton, MouseEvent
from matplotlib.figure import Figure
from matplotlib.widgets import Button

from nuuops_sim.engine.ir_sim_units import m_to_mm
from nuuops_sim.engine.placement import Placement
from nuuops_sim.engine.placement_kind import PlacementKind

# Figure fractions (left, bottom, width, height): a row in the bottom left corner.
FIRST_BUTTON_BOUNDS = (0.01, 0.01, 0.12, 0.05)
BUTTON_GAP = 0.01
BUTTON_LABELS = {
    PlacementKind.BOX: "Add box",
    PlacementKind.PERSON: "Add person",
    PlacementKind.CART: "Add cart",
}
# The matplotlib Button default, so a button that is not armed looks like any other.
IDLE_COLOR = "0.85"
ARMED_COLOR = "gold"


class PlacementButtons:
    """One button per obstacle kind in the sim window.

    A click on a button arms its kind. The next left clicks on the map, as many as the kind
    needs, place one obstacle and disarm the button. A second click on the armed button
    disarms it and drops the points clicked so far. A click while the toolbar pans or zooms
    places nothing.
    """

    def __init__(self) -> None:
        self._buttons: dict[PlacementKind, Button] = {}
        self._map_axes: Axes | None = None
        self._armed_kind: PlacementKind | None = None
        self._points_mm: list[tuple[float, float]] = []
        self._placements: list[Placement] = []

    def attach(self, figure: Figure, map_axes: Axes) -> None:
        left, bottom, width, height = FIRST_BUTTON_BOUNDS
        for index, kind in enumerate(PlacementKind):
            button_left = left + index * (width + BUTTON_GAP)
            button_axes = figure.add_axes((button_left, bottom, width, height))
            button = Button(button_axes, BUTTON_LABELS[kind], color=IDLE_COLOR)
            button.on_clicked(partial(self._on_button, kind))
            # Matplotlib holds widgets weakly. Without this reference the button stops working.
            self._buttons[kind] = button

        # add_axes makes the button current, and IR-SIM and the overlays draw on the current axes.
        figure.sca(map_axes)
        self._map_axes = map_axes
        figure.canvas.mpl_connect("button_press_event", self._on_press)

    def take_placements(self) -> tuple[Placement, ...]:
        """The placements done since the last call, oldest first."""
        placements = tuple(self._placements)
        self._placements.clear()
        return placements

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
