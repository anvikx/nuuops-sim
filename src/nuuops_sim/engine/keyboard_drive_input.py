from matplotlib.backend_bases import Event, KeyEvent
from matplotlib.figure import Figure

from nuuops_sim.model import ManualDriveRequest
from nuuops_sim.port import ManualDriveInput

# W, S, A and D as in IR-SIM, and the arrow keys. Names as matplotlib reports them.
_SIGNS_BY_KEY = {
    "w": (1, 0),
    "up": (1, 0),
    "s": (-1, 0),
    "down": (-1, 0),
    "a": (0, 1),
    "left": (0, 1),
    "d": (0, -1),
    "right": (0, -1),
}


def _sign_of(total: int) -> int:
    return (total > 0) - (total < 0)


class KeyboardDriveInput(ManualDriveInput):
    """W, S, A, D and the arrow keys held in the sim window. Other keys do nothing."""

    def __init__(self) -> None:
        self._held_keys: set[str] = set()

    def attach(self, figure: Figure) -> None:
        canvas = figure.canvas
        # Matplotlib maps "s" to save and "q" to close the window. Only the drive keys may act.
        manager = canvas.manager
        if manager is not None and manager.key_press_handler_id is not None:
            canvas.mpl_disconnect(manager.key_press_handler_id)

        canvas.mpl_connect("key_press_event", self._on_press)
        canvas.mpl_connect("key_release_event", self._on_release)
        # A closed window never sends the release, so the robot would drive on.
        canvas.mpl_connect("close_event", self._on_close)

    def request(self) -> ManualDriveRequest:
        # Opposite keys cancel. W with Up is still one sign, never double speed.
        linear_sign = _sign_of(sum(_SIGNS_BY_KEY[key][0] for key in self._held_keys))
        angular_sign = _sign_of(sum(_SIGNS_BY_KEY[key][1] for key in self._held_keys))
        return ManualDriveRequest(linear_sign=linear_sign, angular_sign=angular_sign)

    def _on_press(self, event: KeyEvent) -> None:
        if event.key in _SIGNS_BY_KEY:
            self._held_keys.add(event.key)

    def _on_release(self, event: KeyEvent) -> None:
        self._held_keys.discard(event.key or "")

    def _on_close(self, _event: Event) -> None:
        self._held_keys.clear()
