from matplotlib.backend_bases import Event, KeyEvent
from matplotlib.figure import Figure

from nuuops_sim.model import ManualDriveRequest, PersonMoveRequest
from nuuops_sim.port import ManualDriveInput, PersonMoveInput

# Map axis signs (x, y) of the arrow keys. Names as matplotlib reports them.
_WALK_SIGNS_BY_KEY = {
    "up": (0, 1),
    "down": (0, -1),
    "right": (1, 0),
    "left": (-1, 0),
}
# Drive signs (linear, angular) of W, S, A, D and the arrows, the same as KeyboardDriveInput.
_DRIVE_SIGNS_BY_KEY = {
    "w": (1, 0),
    "up": (1, 0),
    "s": (-1, 0),
    "down": (-1, 0),
    "a": (0, 1),
    "left": (0, 1),
    "d": (0, -1),
    "right": (0, -1),
}
# A press is good for this many reads. The window loses the release when it loses the
# focus with a key down, and matplotlib reports no focus change, so a hold must end without
# one. A key that stays down sends the press again and again, which renews the hold.
#
# 6 reads are 0.6 s of sim time. Key events arrive only when the window draws, each 2nd
# tick, and macOS sends the first repeat 225 ms after the press with its shortest delay. The
# first renewal is then up to 4 reads after the press.
HOLD_SAMPLE_LIMIT = 6


def _sign_of(total: int) -> int:
    return (total > 0) - (total < 0)


class KeyboardPersonInput(PersonMoveInput, ManualDriveInput):
    """The keys of the sim window when one person can be walked. One owner reads them.

    Until the person claims the keys, W, S, A, D and the arrows drive the robot. From the
    claim until the keys are free again, the arrows walk the person and no key drives the
    robot. Each owner must read once for each tick: request() for the robot, sample() for
    the person.

    A lost release ends the hold after at most HOLD_SAMPLE_LIMIT reads. A key that is
    pressed and released between two reads counts for the next read only. A key that is
    down when the owner changes does nothing until it is released, or until its hold ends.
    """

    def __init__(self) -> None:
        self._is_claimed = False
        self._reads_left_by_key: dict[str, int] = {}
        # Keys that went down after the last read. No read has seen them yet.
        self._unread_keys: set[str] = set()
        # Keys that went down and up again after the last read.
        self._tapped_keys: set[str] = set()
        # Keys that were down at the last change of owner and have stayed down since.
        self._muted_keys: set[str] = set()

    def attach(self, figure: Figure) -> None:
        canvas = figure.canvas
        # Matplotlib maps Left and Right to the view history, "s" to save and "q" to close
        # the window. Only the drive and walk keys may act.
        manager = canvas.manager
        if manager is not None and manager.key_press_handler_id is not None:
            canvas.mpl_disconnect(manager.key_press_handler_id)

        canvas.mpl_connect("key_press_event", self._on_press)
        canvas.mpl_connect("key_release_event", self._on_release)
        # A closed window never sends the release.
        canvas.mpl_connect("close_event", self._on_close)

    def sample(self) -> PersonMoveRequest:
        if not self._is_claimed:
            return PersonMoveRequest(x_sign=0, y_sign=0)

        # Opposite keys cancel. W, S, A and D are not walk keys.
        walk_keys = self._read_active_keys().intersection(_WALK_SIGNS_BY_KEY)
        return PersonMoveRequest(
            x_sign=_sign_of(sum(_WALK_SIGNS_BY_KEY[key][0] for key in walk_keys)),
            y_sign=_sign_of(sum(_WALK_SIGNS_BY_KEY[key][1] for key in walk_keys)),
        )

    def request(self) -> ManualDriveRequest:
        if self._is_claimed:
            return ManualDriveRequest(linear_sign=0, angular_sign=0)

        # Opposite keys cancel. W with Up is still one sign, never double speed.
        drive_keys = self._read_active_keys()
        return ManualDriveRequest(
            linear_sign=_sign_of(sum(_DRIVE_SIGNS_BY_KEY[key][0] for key in drive_keys)),
            angular_sign=_sign_of(sum(_DRIVE_SIGNS_BY_KEY[key][1] for key in drive_keys)),
        )

    def release(self) -> None:
        self._reads_left_by_key.clear()
        self._unread_keys.clear()
        self._tapped_keys.clear()
        self._muted_keys.clear()

    def claim_keys(self) -> None:
        self._is_claimed = True
        self._mute_keys_of_old_owner()

    def free_keys(self) -> None:
        self._is_claimed = False
        self._mute_keys_of_old_owner()

    def _mute_keys_of_old_owner(self) -> None:
        # The operator pressed these keys for the old owner. The repeat of a key that stays
        # down looks like a new press, so the key must stay silent until its release.
        self._muted_keys.update(self._reads_left_by_key)
        self._unread_keys.clear()
        self._tapped_keys.clear()

    def _read_active_keys(self) -> set[str]:
        held_keys = tuple(self._reads_left_by_key)
        # The window delivers key events only when it draws, so a short tap arrives as a
        # press with its release. Without the tapped keys such a tap would move nothing.
        active_keys = self._tapped_keys.union(held_keys).difference(self._muted_keys)
        self._tapped_keys.clear()
        self._unread_keys.clear()
        for key in held_keys:
            self._reads_left_by_key[key] -= 1
            if self._reads_left_by_key[key] == 0:
                self._end_hold(key)
        return active_keys

    def _end_hold(self, key: str) -> None:
        self._reads_left_by_key.pop(key, None)
        self._muted_keys.discard(key)

    def _on_press(self, event: KeyEvent) -> None:
        key = event.key
        if key not in _DRIVE_SIGNS_BY_KEY:
            return

        if key not in self._reads_left_by_key:
            self._unread_keys.add(key)
        self._reads_left_by_key[key] = HOLD_SAMPLE_LIMIT

    def _on_release(self, event: KeyEvent) -> None:
        key = event.key or ""
        self._end_hold(key)
        # A hold that a read has seen ends here with no extra step.
        if key in self._unread_keys:
            self._unread_keys.discard(key)
            self._tapped_keys.add(key)

    def _on_close(self, _event: Event) -> None:
        self.release()
