from collections.abc import Iterator

import matplotlib
import pytest
from matplotlib import pyplot
from matplotlib.backend_bases import CloseEvent, KeyEvent
from matplotlib.figure import Figure

from nuuops_sim.engine import KeyboardDriveInput
from nuuops_sim.model import ManualDriveRequest

FORWARD = ManualDriveRequest(linear_sign=1, angular_sign=0)
NO_DRIVE = ManualDriveRequest(linear_sign=0, angular_sign=0)


@pytest.fixture(autouse=True)
def offscreen_figures() -> Iterator[None]:
    matplotlib.use("Agg")
    yield
    pyplot.close("all")


@pytest.fixture
def figure() -> Figure:
    return pyplot.figure()


def _press(figure: Figure, key: str) -> None:
    KeyEvent("key_press_event", figure.canvas, key)._process()


def _release(figure: Figure, key: str) -> None:
    KeyEvent("key_release_event", figure.canvas, key)._process()


def _attached(figure: Figure) -> KeyboardDriveInput:
    keyboard = KeyboardDriveInput()
    keyboard.attach(figure)
    return keyboard


def test_held_key_drives_until_released(figure: Figure) -> None:
    keyboard = _attached(figure)

    _press(figure, "w")
    assert keyboard.request() == FORWARD

    _release(figure, "w")
    assert keyboard.request() == NO_DRIVE


@pytest.mark.parametrize(
    ("keys", "expected"),
    [
        (["s"], ManualDriveRequest(linear_sign=-1, angular_sign=0)),
        (["a"], ManualDriveRequest(linear_sign=0, angular_sign=1)),
        (["d"], ManualDriveRequest(linear_sign=0, angular_sign=-1)),
        (["up"], ManualDriveRequest(linear_sign=1, angular_sign=0)),
        (["down"], ManualDriveRequest(linear_sign=-1, angular_sign=0)),
        (["left"], ManualDriveRequest(linear_sign=0, angular_sign=1)),
        (["right"], ManualDriveRequest(linear_sign=0, angular_sign=-1)),
        # Both layouts at once do not add up past one sign.
        (["w", "up"], ManualDriveRequest(linear_sign=1, angular_sign=0)),
        (["w", "a"], ManualDriveRequest(linear_sign=1, angular_sign=1)),
        # Opposite keys cancel, so a slip of the finger never drives at double speed.
        (["w", "s"], NO_DRIVE),
    ],
)
def test_keys_combine_into_one_request(
    figure: Figure, keys: list[str], expected: ManualDriveRequest
) -> None:
    keyboard = _attached(figure)

    for key in keys:
        _press(figure, key)

    assert keyboard.request() == expected


def test_repeated_press_counts_once(figure: Figure) -> None:
    # The OS repeats a held key as more press events.
    keyboard = _attached(figure)

    _press(figure, "w")
    _press(figure, "w")

    assert keyboard.request() == FORWARD


def test_other_keys_do_not_drive(figure: Figure) -> None:
    keyboard = _attached(figure)

    _press(figure, "x")

    assert keyboard.request() == NO_DRIVE


def test_window_keys_no_longer_act(figure: Figure) -> None:
    # Matplotlib maps "q" to close the window and "s" to save. IR-SIM may already have removed
    # them from the keymap, so they are set again to prove our own detach.
    _attached(figure)

    with matplotlib.rc_context({"keymap.quit": ["q"]}):
        _press(figure, "q")

    assert pyplot.fignum_exists(figure.number)


def test_closed_window_drops_held_keys(figure: Figure) -> None:
    # A closed window never sends the release, so the robot would drive on.
    keyboard = _attached(figure)
    _press(figure, "w")

    CloseEvent("close_event", figure.canvas)._process()

    assert keyboard.request() == NO_DRIVE
