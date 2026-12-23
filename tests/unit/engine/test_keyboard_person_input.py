from collections.abc import Iterator

import matplotlib
import pytest
from matplotlib import pyplot
from matplotlib.backend_bases import CloseEvent, KeyEvent
from matplotlib.figure import Figure

from nuuops_sim.engine import KeyboardDriveInput, KeyboardPersonInput
from nuuops_sim.engine.keyboard_person_input import HOLD_SAMPLE_LIMIT
from nuuops_sim.model import ManualDriveRequest, PersonMoveRequest

STANDING = PersonMoveRequest(x_sign=0, y_sign=0)
TOWARD_PLUS_Y = PersonMoveRequest(x_sign=0, y_sign=1)
NO_DRIVE = ManualDriveRequest(linear_sign=0, angular_sign=0)
FORWARD = ManualDriveRequest(linear_sign=1, angular_sign=0)
DRIVE_KEYS = ("w", "s", "a", "d", "up", "down", "left", "right")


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


def _attached(figure: Figure) -> KeyboardPersonInput:
    """Keys that no person has claimed: they drive the robot."""
    keyboard = KeyboardPersonInput()
    keyboard.attach(figure)
    return keyboard


def _claimed(figure: Figure) -> KeyboardPersonInput:
    """Keys that a placed person has claimed: the arrows walk the person."""
    keyboard = _attached(figure)
    keyboard.claim_keys()
    return keyboard


def test_no_key_means_standing(figure):
    assert _claimed(figure).sample() == STANDING


@pytest.mark.parametrize(
    ("key", "expected"),
    [
        ("up", PersonMoveRequest(0, 1)),
        ("down", PersonMoveRequest(0, -1)),
        ("right", PersonMoveRequest(1, 0)),
        ("left", PersonMoveRequest(-1, 0)),
    ],
)
def test_arrows_walk_along_the_map_axes(figure, key, expected):
    keyboard = _claimed(figure)

    _press(figure, key)

    assert keyboard.sample() == expected


def test_two_arrows_walk_on_the_diagonal(figure):
    keyboard = _claimed(figure)

    _press(figure, "up")
    _press(figure, "left")

    assert keyboard.sample() == PersonMoveRequest(-1, 1)


def test_opposite_arrows_cancel(figure):
    keyboard = _claimed(figure)

    _press(figure, "up")
    _press(figure, "down")
    _press(figure, "right")

    assert keyboard.sample() == PersonMoveRequest(1, 0)


@pytest.mark.parametrize("key", ["w", "a", "s", "d", "q", "shift+up", " "])
def test_the_robot_drive_keys_and_other_keys_do_not_walk_the_person(figure, key):
    keyboard = _claimed(figure)

    _press(figure, key)

    assert keyboard.sample() == STANDING


def test_release_stops_on_the_next_sample(figure):
    keyboard = _claimed(figure)
    _press(figure, "up")
    assert keyboard.sample() == TOWARD_PLUS_Y

    _release(figure, "up")

    assert keyboard.sample() == STANDING


def test_a_tap_between_two_samples_walks_one_sample(figure):
    # The window delivers key events only when it draws, each 2nd tick. A short tap then
    # comes as a press with its release, and must still nudge the person one step.
    keyboard = _claimed(figure)

    _press(figure, "up")
    _release(figure, "up")

    assert keyboard.sample() == TOWARD_PLUS_Y
    assert keyboard.sample() == STANDING


def test_a_release_with_a_repeat_before_it_adds_no_step(figure):
    # The hold was sampled already, so the release must stop the person on the next
    # sample, also when a key repeat came in the same batch of events.
    keyboard = _claimed(figure)
    _press(figure, "up")
    keyboard.sample()

    _press(figure, "up")
    _release(figure, "up")

    assert keyboard.sample() == STANDING


def test_release_of_all_keys_drops_a_tap(figure):
    keyboard = _claimed(figure)
    _press(figure, "up")
    _release(figure, "up")

    keyboard.release()

    assert keyboard.sample() == STANDING


def test_release_of_one_arrow_keeps_the_other(figure):
    keyboard = _claimed(figure)
    _press(figure, "up")
    _press(figure, "right")
    # Without this sample the right arrow would be a tap, which walks one sample.
    keyboard.sample()

    _release(figure, "right")

    assert keyboard.sample() == TOWARD_PLUS_Y


def test_a_press_with_no_release_ends_after_the_hold_limit(figure):
    # A window that loses the focus with a key down never gets the release. The person
    # must not walk on while the operator types in another window.
    keyboard = _claimed(figure)
    _press(figure, "up")

    samples = [keyboard.sample() for _ in range(HOLD_SAMPLE_LIMIT + 2)]

    assert samples == [TOWARD_PLUS_Y] * HOLD_SAMPLE_LIMIT + [STANDING] * 2


def test_a_key_that_stays_down_keeps_walking_through_its_repeats(figure):
    keyboard = _claimed(figure)
    _press(figure, "up")

    samples = []
    for _ in range(5):
        samples += [keyboard.sample() for _ in range(HOLD_SAMPLE_LIMIT - 2)]
        # The repeat of a held key arrives as one more press.
        _press(figure, "up")

    assert samples == [TOWARD_PLUS_Y] * len(samples)


def test_a_repeat_does_not_add_to_the_hold(figure):
    keyboard = _claimed(figure)
    for _ in range(20):
        _press(figure, "up")

    samples = [keyboard.sample() for _ in range(HOLD_SAMPLE_LIMIT + 1)]

    assert samples[-2:] == [TOWARD_PLUS_Y, STANDING]


def test_each_arrow_has_its_own_hold(figure):
    keyboard = _claimed(figure)
    _press(figure, "up")
    for _ in range(HOLD_SAMPLE_LIMIT - 1):
        keyboard.sample()

    _press(figure, "right")

    assert keyboard.sample() == PersonMoveRequest(1, 1)
    assert keyboard.sample() == PersonMoveRequest(1, 0)


def test_release_call_drops_every_held_key(figure):
    keyboard = _claimed(figure)
    _press(figure, "up")
    _press(figure, "left")

    keyboard.release()

    assert keyboard.sample() == STANDING


def test_closed_window_drops_every_held_key(figure):
    keyboard = _claimed(figure)
    _press(figure, "up")

    CloseEvent("close_event", figure.canvas)._process()

    assert keyboard.sample() == STANDING


def test_attach_takes_the_arrows_from_the_view_history_of_matplotlib(figure):
    manager = figure.canvas.manager
    assert manager.key_press_handler_id is not None
    callbacks = figure.canvas.callbacks.callbacks["key_press_event"]
    assert manager.key_press_handler_id in callbacks

    _attached(figure)

    assert manager.key_press_handler_id not in callbacks


@pytest.mark.parametrize("key", DRIVE_KEYS)
def test_unclaimed_keys_drive_the_robot_as_the_normal_window_does(figure, key):
    # The drive keys are listed in two classes. This keeps the two lists the same.
    keyboard = _attached(figure)
    normal_keyboard = KeyboardDriveInput()
    normal_keyboard.attach(figure)

    _press(figure, key)

    assert not normal_keyboard.request().is_released
    assert keyboard.request() == normal_keyboard.request()


def test_unclaimed_arrows_walk_nobody(figure):
    keyboard = _attached(figure)

    _press(figure, "up")

    assert keyboard.sample() == STANDING
    # The sample took nothing from the robot.
    assert keyboard.request() == FORWARD


@pytest.mark.parametrize("key", DRIVE_KEYS)
def test_claimed_keys_never_drive_the_robot(figure, key):
    # With a robot driver on the same arrows, one held arrow would walk the person and
    # drive the robot.
    keyboard = _claimed(figure)

    _press(figure, key)

    assert keyboard.request() == NO_DRIVE


def test_a_request_takes_nothing_from_the_person(figure):
    keyboard = _claimed(figure)
    _press(figure, "up")
    _release(figure, "up")

    keyboard.request()

    assert keyboard.sample() == TOWARD_PLUS_Y


def test_a_key_that_is_down_at_the_claim_walks_nobody_until_it_is_released(figure):
    # The operator pressed it to drive the robot. The new person must not walk off under it.
    keyboard = _attached(figure)
    _press(figure, "up")
    assert keyboard.request() == FORWARD

    keyboard.claim_keys()
    samples = []
    for _ in range(HOLD_SAMPLE_LIMIT * 2):
        # The key stays down, so its press repeats.
        _press(figure, "up")
        samples.append(keyboard.sample())

    assert samples == [STANDING] * len(samples)
    _release(figure, "up")
    _press(figure, "up")
    assert keyboard.sample() == TOWARD_PLUS_Y


def test_a_key_that_is_down_when_the_keys_are_freed_drives_nothing_until_released(figure):
    # The operator pressed it to walk the person. The robot must not drive off under it
    # when the person is removed.
    keyboard = _claimed(figure)
    _press(figure, "up")
    assert keyboard.sample() == TOWARD_PLUS_Y

    keyboard.free_keys()
    requests = []
    for _ in range(HOLD_SAMPLE_LIMIT * 2):
        _press(figure, "up")
        requests.append(keyboard.request())

    assert requests == [NO_DRIVE] * len(requests)
    _release(figure, "up")
    _press(figure, "up")
    assert keyboard.request() == FORWARD


def test_freed_keys_walk_nobody(figure):
    keyboard = _claimed(figure)
    keyboard.free_keys()

    _press(figure, "up")

    assert keyboard.sample() == STANDING


def test_a_tap_before_the_change_of_owner_is_dropped(figure):
    keyboard = _attached(figure)
    _press(figure, "up")
    _release(figure, "up")

    keyboard.claim_keys()

    assert keyboard.sample() == STANDING


def test_a_lost_release_at_the_change_of_owner_does_not_block_the_key_for_good(figure):
    # The window can lose the release of the key that was down at the change. Without an
    # end the key would do nothing for the rest of the run.
    keyboard = _attached(figure)
    _press(figure, "up")

    keyboard.claim_keys()
    for _ in range(HOLD_SAMPLE_LIMIT):
        keyboard.sample()
    _press(figure, "up")

    assert keyboard.sample() == TOWARD_PLUS_Y


def test_a_drive_key_with_no_release_ends_after_the_hold_limit(figure):
    # The robot must not drive on while the operator types in another window.
    keyboard = _attached(figure)
    _press(figure, "w")

    requests = [keyboard.request() for _ in range(HOLD_SAMPLE_LIMIT + 2)]

    assert requests == [FORWARD] * HOLD_SAMPLE_LIMIT + [NO_DRIVE] * 2


def test_a_drive_key_that_stays_down_keeps_driving_through_its_repeats(figure):
    keyboard = _attached(figure)
    _press(figure, "w")

    requests = []
    for _ in range(5):
        requests += [keyboard.request() for _ in range(HOLD_SAMPLE_LIMIT - 2)]
        _press(figure, "w")

    assert requests == [FORWARD] * len(requests)


def test_a_drive_tap_between_two_requests_drives_one_request(figure):
    keyboard = _attached(figure)

    _press(figure, "w")
    _release(figure, "w")

    assert keyboard.request() == FORWARD
    assert keyboard.request() == NO_DRIVE


def test_opposite_drive_keys_cancel_and_two_forward_keys_are_one_sign(figure):
    keyboard = _attached(figure)

    for key in ("w", "up", "a", "right"):
        _press(figure, key)

    assert keyboard.request() == FORWARD


def test_release_call_drops_the_drive_keys(figure):
    # The runtime calls it at a pause, for the robot as for the person.
    keyboard = _attached(figure)
    _press(figure, "w")

    keyboard.release()

    assert keyboard.request() == NO_DRIVE


def test_closed_window_drops_the_drive_keys(figure):
    keyboard = _attached(figure)
    _press(figure, "w")

    CloseEvent("close_event", figure.canvas)._process()

    assert keyboard.request() == NO_DRIVE
