"""Periodic requests in virtual time: the scan client asks for one scan each 100 ms."""

import itertools
from collections.abc import Callable

import pytest

from nuuops_sim.protocol import ArnetSubscriptions

TICK_S = 0.1
SCAN = 1255
NUMBERS = 457


def _payload_of(command: int) -> bytes:
    return command.to_bytes(2, "little")


def _reply_counts(subscriptions: ArnetSubscriptions, step_count: int) -> list[int]:
    return [len(subscriptions.advance(TICK_S, _payload_of)) for _ in range(step_count)]


def test_interval_of_one_tick_gives_one_reply_each_tick() -> None:
    subscriptions = ArnetSubscriptions()
    subscriptions.request(SCAN, 100)

    assert _reply_counts(subscriptions, 5) == [1, 1, 1, 1, 1]


def test_interval_of_two_ticks_gives_ten_replies_in_two_seconds_as_the_robot_does() -> None:
    subscriptions = ArnetSubscriptions()
    subscriptions.request(NUMBERS, 200)

    counts = _reply_counts(subscriptions, 20)

    assert counts[:5] == [1, 0, 1, 0, 1]
    assert sum(counts) == 10


def test_interval_shorter_than_a_tick_gives_one_reply_each_tick_and_no_burst() -> None:
    subscriptions = ArnetSubscriptions()
    subscriptions.request(SCAN, 10)

    assert _reply_counts(subscriptions, 3) == [1, 1, 1]


def test_interval_zero_gives_one_reply_each_step() -> None:
    subscriptions = ArnetSubscriptions()
    subscriptions.request(SCAN, 0)

    assert _reply_counts(subscriptions, 3) == [1, 1, 1]


def test_reply_carries_the_command_and_the_payload_of_this_step() -> None:
    subscriptions = ArnetSubscriptions()
    subscriptions.request(SCAN, 100)

    assert subscriptions.advance(TICK_S, _payload_of) == [(SCAN, _payload_of(SCAN))]


def test_on_change_request_replies_only_when_the_payload_changes() -> None:
    payloads = iter([b"a", b"a", b"b", b"b"])
    subscriptions = ArnetSubscriptions()
    subscriptions.request(SCAN, -1)

    replies = [subscriptions.advance(TICK_S, lambda _: next(payloads)) for _ in range(4)]

    assert replies == [[(SCAN, b"a")], [], [(SCAN, b"b")], []]


def test_interval_below_minus_one_is_ignored() -> None:
    subscriptions = ArnetSubscriptions()
    subscriptions.request(SCAN, -2)

    assert _reply_counts(subscriptions, 3) == [0, 0, 0]


def test_stop_ends_the_replies() -> None:
    subscriptions = ArnetSubscriptions()
    subscriptions.request(SCAN, 100)
    subscriptions.advance(TICK_S, _payload_of)

    subscriptions.stop(SCAN)

    assert _reply_counts(subscriptions, 3) == [0, 0, 0]


def test_stop_of_a_command_that_was_not_requested_does_nothing() -> None:
    subscriptions = ArnetSubscriptions()

    subscriptions.stop(SCAN)

    assert _reply_counts(subscriptions, 1) == [0]


def test_second_request_for_a_command_replaces_the_first_and_does_not_double_it() -> None:
    subscriptions = ArnetSubscriptions()
    subscriptions.request(SCAN, 100)
    subscriptions.request(SCAN, 200)

    assert _reply_counts(subscriptions, 5) == [1, 0, 1, 0, 1]


def test_two_commands_keep_their_own_intervals() -> None:
    subscriptions = ArnetSubscriptions()
    subscriptions.request(SCAN, 100)
    subscriptions.request(NUMBERS, 200)

    assert _reply_counts(subscriptions, 4) == [2, 1, 2, 1]


def _counting_payload_of() -> Callable[[int], bytes]:
    """A new payload for each call, as a laser with noise gives."""
    counter = itertools.count()
    return lambda command: bytes([command % 256, next(counter)])


def test_repeat_sends_the_last_timed_payload_again_then_a_new_one() -> None:
    # The LD-90 capture has 805 such pairs in 8707, and never three equal packets in a row.
    payload_of = _counting_payload_of()
    subscriptions = ArnetSubscriptions()
    subscriptions.request(SCAN, 100)
    first = subscriptions.advance(TICK_S, payload_of)

    subscriptions.repeat_next(SCAN, 1)

    assert subscriptions.advance(TICK_S, payload_of) == first
    assert subscriptions.advance(TICK_S, payload_of) != first


def test_repeat_still_sends_a_reply_on_each_due_step() -> None:
    subscriptions = ArnetSubscriptions()
    subscriptions.request(SCAN, 100)
    subscriptions.advance(TICK_S, _payload_of)

    subscriptions.repeat_next(SCAN, 2)

    assert _reply_counts(subscriptions, 4) == [1, 1, 1, 1]


def test_repeat_with_no_earlier_reply_keeps_its_count_for_the_next_reply() -> None:
    payload_of = _counting_payload_of()
    subscriptions = ArnetSubscriptions()
    subscriptions.request(SCAN, 100)
    subscriptions.repeat_next(SCAN, 1)

    first = subscriptions.advance(TICK_S, payload_of)

    assert subscriptions.advance(TICK_S, payload_of) == first
    assert subscriptions.advance(TICK_S, payload_of) != first


def test_repeat_of_one_command_leaves_the_other_command_new() -> None:
    payload_of = _counting_payload_of()
    subscriptions = ArnetSubscriptions()
    subscriptions.request(SCAN, 100)
    subscriptions.request(NUMBERS, 100)
    scan_before, numbers_before = subscriptions.advance(TICK_S, payload_of)

    subscriptions.repeat_next(SCAN, 1)

    assert subscriptions.advance(TICK_S, payload_of)[0] == scan_before
    assert subscriptions.advance(TICK_S, payload_of)[1] != numbers_before


def test_repeat_does_not_change_an_on_change_request() -> None:
    payloads = iter([b"a", b"b", b"c"])
    subscriptions = ArnetSubscriptions()
    subscriptions.request(SCAN, -1)
    subscriptions.advance(TICK_S, lambda _: next(payloads))

    subscriptions.repeat_next(SCAN, 1)

    assert subscriptions.advance(TICK_S, lambda _: next(payloads)) == [(SCAN, b"b")]


def test_repeat_count_must_be_positive() -> None:
    with pytest.raises(ValueError, match="count"):
        ArnetSubscriptions().repeat_next(SCAN, 0)


def test_stop_drops_a_repeat_that_was_not_used() -> None:
    # A fault given to one request must not make a duplicate in a later request.
    payload_of = _counting_payload_of()
    subscriptions = ArnetSubscriptions()
    subscriptions.request(SCAN, 100)
    subscriptions.repeat_next(SCAN, 1)

    subscriptions.stop(SCAN)
    subscriptions.request(SCAN, 100)

    first = subscriptions.advance(TICK_S, payload_of)
    assert subscriptions.advance(TICK_S, payload_of) != first
