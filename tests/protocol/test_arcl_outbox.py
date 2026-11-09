import pytest

from nuuops_sim.protocol.arcl_outbox import REORDER_HOLD_LIMIT_US, ArclOutbox

SESSION_ID = "arcl-1"
ONE_SECOND_US = 1_000_000


def texts(outbox: ArclOutbox, now_us: int) -> list[str]:
    return [line.text for line in outbox.release_due(now_us)]


def queue(outbox: ArclOutbox, *lines: str) -> None:
    for line in lines:
        outbox.enqueue(SESSION_ID, line)


def test_lines_leave_in_queue_order() -> None:
    outbox = ArclOutbox()
    queue(outbox, "a", "b", "c")
    assert texts(outbox, 0) == ["a", "b", "c"]
    assert texts(outbox, 1) == []


def test_delay_holds_lines_queued_in_window_and_releases_when_due() -> None:
    outbox = ArclOutbox()
    outbox.release_due(0)
    outbox.delay_output(delay_ms=500, duration_s=2.0)
    queue(outbox, "late")
    assert texts(outbox, 499_000) == []
    assert texts(outbox, 500_000) == ["late"]


def test_delay_does_not_touch_lines_queued_after_window() -> None:
    outbox = ArclOutbox()
    outbox.release_due(0)
    outbox.delay_output(delay_ms=500, duration_s=1.0)
    outbox.release_due(ONE_SECOND_US)
    queue(outbox, "on time")
    assert texts(outbox, ONE_SECOND_US) == ["on time"]


def test_delayed_line_is_overtaken_by_later_undelayed_line() -> None:
    outbox = ArclOutbox()
    outbox.release_due(0)
    outbox.delay_output(delay_ms=900, duration_s=0.5)
    queue(outbox, "delayed")
    outbox.release_due(ONE_SECOND_US // 2)
    queue(outbox, "prompt")
    assert texts(outbox, ONE_SECOND_US) == ["prompt", "delayed"]


def test_drop_next_lines_drops_exactly_count() -> None:
    outbox = ArclOutbox()
    outbox.drop_next_lines(2)
    queue(outbox, "a", "b", "c")
    assert texts(outbox, 0) == ["c"]


def test_drop_count_carries_over_to_later_flush() -> None:
    outbox = ArclOutbox()
    outbox.drop_next_lines(2)
    queue(outbox, "a")
    assert texts(outbox, 0) == []
    queue(outbox, "b", "c")
    assert texts(outbox, 1) == ["c"]


def test_reorder_reverses_the_next_count_lines_only() -> None:
    outbox = ArclOutbox()
    outbox.reorder_next_lines(3)
    queue(outbox, "a", "b", "c", "d")
    assert texts(outbox, 0) == ["c", "b", "a", "d"]


def test_reorder_group_may_span_flushes() -> None:
    outbox = ArclOutbox()
    outbox.reorder_next_lines(2)
    queue(outbox, "Stopping")
    assert texts(outbox, 0) == []
    queue(outbox, "Stopped")
    assert texts(outbox, ONE_SECOND_US // 2) == ["Stopped", "Stopping"]


def test_reorder_with_too_few_lines_releases_reversed_after_hold_limit() -> None:
    outbox = ArclOutbox()
    outbox.reorder_next_lines(5)
    queue(outbox, "a", "b")
    assert texts(outbox, 0) == []
    assert texts(outbox, REORDER_HOLD_LIMIT_US - 1) == []
    assert texts(outbox, REORDER_HOLD_LIMIT_US) == ["b", "a"]


def test_expired_reorder_ends_so_later_lines_pass_in_order() -> None:
    outbox = ArclOutbox()
    outbox.reorder_next_lines(5)
    queue(outbox, "a")
    outbox.release_due(0)
    outbox.release_due(REORDER_HOLD_LIMIT_US)
    queue(outbox, "b", "c")
    assert texts(outbox, REORDER_HOLD_LIMIT_US + 1) == ["b", "c"]


def test_dropped_lines_do_not_count_toward_a_reorder_group() -> None:
    outbox = ArclOutbox()
    outbox.drop_next_lines(1)
    outbox.reorder_next_lines(2)
    queue(outbox, "a", "b", "c")
    assert texts(outbox, 0) == ["c", "b"]


@pytest.mark.parametrize(
    "arm_fault",
    [
        lambda outbox: outbox.drop_next_lines(-1),
        lambda outbox: outbox.reorder_next_lines(-1),
        lambda outbox: outbox.delay_output(-1, 1.0),
        lambda outbox: outbox.delay_output(1, -1.0),
    ],
)
def test_negative_fault_values_are_rejected(arm_fault) -> None:
    with pytest.raises(ValueError, match="negative"):
        arm_fault(ArclOutbox())
