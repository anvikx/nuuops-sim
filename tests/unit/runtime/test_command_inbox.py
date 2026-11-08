from nuuops_sim.runtime import CommandInbox


def test_drain_keeps_arrival_order_and_empties():
    inbox = CommandInbox[str]()
    inbox.put("a")
    inbox.put("b")
    assert inbox.drain() == ["a", "b"]
    assert inbox.drain() == []


def test_put_after_drain_waits_for_next_drain():
    inbox = CommandInbox[int]()
    inbox.put(1)
    first = inbox.drain()
    inbox.put(2)
    assert first == [1]
    assert inbox.drain() == [2]
