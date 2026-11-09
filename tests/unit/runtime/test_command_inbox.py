from nuuops_sim.protocol import GotoCommand, QueuedArclCommand, StopCommand
from nuuops_sim.runtime import CommandInbox

STOP = StopCommand("stop")
GOTO = GotoCommand("goto Stage", "Stage")


def test_drain_keeps_arrival_order_and_session_and_empties():
    inbox = CommandInbox()
    inbox.submit("arcl-1", STOP)
    inbox.submit("arcl-2", GOTO)
    assert inbox.drain() == [QueuedArclCommand("arcl-1", STOP), QueuedArclCommand("arcl-2", GOTO)]
    assert inbox.drain() == []


def test_submit_after_drain_waits_for_next_drain():
    inbox = CommandInbox()
    inbox.submit("arcl-1", STOP)
    first = inbox.drain()
    inbox.submit("arcl-1", GOTO)
    assert first == [QueuedArclCommand("arcl-1", STOP)]
    assert inbox.drain() == [QueuedArclCommand("arcl-1", GOTO)]
