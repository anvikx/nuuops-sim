from collections.abc import Sequence

from nuuops_sim.event.navigation_event import NavigationEvent
from nuuops_sim.event.navigation_event_listener import NavigationEventListener
from nuuops_sim.protocol.arcl_line_formatter import ArclLineFormatter
from nuuops_sim.protocol.arcl_line_listener import ArclLineListener
from nuuops_sim.scenario.scripted_command_player import SCRIPTED_SESSION_ID


class ScriptedWireTap(NavigationEventListener):
    """Shows pushed lines to the check evaluators when no TCP client is logged in.

    ArclServer.broadcast skips sessions that are not logged in and flush calls the line
    listeners only for a line that reached a socket. A scripted run has no client, so
    without this tap no evaluator would see "Going to ...".
    Lines skip the outbox, so ARCL connection faults do not affect them.
    ponytail: replace with a virtual session inside ArclServer, then these faults apply too.
    """

    def __init__(self, formatter: ArclLineFormatter, listeners: Sequence[ArclLineListener]) -> None:
        self._formatter = formatter
        self._listeners = tuple(listeners)

    def on_navigation_event(self, event: NavigationEvent) -> None:
        line = self._formatter.format_event(event)
        for listener in self._listeners:
            listener.on_line_sent(event.stamp_us, SCRIPTED_SESSION_ID, line)
