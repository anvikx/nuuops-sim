import logging

from nuuops_sim.event.navigation_event import NavigationEvent
from nuuops_sim.event.navigation_event_listener import NavigationEventListener
from nuuops_sim.protocol.arcl_line_formatter import ArclLineFormatter
from nuuops_sim.protocol.arcl_server import ArclServer

_LOG = logging.getLogger(__name__)


class ArclEventRelay(NavigationEventListener):
    """Pushes every navigation event to all logged in clients, as the real robot does."""

    def __init__(self, server: ArclServer, formatter: ArclLineFormatter) -> None:
        self._server = server
        self._formatter = formatter

    def on_navigation_event(self, event: NavigationEvent) -> None:
        line = self._formatter.format_event(event)
        _LOG.info("robot: %s", line)
        self._server.broadcast(line)
