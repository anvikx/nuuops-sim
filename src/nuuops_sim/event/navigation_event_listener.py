from abc import ABC, abstractmethod

from nuuops_sim.event.navigation_event import NavigationEvent


class NavigationEventListener(ABC):
    """Receives navigation events; implemented by the protocol side."""

    @abstractmethod
    def on_navigation_event(self, event: NavigationEvent) -> None:
        """Handle one event; must not block the tick loop."""
