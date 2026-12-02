from typing import Protocol


class FrameDrawer(Protocol):
    """The sim window. A draw blocks the event loop until it ends."""

    def draw_frame(self) -> None: ...
