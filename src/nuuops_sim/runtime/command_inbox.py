class CommandInbox[T]:
    """Commands put during a tick wait for the next drain, which keeps ticks deterministic."""

    def __init__(self) -> None:
        self._queue: list[T] = []

    def put(self, command: T) -> None:
        self._queue.append(command)

    def drain(self) -> list[T]:
        drained = self._queue
        self._queue = []
        return drained
