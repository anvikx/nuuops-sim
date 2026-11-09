class HttpRequestError(Exception):
    """A request the server rejects. The status and the reason text are safe to send back."""

    def __init__(self, status: int, reason: str) -> None:
        super().__init__(reason)
        self.status = status
        self.reason = reason
