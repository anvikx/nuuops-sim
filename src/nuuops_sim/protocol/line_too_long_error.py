"""A client line passed the length limit before any line ending."""


class LineTooLongError(Exception):
    """Raised by the line reader. The session closes, since the line boundary is lost."""
