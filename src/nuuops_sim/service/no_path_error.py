class NoPathError(Exception):
    """Start or goal is blocked, or no free route joins them. Navigation answers FailedGoingTo."""
