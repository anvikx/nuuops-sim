class NgsiLdRequestError(Exception):
    """One Orion-LD request failed: no connection, timeout, bad reply or a non success status."""
