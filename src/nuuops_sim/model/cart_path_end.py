from enum import StrEnum


class CartPathEnd(StrEnum):
    """What a cart does at the last point of its path."""

    STOP = "stop"
    # Drive on to the first point and start again. A path that ends where it starts
    # gives a back and forth route.
    LOOP = "loop"
