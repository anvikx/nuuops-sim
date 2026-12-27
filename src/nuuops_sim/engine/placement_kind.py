from enum import StrEnum
from typing import assert_never


class PlacementKind(StrEnum):
    """What clicks on the map in the sim window put there."""

    BOX = "box"
    PERSON = "person"
    WALKED_PERSON = "walked-person"
    CART = "cart"

    @property
    def point_count(self) -> int:
        """Map clicks for one obstacle: its place, or the start and end of a cart path."""
        match self:
            case PlacementKind.BOX | PlacementKind.PERSON | PlacementKind.WALKED_PERSON:
                return 1
            case PlacementKind.CART:
                return 2
            case _:
                assert_never(self)
