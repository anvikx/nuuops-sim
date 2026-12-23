from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class ArnetCatalogEntry:
    """One request of the catalog, with the texts the robot lists for it."""

    number: int
    name: str
    description: str
    arguments: str
    returns: str
    group: str
    flags: str
