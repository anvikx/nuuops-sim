"""mapObjectInfo <name> (ArclBridge.java:429). NuuOps asks about goals only."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class MapObjectInfoCommand:
    command_text: str
    object_name: str
