import math
from collections.abc import Mapping

from nuuops_sim.config.config_load_error import ConfigLoadError
from nuuops_sim.config.value_source import ValueSource

SOURCE_KEY = "source"
VALUE_KEY = "value"
PARAMETER_KEY = "parameter"
PARAMETER_SEPARATOR = "/"
# MobilePlanner writes bool parameters as these words (map UseRadiusForPlan "Value=false").
MAP_BOOLS = {"true": True, "false": False}


class MapParameterResolver:
    """Replaces every `{source: map, parameter: ...}` entry with the number from the map.

    Runs on the raw YAML before validation, so the profile has one source of truth per value:
    the yaml names the map line and the map gives the number.
    """

    def __init__(self, map_config: Mapping[tuple[str, str], str]) -> None:
        self._map_config = map_config

    def resolve(self, content: object) -> object:
        if isinstance(content, list):
            return [self.resolve(item) for item in content]
        if not isinstance(content, dict):
            return content
        if content.get(SOURCE_KEY) == ValueSource.MAP:
            return self._resolve_entry(content)
        return {key: self.resolve(item) for key, item in content.items()}

    def _resolve_entry(self, entry: dict[object, object]) -> dict[object, object]:
        parameter = entry.get(PARAMETER_KEY)
        if not isinstance(parameter, str):
            msg = "source 'map' needs a parameter such as 'Path Planning Settings/MaxSpeed'"
            raise ConfigLoadError(msg)
        if entry.get(VALUE_KEY) is not None:
            msg = f"{parameter}: source 'map' takes the value from the map, remove 'value'"
            raise ConfigLoadError(msg)
        return {**entry, VALUE_KEY: self._value(parameter)}

    def _value(self, parameter: str) -> float | bool:
        parent, _, name = parameter.rpartition(PARAMETER_SEPARATOR)
        raw_value = self._map_config.get((parent, name))
        if raw_value is None:
            msg = f"{parameter}: parameter not found in the map config"
            raise ConfigLoadError(msg)
        if raw_value in MAP_BOOLS:
            return MAP_BOOLS[raw_value]
        try:
            number = float(raw_value)
        except ValueError as error:
            msg = f"{parameter}: map value {raw_value!r} is not a number or a bool"
            raise ConfigLoadError(msg) from error
        if not math.isfinite(number):
            msg = f"{parameter}: map value {raw_value!r} is not finite"
            raise ConfigLoadError(msg)
        return number
