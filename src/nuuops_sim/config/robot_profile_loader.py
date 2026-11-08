from collections.abc import Mapping
from pathlib import Path

from pydantic import ValidationError

from nuuops_sim.config.config_load_error import ConfigLoadError
from nuuops_sim.config.map_parameter_resolver import MapParameterResolver
from nuuops_sim.config.robot_profile import RobotProfile
from nuuops_sim.config.yaml_reader import read_yaml_mapping


class RobotProfileLoader:
    def load(self, path: Path, map_config: Mapping[tuple[str, str], str]) -> RobotProfile:
        """Loads the profile and fills every `source: map` entry from `map_config`.

        `map_config` is keyed by (parent, name), as MapConfigReader returns it.
        """
        content = read_yaml_mapping(path)
        try:
            resolved = MapParameterResolver(map_config).resolve(content)
            return RobotProfile.model_validate(resolved)
        except ConfigLoadError as error:
            msg = f"{path}: invalid robot profile: {error}"
            raise ConfigLoadError(msg) from error
        except ValidationError as error:
            msg = f"{path}: invalid robot profile:\n{error}"
            raise ConfigLoadError(msg) from error
