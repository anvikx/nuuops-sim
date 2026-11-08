from pathlib import Path

from pydantic import ValidationError

from nuuops_sim.config.config_load_error import ConfigLoadError
from nuuops_sim.config.scenario_spec import ScenarioSpec
from nuuops_sim.config.yaml_reader import read_yaml_mapping


class ScenarioLoader:
    def load(self, path: Path) -> ScenarioSpec:
        content = read_yaml_mapping(path)
        try:
            return ScenarioSpec.model_validate(content)
        except ValidationError as error:
            msg = f"{path}: invalid scenario:\n{error}"
            raise ConfigLoadError(msg) from error
