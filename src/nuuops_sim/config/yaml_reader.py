from pathlib import Path

import yaml

from nuuops_sim.config.config_load_error import ConfigLoadError


def read_yaml_mapping(path: Path) -> object:
    try:
        content = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as error:
        msg = f"{path}: cannot read file: {error}"
        raise ConfigLoadError(msg) from error
    if not isinstance(content, dict):
        msg = f"{path}: top level must be a mapping"
        raise ConfigLoadError(msg)
    return content
