"""Load the high-level dataset choices shared by post-processing entry points."""

from dataclasses import dataclass
import os
from pathlib import Path

import yaml


DEFAULT_CONFIG = Path(__file__).resolve().parents[5] / "postprocessing.yaml"
SUPPORTED_ROBOT_TYPES = ("anymal",)


@dataclass(frozen=True)
class DatasetSettings:
    robot_type: str
    radar: bool


class _SettingsLoader(yaml.SafeLoader):
    pass


def _unique_mapping(loader, node):
    # A repeated flag must not silently override an earlier value in the file.
    result = {}
    for key, value in loader.construct_pairs(node):
        if not isinstance(key, str):
            raise ValueError("Dataset setting names must be strings")
        if key in result:
            raise ValueError("Duplicate dataset setting: " + key)
        result[key] = value
    return result


_SettingsLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _unique_mapping)


def resolve_dataset_config(mission_data, explicit=None):
    """Prefer an explicit file, then the dataset copy, then repository defaults."""
    if explicit is not None:
        return Path(explicit)
    candidate = Path(mission_data) / DEFAULT_CONFIG.name
    # A broken symlink must fail to load rather than silently select defaults.
    return candidate if os.path.lexists(candidate) else DEFAULT_CONFIG


def load_dataset_settings(path):
    with Path(path).open() as stream:
        config = yaml.load(stream, Loader=_SettingsLoader)
    if not isinstance(config, dict):
        raise ValueError("Dataset settings must be a YAML mapping")
    required = {"robot_type", "radar"}
    missing, unknown = required - config.keys(), config.keys() - required
    if missing:
        raise ValueError("Missing dataset settings: " + ", ".join(sorted(missing)))
    if unknown:
        raise ValueError("Unknown dataset settings: " + ", ".join(sorted(unknown)))
    if config["robot_type"] not in SUPPORTED_ROBOT_TYPES:
        raise ValueError("Unsupported robot_type; supported values: " + ", ".join(SUPPORTED_ROBOT_TYPES))
    # In particular, reject strings such as "false" and numeric 0/1: their
    # Python truthiness could otherwise enable the wrong calibration path.
    if type(config["radar"]) is not bool:
        raise ValueError("radar must be a YAML boolean (true or false)")
    return DatasetSettings(**config)
