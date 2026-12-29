"""Loads config/vision.yaml and turns the file names in it into full paths."""

from pathlib import Path

import yaml


def package_dir():
    source = Path(__file__).resolve().parents[1]
    if (source / 'config' / 'vision.yaml').exists():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('ur3e_vision'))


def load_settings(path=None):
    path = Path(path).expanduser() if path else package_dir() / 'config' / 'vision.yaml'
    with open(path) as f:
        settings = yaml.safe_load(f)
    for key in ('camera_file', 'model_file'):
        settings[key] = str(package_dir() / settings[key])
    return settings
