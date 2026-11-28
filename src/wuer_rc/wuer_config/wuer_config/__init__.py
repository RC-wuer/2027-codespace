"""Wuer configuration templates are installed; mutable copies live in runtime."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory


def config_path(name):
    directory = os.environ.get('ROBOCON_WUER_CONFIG_DIR')
    if directory:
        return str(Path(directory) / name)
    return str(Path(get_package_share_directory('wuer_config')) / 'config' / name)


def runtime_path(name):
    directory = os.environ.get('ROBOCON_RUNTIME_DIR')
    if not directory:
        raise RuntimeError('Source tools/env.bash to select the project runtime directory')
    return str(Path(directory) / 'wuer' / name)


def model_path():
    # No model was supplied. Never silently download or use a different model.
    return os.environ.get('ROBOCON_WEAPON_MODEL', '')
