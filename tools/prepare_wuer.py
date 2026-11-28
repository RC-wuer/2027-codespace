#!/usr/bin/env python3
"""Prepare writable configuration without overwriting operator changes."""
import shutil
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

root = Path(__file__).resolve().parents[1]
source = Path(get_package_share_directory('wuer_config')) / 'config'
target = root / 'runtime/wuer/config'
target.mkdir(parents=True, exist_ok=True)
for template in source.iterdir():
    destination = target / template.name
    if template.is_file() and not destination.exists():
        shutil.copy2(template, destination)
print(f'Wuer configuration: {target}; existing files preserved')
