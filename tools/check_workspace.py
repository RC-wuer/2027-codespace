#!/usr/bin/env python3
"""Static checks; does not import launch files or start any ROS process."""
import ast
import json
import sys
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml

root = Path(__file__).resolve().parents[1]
errors = []
packages = {}
for manifest in (root / 'src').rglob('package.xml'):
    tree = ET.parse(manifest).getroot()
    name = tree.findtext('name')
    if name in packages:
        errors.append(f'Duplicate package {name}')
    packages[name] = manifest.parent
    for dependency in tree:
        if 'depend' not in dependency.tag:
            continue
        value = dependency.text.strip()
        # System rosdep keys do not necessarily have an ament index entry.
        if value.startswith(('nav2_', 'robocon_', 'livox_', 'fast_lio', 'chassis_driver_')):
            if not (Path('/opt/ros/humble/share') / value).is_dir() and not any(
                    ET.parse(p).getroot().findtext('name') == value for p in (root/'src').rglob('package.xml')):
                errors.append(f'{name}: missing ROS package {value}')
count = 0
for base in (root/'src', root/'tools'):
    for path in base.rglob('*'):
        if not path.is_file() or '__pycache__' in path.parts:
            continue
        try:
            if path.suffix == '.py': ast.parse(path.read_text()); count += 1
            elif path.suffix == '.json': json.loads(path.read_text()); count += 1
            elif path.suffix in ('.yaml', '.yml', '.rviz'):
                content = path.read_text()
                if content.startswith('%YAML:1.0'):
                    import cv2
                    storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
                    assert storage.isOpened(), 'Invalid OpenCV FileStorage YAML'
                    storage.release()
                    count += 1
                    continue
                data = yaml.safe_load(content); count += 1
                if isinstance(data, dict) and 'image' in data:
                    assert (path.parent / data['image']).is_file(), f'missing image: {data["image"]}'
            elif path.suffix in ('.xml', '.world', '.sdf', '.xacro', '.dae'):
                if path.name == 'robocon_geoms.xml' and 'simulation' in path.parts:
                    # Upstream split_obj emits sibling asset/body fragments, not a document.
                    ET.fromstring('<fragments>' + path.read_text() + '</fragments>')
                else:
                    ET.parse(path)
                count += 1
        except Exception as error:
            errors.append(f'{path.relative_to(root)}: {error}')
        if base == root/'src' and path.suffix in ('.py', '.yaml', '.json', '.cpp', '.hpp', '.h'):
            text = path.read_text(errors='replace')
            for stale in ('/home/cas/robocon_ws', 'robocon_room.yaml', 'GND.yaml', 'ROS2_ws/wuer_rc'):
                if stale in text:
                    errors.append(f'{path.relative_to(root)}: stale path {stale}')
for name, package in packages.items():
    for folder in ('build', 'install', 'log'):
        if (package/folder).exists(): errors.append(f'Nested artifact: {package/folder}')
    installed = root/'install'/name/'share'/name
    if installed.exists():
        for folder in ('config', 'launch', 'maps', 'rviz'):
            for source in (package/folder).rglob('*'):
                if source.is_file() and '__pycache__' not in source.parts:
                    target = installed / source.relative_to(package)
                    if not target.is_file() or source.read_bytes() != target.read_bytes():
                        errors.append(f'Installed resource missing/stale: {target}')
print('Packages:', ', '.join(sorted(packages)))
print(f'Parsed {count} Python/XML/JSON/YAML/RViz files')
for error in errors: print('ERROR:', error, file=sys.stderr)
print('PASS' if not errors else 'FAIL')
sys.exit(bool(errors))
