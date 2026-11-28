import os
from glob import glob
from setuptools import setup

PACKAGE = "test_py"

setup(
    name=PACKAGE,
    version="0.0.0",
    packages=[PACKAGE],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/test_py']),
        ('share/test_py', ['package.xml']),
        (os.path.join('share', PACKAGE, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "test_services = test_py.test_services:main",
            "test_vision_control = test_py.test_vision_control:main",
            "test_nav2_goals = test_py.test_nav2_goals:main",
            "test_mapper_area2 = test_py.test_mapper_area2:main",
            "test_mapper_to_nav2_e2e = test_py.test_mapper_to_nav2_e2e:main",
            "test_mapper = test_py.test_mapper:main",
        ],
    },
)
