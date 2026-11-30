from glob import glob
from setuptools import setup

package_name = "rb2027_nav"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="robocon nav",
    maintainer_email="dev@example.com",
    description="BR navigation nodes",
    license="MIT",
    entry_points={
        "console_scripts": [
            "map_anchor = rb2027_nav.map_anchor:main",
            "level_manager = rb2027_nav.level_manager:main",
            "geofence = rb2027_nav.geofence:main",
            "ramp_climb = rb2027_nav.ramp_climb:main",
            "docking = rb2027_nav.docking:main",
            "pause_manager = rb2027_nav.pause_manager:main",
            "mission_manager = rb2027_nav.mission_manager:main",
        ],
    },
)
