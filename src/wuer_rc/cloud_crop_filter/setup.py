import os
from setuptools import setup

PACKAGE = "cloud_crop_filter"

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=[PACKAGE],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "cloud_crop_filter = cloud_crop_filter.node:main",
        ],
    },
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/cloud_crop_filter"]),
        ("share/" + PACKAGE, ["package.xml"]),
        (os.path.join("share", PACKAGE, "launch"),
         [os.path.join("launch", f) for f in sorted(os.listdir("launch"))
          if f.endswith(".py")]),
    ],
)
