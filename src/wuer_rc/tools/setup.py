from setuptools import setup

PACKAGE = "tools"

setup(
    data_files=[('share/ament_index/resource_index/packages', ['resource/tools']), ('share/tools', ['package.xml']), ('share/tools/launch', __import__('glob').glob('launch/*.py'))],
    name=PACKAGE,
    version="0.0.0",
    packages=[PACKAGE],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "calibrate_tf = tools.calibrate_tf:main",
            "calibrate_square = tools.calibrate_square:main",
            "calibrate_tf_from_pairs = tools.calibrate_tf_from_pairs:main",
            "quick_calibrate = tools.quick_calibrate:main",
            "cam_2k_driver = tools.cam_2k_driver:main",
            "monitor_vis_control = tools.monitor_vis_control:main",
            "yolo_detect_video3 = tools.yolo_detect_video3:main",
        ],
    },
)
