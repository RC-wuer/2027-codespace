from setuptools import setup

setup(
    data_files=[('share/ament_index/resource_index/packages', ['resource/weapon_locater']), ('share/weapon_locater', ['package.xml']), ('share/weapon_locater/launch', __import__('glob').glob('launch/*.py'))],
    name='weapon_locater',
    version='0.1.0',
    packages=['weapon_locater'],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'weapon_locater_node = weapon_locater.weapon_locater_node:main',
            'weapon_servo_node = weapon_locater.weapon_servo_node:main',
        ],
    },
)
