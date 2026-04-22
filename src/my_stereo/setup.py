import os
from glob import glob
from pathlib import Path

from setuptools import setup

package_name = 'my_stereo'
config_root = Path(package_name) / 'config'


def package_config_files():
    data_files = []
    for root, _, files in os.walk(config_root):
        yaml_files = [os.path.join(root, name) for name in files if name.endswith('.yaml')]
        if not yaml_files:
            continue

        relative_root = Path(root).relative_to(package_name)
        install_dir = os.path.join('share', package_name, str(relative_root))
        data_files.append((install_dir, yaml_files))

    return data_files

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],

    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py'))),
    ] + package_config_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jeongeon',
    maintainer_email='user@todo.todo',
    description='Stereo camera splitter and validator for ROS 2',
    license='Apache-2.0',
    tests_require=['pytest'],

    entry_points={
        'console_scripts': [
            'image_splitter_node = my_stereo.image_splitter_node:main',
            'check_calibration = my_stereo.check_calibration:main',
            'snapshot_validator = my_stereo.snapshot_validator:main',
        ],
    },
)
