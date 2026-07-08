import os
from glob import glob

from setuptools import setup

package_name = 'museum_pointing_selector'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        (os.path.join('share', package_name, 'test'),
            glob('test/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@example.com',
    description=(
        'Stereo-based museum pointing selector scaffold: resolves a '
        'visitor\'s arm-pointed exhibit from near-field stereo input '
        'and forwards stable hits to the existing /sign contract.'
    ),
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'museum_pointing_selector = '
            'museum_pointing_selector.museum_pointing_selector_node:main',
            'pointing_debug_image = '
            'museum_pointing_selector.pointing_debug_image_node:main',
            'pointing_status_file_bridge = '
            'museum_pointing_selector.pointing_status_file_bridge_node:main',
            'web_smart_throttle = '
            'museum_pointing_selector.web_smart_throttle_node:main',
        ],
    },
)
