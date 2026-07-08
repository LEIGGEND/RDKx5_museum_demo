import os
from glob import glob

from setuptools import setup

package_name = 'robot_touch_panel'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'assets'), glob('assets/*')),
        (os.path.join('share', package_name, 'desktop'), glob('desktop/*.desktop')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*.sh')),
        (os.path.join('share', package_name, 'test'), glob('test/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@example.com',
    description='Touchscreen control panel for the museum guide robot.',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'touch_panel = robot_touch_panel.main:main',
        ],
    },
)
