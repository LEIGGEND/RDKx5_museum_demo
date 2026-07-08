import os
from glob import glob

from setuptools import setup


package_name = 'museum_navigation_manager'


setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'test'), glob('test/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@example.com',
    description='Shared exhibit lookup and navigation orchestration scaffolding for the museum robot.',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'museum_navigation_manager = museum_navigation_manager.navigation_manager_node:main',
            'museum_debug_status = museum_navigation_manager.debug_status_node:main',
            'museum_semantic_map_markers = museum_navigation_manager.semantic_map_markers_node:main',
        ],
    },
)
