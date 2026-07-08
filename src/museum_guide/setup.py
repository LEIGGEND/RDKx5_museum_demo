import os
from glob import glob

from setuptools import setup

package_name = 'museum_guide'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'exhibits'), glob('exhibits/*.md')),
        (os.path.join('share', package_name, 'audio', 'prerecorded'), glob('audio/prerecorded/*.wav')),
    ],
    install_requires=['setuptools', 'openai', 'pypinyin'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@example.com',
    description='Museum guide manager for exhibit explanation and ASR-based Q&A.',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'museum_guide = museum_guide.museum_guide_node:main',
            'museum_guide_stream_benchmark = museum_guide.stream_benchmark_node:main',
        ],
    },
)
