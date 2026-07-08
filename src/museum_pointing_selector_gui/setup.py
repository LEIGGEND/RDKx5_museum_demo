import os
from glob import glob
from pathlib import Path

from setuptools import find_packages, setup

package_name = 'museum_pointing_selector_gui'

_HERE = Path(__file__).resolve().parent
_PACKAGES = find_packages(
    where=str(_HERE),
    include=[
        package_name,
        f'{package_name}.data_adapters',
        f'{package_name}.staged_state',
    ],
)

setup(
    name=package_name,
    version='0.1.0',
    packages=_PACKAGES,
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'tests'), glob('tests/*.py')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@example.com',
    description=(
        'Standalone Tkinter annotator GUI for the museum pointing selector: '
        'displays the semantic map, lets an operator place exhibit annotations, '
        'and persists them for downstream consumers.'
    ),
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'museum_annotator_gui = museum_pointing_selector_gui.app:main',
        ],
    },
)
