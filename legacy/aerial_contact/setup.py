# Copyright 2026 Ibraheem Saleem
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path

from setuptools import find_packages, setup

package_name = 'aerial_contact'

data_files = [
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml', 'README.md', 'LICENSE']),
]
for directory in ('config', 'launch', 'models', 'sim', 'docs'):
    for folder in sorted(Path(directory).rglob('*')):
        if folder.is_file() and '__pycache__' not in folder.parts:
            data_files.append(('share/' + package_name + '/' + str(folder.parent), [str(folder)]))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ibraheem',
    maintainer_email='ibraheemsal@outlook.com',
    description='Explainable Gazebo bench for rotor inflow and compliant aerial-contact targets',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'simulate = aerial_contact.cli:main',
        ],
    },
)
