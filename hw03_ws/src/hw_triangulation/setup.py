# Copyright 2026 Equipo 3
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'hw_triangulation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml', 'README.md']
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')
        ),
        (
            os.path.join('share', package_name, 'scripts'),
            glob('scripts/*.sh')
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='Adriana Lizeth Gonzalez Jimenez',
    maintainer_email='a01645145@tec.mx',

    description=(
        'Triangulacion de un objeto con dos tomas de una camara '
        'desplazada una base conocida (ROS 2 Jazzy)'
    ),

    license='Apache-2.0',

    extras_require={
        'test': ['pytest'],
    },

    entry_points={
        'console_scripts': [
            'triangulation_node = hw_triangulation.triangulation_node:main',
            'calibrate_camera = hw_triangulation.calibration:main',
            'capture_calibration = hw_triangulation.capture_calibration:main',
            'live_view = hw_triangulation.live_view:main',
            'measure_baseline = hw_triangulation.baseline:main',
            'replay_triangulation = hw_triangulation.replay:main',
        ],
    },
)
