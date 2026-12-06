
import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'hw03_visualization'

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
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='Adriana Lizeth Gonzalez Jimenez',
    maintainer_email='a01645145@tec.mx',

    description=(
        'HW03 - Visualizacion de detecciones de personas '
        'con ROS 2 Jazzy, vision_msgs y OpenCV'
    ),

    license='Apache-2.0',

    extras_require={
        'test': ['pytest'],
    },

    entry_points={
        'console_scripts': [
            'visualization_node = hw03_visualization.visualization_node:main',
        ],
    },
)
