import os
from glob import glob

from setuptools import setup

package_name = 'tlaloc_navegacion'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ciberfisicos1',
    maintainer_email='ciberfisicos1@todo.todo',
    description='Mapeo, navegacion Nav2 (MPPI Omni), teleop y puente Optix del AMR Tlaloc',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'teleop_tlaloc = tlaloc_navegacion.teleop_tlaloc:main',
            'optix_bridge = tlaloc_navegacion.optix_bridge:main',
            'lidar_frente = tlaloc_navegacion.lidar_frente:main',
            'pgm2png = tlaloc_navegacion.pgm2png:main',
            'brazo_nxp = tlaloc_navegacion.brazo_nxp:main',
            'union_joint_states = tlaloc_navegacion.union_joint_states:main',
            'filtro_cuerpo = tlaloc_navegacion.filtro_cuerpo:main',
            'ajuste_mesa = tlaloc_navegacion.ajuste_mesa:main',
            'rutina = tlaloc_navegacion.rutina:main',
        ],
    },
)
