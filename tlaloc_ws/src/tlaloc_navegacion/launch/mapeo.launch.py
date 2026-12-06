"""Hacer el mapa: base del robot + slam_toolbox (online async).

Uso:
  ros2 launch tlaloc_navegacion mapeo.launch.py
  (en otra terminal)  ros2 run tlaloc_navegacion teleop_tlaloc

Guardar al terminar:
  ros2 run nav2_map_server map_saver_cli -f ~/mapas/celda_v1
  ros2 run tlaloc_navegacion pgm2png ~/mapas/celda_v1.pgm

Arrancar en la ZONA DE INICIO: ese punto queda como (0, 0) del mapa.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    nav = get_package_share_directory('tlaloc_navegacion')
    slam = get_package_share_directory('slam_toolbox')

    return LaunchDescription([
        DeclareLaunchArgument('puerto_lidar', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('slam_params',
                              default_value=os.path.join(nav, 'config', 'slam_tlaloc.yaml')),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'robot.launch.py')),
            launch_arguments={'puerto_lidar': LaunchConfiguration('puerto_lidar')}.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam, 'launch', 'online_async_launch.py')),
            launch_arguments={
                'slam_params_file': LaunchConfiguration('slam_params'),
                'use_sim_time': 'false',
            }.items()),
    ])
