"""Navegar con el mapa: base del robot + map_server + AMCL + Nav2 (MPPI Omni).

Uso:
  ros2 launch tlaloc_navegacion navegacion.launch.py mapa:=$HOME/mapas/celda_v1.yaml
  ros2 launch tlaloc_navegacion navegacion.launch.py mapa:=... optix:=true   (tambien la rutina/Optix)

Cadena de velocidad (el gate de seguridad sigue siendo el unico camino a los motores):
  controller_server / behavior_server -> /nav2/cmd_vel_raw
  velocity_smoother  /nav2/cmd_vel_raw -> /cmd_vel_nav -> motion_safety_gate -> Tlaloc

IMPORTANTE: el gate arranca BLOQUEADO. Antes de mandar una meta hay que armarlo
(teleop con 'r', el comando ARMAR/INICIAR de Optix, o el servicio /tlaloc/arm_motion
seguido de un comando cero).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    nav = get_package_share_directory('tlaloc_navegacion')
    params = LaunchConfiguration('params')
    raw = ('cmd_vel', '/nav2/cmd_vel_raw')

    return LaunchDescription([
        DeclareLaunchArgument('puerto_lidar', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument(
            'mapa',
            default_value=PathJoinSubstitution([EnvironmentVariable('HOME'), 'mapas', 'celda_v1.yaml']),
            description='Archivo .yaml del mapa guardado con map_saver_cli'),
        DeclareLaunchArgument('params', default_value=os.path.join(nav, 'config', 'nav2_tlaloc.yaml')),
        DeclareLaunchArgument('optix', default_value='false',
                              description='true = arranca tambien optix_bridge con navegacion real'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'robot.launch.py')),
            launch_arguments={'puerto_lidar': LaunchConfiguration('puerto_lidar')}.items()),

        # ---------------- Localizacion en el mapa ----------------
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[params, {'yaml_filename': LaunchConfiguration('mapa')}],
             output='screen'),
        Node(package='nav2_amcl', executable='amcl', name='amcl',
             parameters=[params], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', parameters=[params], output='screen'),

        # ---------------- Navegacion ----------------
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             parameters=[params], output='screen'),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             parameters=[params], remappings=[raw], output='screen'),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             parameters=[params], remappings=[raw], output='screen'),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', parameters=[params],
             remappings=[('cmd_vel', '/nav2/cmd_vel_raw'), ('cmd_vel_smoothed', '/cmd_vel_nav')],
             output='screen'),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             parameters=[params], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', parameters=[params], output='screen'),

        # ---------------- Rutina real (30-nov): servicios /rutina/... ----------------
        # Siempre corre (no hace nada hasta que se llama un servicio).
        Node(package='tlaloc_navegacion', executable='rutina', name='rutina',
             output='screen'),

        # ---------------- Puente con Optix (opcional) ----------------
        Node(package='tlaloc_navegacion', executable='optix_bridge', name='optix_bridge',
             parameters=[{'navegacion_real': True}],
             condition=IfCondition(LaunchConfiguration('optix')),
             output='screen'),
    ])
