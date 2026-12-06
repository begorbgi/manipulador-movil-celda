"""Base del AMR Tlaloc: todo lo necesario para moverlo y ver con el LiDAR.

Arranca:
  - tlaloc_bringup/motion.launch.py: puentes MQTT con la Tlaloc, odometria, EKF,
    supervisor de localizacion, gate de seguridad y puente de velocidad.
  - robot_state_publisher con el URDF de tlaloc_bringup (base, LiDAR, ruedas y brazo).
    Escucha /joint_states, que arma union_joint_states con /tlaloc/joint_states (ruedas)
    y /cobot/joint_states (brazo, solo despues del homing). /tlaloc/joint_states no se toca.
  - rplidar_composition: publica /scan_crudo en el frame "laser".
  - filtro_cuerpo: borra de /scan_crudo los puntos que caen sobre el robot (brazo, cables)
    y publica /scan, que es el que usan SLAM, AMCL y Nav2.

Argumentos:
  puerto_lidar (default /dev/ttyUSB0)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('tlaloc_bringup')
    with open(os.path.join(bringup, 'urdf', 'tlaloc.urdf'), 'r', encoding='utf-8') as f:
        robot_description = f.read()

    return LaunchDescription([
        DeclareLaunchArgument('puerto_lidar', default_value='/dev/ttyUSB0',
                              description='Puerto serie del RPLidar A1'),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(bringup, 'launch', 'motion.launch.py'))),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            remappings=[('joint_states', '/joint_states')],
            output='screen',
        ),
        Node(
            package='tlaloc_navegacion',
            executable='ajuste_mesa',
            name='ajuste_mesa',
            output='screen',
        ),
        Node(
            package='tlaloc_navegacion',
            executable='union_joint_states',
            name='union_joint_states',
            output='screen',
        ),

        Node(
            package='rplidar_ros',
            executable='rplidar_composition',
            name='rplidar',
            parameters=[{
                'serial_port': LaunchConfiguration('puerto_lidar'),
                'serial_baudrate': 115200,
                'frame_id': 'laser',
                'angle_compensate': True,
            }],
            remappings=[('scan', '/scan_crudo')],
            output='screen',
        ),
        Node(
            package='tlaloc_navegacion',
            executable='filtro_cuerpo',
            name='filtro_cuerpo',
            parameters=[{
                # Rectangulo a borrar en base_link (+x frente, +y izquierda), en metros.
                'x_min': -0.345, 'x_max': 0.345,
                'y_min': -0.285, 'y_max': 0.285,
            }],
            output='screen',
        ),
    ])
