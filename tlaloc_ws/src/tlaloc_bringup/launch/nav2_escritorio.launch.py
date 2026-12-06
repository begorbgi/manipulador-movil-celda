"""Nav2 de escritorio para Tlaloc (sin mapa y sin AMCL).

Arranca:
  - description.launch.py (robot_state_publisher: base_link -> laser, ...)
  - planner_server, controller_server, behavior_server,
    velocity_smoother y bt_navigator, activados por un lifecycle_manager.

NO arranca:
  - motion.launch.py (sensores, EKF, gate y puente cmd_vel): va aparte.
  - El LiDAR: va aparte, con el mismo comando de siempre.

Cadena de velocidad:
  controller_server / behavior_server -> /nav2/cmd_vel_raw
  velocity_smoother  /nav2/cmd_vel_raw -> /cmd_vel_nav
  motion_safety_gate /cmd_vel_nav      -> /tlaloc/cmd_vel_safe -> MQTT

Asi el gate recibe la salida FINAL de Nav2 (ya suavizada) y no hace
falta modificar motion_safety_gate.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("tlaloc_bringup")
    params = os.path.join(share, "config", "nav2_escritorio.yaml")
    description = os.path.join(share, "launch", "description.launch.py")

    raw = ("cmd_vel", "/nav2/cmd_vel_raw")

    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(description)),

        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            parameters=[params],
            output="screen",
        ),
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            parameters=[params],
            remappings=[raw],
            output="screen",
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            parameters=[params],
            remappings=[raw],
            output="screen",
        ),
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            parameters=[params],
            remappings=[
                ("cmd_vel", "/nav2/cmd_vel_raw"),
                ("cmd_vel_smoothed", "/cmd_vel_nav"),
            ],
            output="screen",
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            parameters=[params],
            output="screen",
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            parameters=[params],
            output="screen",
        ),
    ])
