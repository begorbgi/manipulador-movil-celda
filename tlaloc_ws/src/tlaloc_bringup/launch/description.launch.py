"""Publica la descripcion del robot (URDF) y sus TF.

robot_state_publisher:
  - TF fijos: base_link -> chassis_link, imu_link, laser
  - TF de ruedas a partir de /tlaloc/joint_states (wheel_monitor)

No publica odom -> base_link (eso lo hace solo el EKF).
Se puede lanzar junto con localization.launch.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    urdf_path = os.path.join(
        get_package_share_directory("tlaloc_bringup"),
        "urdf",
        "tlaloc.urdf"
    )

    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description = f.read()

    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            remappings=[("joint_states", "/tlaloc/joint_states")],
            output="screen"
        ),
    ])
