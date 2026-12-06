from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    localization_launch = PathJoinSubstitution([
        FindPackageShare("tlaloc_bringup"),
        "launch",
        "localization.launch.py"
    ])

    return LaunchDescription([

        # Sensores, odometria, EKF y supervisor
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(localization_launch)
        ),

        # Filtro de seguridad
        Node(
            package="tlaloc_odometry",
            executable="motion_safety_gate",
            name="motion_safety_gate",
            parameters=[{
                "localization_timeout_s": 1.0,
                "cmd_timeout_s": 0.50
            }],
            output="screen"
        ),

        # Puente MQTT: recibe exclusivamente comandos filtrados
        Node(
            package="tlaloc_mqtt_bridge",
            executable="cmd_vel_bridge",
            name="cmd_vel_bridge",
            remappings=[
                ("/cmd_vel", "/tlaloc/cmd_vel_safe")
            ],
            output="screen"
        ),

    ])
