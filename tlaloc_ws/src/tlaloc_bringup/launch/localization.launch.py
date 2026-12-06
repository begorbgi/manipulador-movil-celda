from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():

    # Archivo de configuracion del EKF
    ekf_config = PathJoinSubstitution([
        FindPackageShare("tlaloc_odometry"),
        "config",
        "ekf.yaml"
    ])

    # Launch de los sensores
    sensors_launch = PathJoinSubstitution([
        FindPackageShare("tlaloc_bringup"),
        "launch",
        "sensors.launch.py"
    ])

    return LaunchDescription([

        # Recibir encoders e IMU
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                sensors_launch
            )
        ),

        # Odometria mecanum
        Node(
            package="tlaloc_odometry",
            executable="mecanum_odometry",
            name="mecanum_odometry",
            output="screen"
        ),

        # TF provisional de la IMU
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="imu_static_tf",
            arguments=[
                "--x", "0.11",
                "--y", "0",
                "--z", "0.185",
                "--roll", "0",
                "--pitch", "0",
                "--yaw", "0",
                "--frame-id", "base_link",
                "--child-frame-id", "imu_link"
            ],
            output="screen"
        ),

        # Fusion EKF
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            parameters=[ekf_config],
            remappings=[
                ("odometry/filtered", "/odom")
            ],
            output="screen"
        ),

        # Supervisor de sensores
        Node(
            package="tlaloc_odometry",
            executable="localization_supervisor",
            name="localization_supervisor",
            parameters=[{"timeout_s": 0.75, "recovery_cycles": 10, "imu_grace_s": 1.5}],
            output="screen"
        ),

    ])
