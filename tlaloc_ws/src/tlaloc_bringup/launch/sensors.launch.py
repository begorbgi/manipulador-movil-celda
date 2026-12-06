from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        # MQTT -> encoders ROS 2
        Node(
            package="tlaloc_mqtt_bridge",
            executable="encoder_bridge",
            name="encoder_bridge",
            output="screen"
        ),

        # Cuentas -> posiciones de ruedas
        Node(
            package="tlaloc_mqtt_bridge",
            executable="wheel_monitor",
            name="wheel_monitor",
            output="screen"
        ),

        # MQTT -> IMU ROS 2
        Node(
            package="tlaloc_mqtt_bridge",
            executable="imu_bridge",
            name="imu_bridge",
            output="screen"
        ),

        # MQTT tlaloc/status -> /tlaloc/status (solo lectura;
        # permite ver online y motors_enabled desde ROS)
        Node(
            package="tlaloc_mqtt_bridge",
            executable="status_bridge",
            name="status_bridge",
            output="screen"
        ),

        # /tlaloc/status (batt_mV) -> /tlaloc/battery y /tlaloc/battery_level
        Node(
            package="tlaloc_mqtt_bridge",
            executable="battery_monitor",
            name="battery_monitor",
            output="screen"
        ),

    ])
