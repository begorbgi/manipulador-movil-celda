from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    camera = Node(
        package='hw03_camera',
        executable='camera_node',
        name='hw03_camera_node',
        output='screen',
    )

    republisher = Node(
        package='image_transport',
        executable='republish',
        name='image_republisher',
        output='screen',
        parameters=[
            {'in_transport': 'raw'},
            {'out_transport': 'compressed'},
            {
                'qos_overrides./camera/image_raw.subscription.reliability':
                'best_effort'
            },
        ],
        remappings=[
            ('in', '/camera/image_raw'),
            (
                'out/compressed',
                '/camera/image_transport/compressed'
            ),
        ],
    )

    return LaunchDescription([
        camera,
        republisher,
    ])
