from setuptools import find_packages, setup

package_name = 'tlaloc_mqtt_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ciberfisicos1',
    maintainer_email='ciberfisicos1@todo.todo',
    description='Puentes ROS 2 y MQTT del AMR Tlaloc',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'imu_bridge = tlaloc_mqtt_bridge.imu_bridge:main',
            'cmd_vel_bridge = tlaloc_mqtt_bridge.cmd_vel_bridge:main',
            'status_bridge = tlaloc_mqtt_bridge.status_bridge:main',
            'encoder_bridge = tlaloc_mqtt_bridge.encoder_bridge:main',
            'wheel_monitor = tlaloc_mqtt_bridge.wheel_monitor:main',
            'battery_monitor = tlaloc_mqtt_bridge.battery_monitor:main',
        ],
    },
)
