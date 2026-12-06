from setuptools import find_packages, setup

package_name = "tlaloc_odometry"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ('share/' + package_name + '/config', ['config/ekf.yaml']),
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name]
        ),
        (
            "share/" + package_name,
            ["package.xml"]
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Tlaloc",
    maintainer_email="tlaloc@example.com",
    description="Odometria mecanum del AMR Tlaloc",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            'motion_safety_gate = tlaloc_odometry.motion_safety_gate:main',
            "mecanum_odometry = "
            "tlaloc_odometry.mecanum_odometry:main",
            "localization_supervisor = "
            "tlaloc_odometry.localization_supervisor:main",
        ],
    },
)