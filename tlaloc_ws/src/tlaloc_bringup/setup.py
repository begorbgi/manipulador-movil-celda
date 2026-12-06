from setuptools import setup
from glob import glob
import os

package_name = "tlaloc_bringup"

setup(
    name=package_name,
    version="0.0.1",
    packages=[package_name],

    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name]
        ),
        (
            "share/" + package_name,
            ["package.xml"]
        ),
        (
            os.path.join("share", package_name, "launch"),
            glob("launch/*.launch.py")
        ),
        (
            os.path.join("share", package_name, "urdf"),
            glob("urdf/*.urdf")
        ),
        (
            os.path.join("share", package_name, "config"),
            glob("config/*.yaml")
        ),
    ],

    install_requires=["setuptools"],
    zip_safe=True,

    maintainer="ciberfisicos",
    maintainer_email="ciberfisicos@example.com",

    description="Archivos de arranque de Tlaloc",
    license="Apache-2.0",

    entry_points={
        "console_scripts": [],
    },
)
