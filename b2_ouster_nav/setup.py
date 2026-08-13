from glob import glob
from setuptools import find_packages, setup

package_name = "b2_ouster_nav"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        ("share/" + package_name + "/scripts", glob("scripts/*.sh")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Unitree B2 Operator",
    maintainer_email="unitree@example.com",
    description="Ouster SDK localization and Nav2 MPPI navigation for Unitree B2.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "cmd_vel_to_b2_sport = b2_ouster_nav.cmd_vel_to_b2_sport:main",
            "ouster_sdk_localization_tf = b2_ouster_nav.ouster_sdk_localization_tf:main",
            "ouster_self_filter = b2_ouster_nav.ouster_self_filter:main",
            "ply_map_publisher = b2_ouster_nav.ply_map_publisher:main",
            "ply_to_nav2_map = b2_ouster_nav.ply_to_nav2_map:main",
            "sportmodestate_to_odom = b2_ouster_nav.sportmodestate_to_odom:main",
        ],
    },
)
