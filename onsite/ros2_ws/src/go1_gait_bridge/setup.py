from glob import glob

from setuptools import setup

package_name = "go1_gait_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="AO MAPED",
    maintainer_email="team@example.com",
    description="ROS 2 bridge for the go1_gait RL runtime",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["gait_bridge = go1_gait_bridge.bridge_node:main"]},
)
