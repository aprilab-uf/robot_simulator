from setuptools import find_packages, setup
from glob import glob

package_name = "robot_simulator"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="aditya",
    maintainer_email="apenumarti@ufl.edu",
    description="Simple Robot Simulator for testing code before deploying on hardware. The nodes only publish ground truth data, and do not run a Gazebo Sim.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": ["turtlebot_sim = robot_simulator.turtlebot_sim:main"],
    },
)
