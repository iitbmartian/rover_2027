from glob import glob

from setuptools import find_packages, setup

package_name = "rover_joints"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "contract.yaml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "arm_joints = rover_joints.arm.arm_joints_node:main",
            "wheel_joints = rover_joints.wheels.wheel_joints_node:main",
            "calibrate_sensors = rover_joints.window.sensors.main:main",
            "calibrate_filter = rover_joints.window.filter.main:main",
        ]
    },
)
