from glob import glob

from setuptools import find_packages, setup

package_name = "rover_teleop"
share = "share/" + package_name

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (share, ["package.xml", "contract.yaml"]),
        (share + "/config", glob("config/*.yaml")),
        (share + "/launch", glob("launch/*.py")),
        (share + "/config/devices", glob("config/devices/*.yaml")),
        (share + "/config/contexts", glob("config/contexts/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "brake = rover_teleop.brake.brake_node:main",
            "teleop_joy = rover_teleop.mapping.joy_mapper_node:main",
            "teleop_rover = rover_teleop.keyboard.terminal_teleop:main",
            "teleop_rover_gui = rover_teleop.keyboard.window_teleop:main",
        ]
    },
)
