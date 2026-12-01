from setuptools import find_packages, setup

package_name = "rover_teleop"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "contract.yaml"]),
        ("share/" + package_name + "/config", ["config/teleop.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "teleop_rover = rover_teleop.terminal:main",
            "teleop_rover_gui = rover_teleop.window:main",
            "teleop_joy = rover_teleop.joystick:main",
        ]
    },
)
