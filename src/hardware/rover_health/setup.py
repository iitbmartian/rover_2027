from glob import glob

from setuptools import find_packages, setup

package_name = "rover_health"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "contract.yaml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "power_box_bridge = rover_health.power_box.power_box_bridge_node:main",
            "computer_monitor = rover_health.computer.computer_monitor_node:main",
            "power_health = rover_health.managers.power_health_node:main",
            "computer_health = rover_health.managers.computer_health_node:main",
            "health_summary = rover_health.managers.health_summary_node:main",
        ]
    },
)
