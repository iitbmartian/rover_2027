from glob import glob

from setuptools import find_packages, setup

package_name = "rover_fakes"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "contract.yaml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "mock_adapter = rover_fakes.mock.mock_adapter_node:main",
            "fake_arm = rover_fakes.arm.fake_arm_node:main",
            "fake_wheels = rover_fakes.wheels.fake_wheels_node:main",
            "fake_power_box = rover_fakes.power_box.fake_power_box_node:main",
        ]
    },
)
