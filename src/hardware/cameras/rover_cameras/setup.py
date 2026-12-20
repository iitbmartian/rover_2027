from glob import glob

from setuptools import find_packages, setup

package_name = "rover_cameras"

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
            "camera_driver = rover_cameras.capture.camera_driver_node:main",
            "camera_tiler = rover_cameras.tile.camera_tiler_node:main",
            "camera_servo = rover_cameras.servo.camera_servo_node:main",
            "camera_viewer = rover_cameras.view.camera_viewer_node:main",
        ]
    },
)
