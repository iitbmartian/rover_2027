from setuptools import find_packages, setup

package_name = "rover_drive_calibration"
share = "share/" + package_name

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (share, ["package.xml", "contract.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "calibrate_wheel = rover_drive_calibration.session.calibrate_wheel:main",
        ]
    },
)
