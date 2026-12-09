from setuptools import find_packages, setup

package_name = "rover_motor_model"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/joint_plants.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
)
