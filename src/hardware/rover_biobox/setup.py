from glob import glob

from setuptools import find_packages, setup

package_name = "rover_biobox"
NODES = {
    "biobox_driver": "biobox_driver.biobox_driver_node",
    "box_supervisor": "box_supervisor.box_supervisor_node",
    "assay_supervisor": "assay_supervisor.supervisor_node",
    "assay_model": "assay.assay_model_node",
    "panorama_supervisor": "panorama_supervisor.supervisor_node",
    "panorama_stitcher": "panorama.panorama_stitcher_node",
}

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["tools", "tools.*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "contract.yaml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        *[
            (f"share/{package_name}/config/{feature}", glob(f"config/{feature}/*.yaml"))
            for feature in ("boxes", "assay", "panorama")
        ],
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [f"{n} = {package_name}.{m}:main" for n, m in NODES.items()],
    },
)
