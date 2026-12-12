from glob import glob

from setuptools import find_packages, setup

package_name = "rover_comms"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "contract.yaml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*")),
        ("share/" + package_name + "/systemd", glob("systemd/*")),
        (
            "share/" + package_name + "/scripts",
            # the installer runs these by path under sudo, without the workspace on PYTHONPATH
            [
                *glob("scripts/*.sh"),
                "rover_comms/bridge/render_bridge.py",
                "rover_comms/computers/render_cyclone.py",
                "rover_comms/computers/site_config.py",
            ],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "link_heartbeat = rover_comms.heartbeat.link_heartbeat_node:main",
            "link_watchdog = rover_comms.heartbeat.link_watchdog_node:main",
            "bridge_supervisor = rover_comms.bridge.bridge_supervisor_node:main",
            "link_probe = rover_comms.probe.link_probe_node:main",
            "link_echo = rover_comms.probe.link_echo_node:main",
            "render_bridge = rover_comms.bridge.render_bridge:main",
            "render_cyclone = rover_comms.computers.render_cyclone:main",
        ]
    },
)
