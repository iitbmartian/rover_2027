# Setup

Ubuntu 24.04 and ROS 2 Jazzy. The Jetson runs Jazzy natively, the Intel NUC and laptops use the same
install, and the Docker image in `docker/` is available for all of them.

## One-time

```bash
sudo apt install git-lfs python3-vcstool python3-colcon-common-extensions python3-rosdep
git lfs install
pip install pre-commit && pre-commit install
```

A machine without `git-lfs` gets pointer files instead of meshes, and the robot model will not load.
`python3 tools/check_lfs_pointers.py` reports that case.

## Build

```bash
mkdir -p src/third_party
for f in deps/*.repos; do vcs import src/third_party < "$f"; done
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Machine profiles

`src/bringup` holds one profile per machine: `jetson`, `nuc`, `laptop` and `sim`. A profile lists
which packages run on that machine.
