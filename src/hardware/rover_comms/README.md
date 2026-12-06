# rover_comms

Radio link between the rover and the base station: Cyclone DDS on each machine, kept on that machine, and one
[zenoh-bridge-ros2dds](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds) per machine that carries only the listed
topics over TCP (or mutual TLS). Same for every target; only the real rover and the base station run the bridge.

Multi-camera capture and tiling are not part of this yet.

## What is in the package

| Part | Does |
|---|---|
| `config/link.yaml` | the one list of what crosses the link: topic, direction, priority, rate cap, services, address, TLS on or off |
| `render_bridge` | makes the rover and base bridge files from `link.yaml`, so the two allow lists cannot differ |
| `link_heartbeat` (base) | publishes `comms/heartbeat` at 10 Hz |
| `link_watchdog` (rover) | while no heartbeat for `timeout` (0.5 s, also before the first one), requests an e-stop on `mobility/estop_request` every 50 ms. It never releases: a person does |
| `bridge_supervisor` (rover) | heartbeat silent for 10 s but the base still answers a ping: runs `restart_command` (zenoh-plugin-ros2dds issue 764). At most once per 60 s |
| `config/ros.env`, `cyclonedds.xml`, `60-ros.conf` | ROS environment, Cyclone and kernel buffer settings of the guide |
| `systemd/rover-bridge.service` | runs the bridge, restarts it after a crash |
| `scripts/make_certs.sh`, `install_comms.sh` | certificates, and install of everything above on a machine |

All numbers are in `config/link.yaml` and `config/comms.yaml`.

## Set up

```bash
# both machines: ROS 2 jazzy, Cyclone, and the bridge (version 1.10.2 at the time of writing, same on both)
sudo apt install ros-jazzy-rmw-cyclonedds-cpp
curl -L https://download.eclipse.org/zenoh/debian-repo/zenoh-public-key \
  | sudo gpg --dearmor --yes --output /etc/apt/keyrings/zenoh-public-key.gpg
sudo tee /etc/apt/sources.list.d/zenoh.list >/dev/null <<'EOF'
deb [signed-by=/etc/apt/keyrings/zenoh-public-key.gpg] https://download.eclipse.org/zenoh/debian-repo/ /
EOF
sudo apt update && sudo apt install zenoh-bridge-ros2dds
sudo apt-mark hold zenoh-bridge-ros2dds   # not the snap: the service expects the apt binary

# in a bash shell (the ROS setup.bash does not work in zsh; zsh users: source setup.zsh instead)
source /opt/ros/jazzy/setup.bash && source install/setup.bash

# edit rover_ip, tls and the topics in config/link.yaml, then on each machine
sudo -E sh $(ros2 pkg prefix rover_comms)/share/rover_comms/scripts/install_comms.sh rover   # or base
ros2 launch rover_comms comms.launch.py side:=rover   # or side:=base
```

With `tls: true` make the keys once on a trusted laptop with `make_certs.sh <rover_ip> <dir>` and copy only each machine's own
`.key` and `.pem` and `ca.pem` to `/etc/rover`. Keep `ca.key` off the rover. Without TLS use an isolated radio network:
port 7447 has no authentication.

The supervisor runs `systemctl restart rover-bridge`, which needs permission: give the rover user a sudoers line for
that one command and set `restart_command: ["sudo", "systemctl", "restart", "rover-bridge"]`.

## Things to know

- The bridge forwards a topic only while the other side has a subscriber. Anything that must not be lost needs its own
  acknowledgement (outbox, deferred to `porting/LATER.md`).
- `reliable_routes_blocking` is false: a congested reliable topic drops instead of stalling the direction.
- `max_hz` keeps the newest sample once per period. Never set it on commands.
- Priorities are set on the side that publishes. Services have none.
- Patterns are anchored (`^name$`), otherwise `/mobility/estop` also matches `/mobility/estop_request`.
- A hardware stop is still needed: nothing here replaces it.
- Do not run both a bridge and plain DDS between the machines: traffic doubles or loops.

## Check it on two machines

```bash
ros2 topic list; ros2 topic hz /mobility/wheel_odom            # on the base: rover topics appear, about the capped rate
sudo tc qdisc add dev wlan0 root netem delay 100ms 20ms loss 5% rate 2mbit   # a poor link, on both machines
sudo tc qdisc del dev wlan0 root
```

Then: cut the link for 60 s (the rover stops, the bridge forwards again by itself), 20 cuts of 5 to 30 s, kill each
process, stop the heartbeat, stop both bridges (neither side lists the other's topics), connect without a certificate
(refused). See the plan in `porting/comms/zenoh_bridge_plan.md`.
