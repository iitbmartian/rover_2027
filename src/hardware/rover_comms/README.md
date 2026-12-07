# rover_comms

Radio link between the rover and the base station. Every computer is in one flat subnet; DDS (Cyclone) stays inside
each site because each site has its own domain id (rover 42, base 43) and each computer lists only its own site's
computers as unicast peers, with multicast off. One [zenoh-bridge-ros2dds](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds)
per site, on that site's *gateway* computer, carries only the listed topics across the radio, on two TCP lanes:
control (priorities 1 to 3, DSCP EF) and telemetry (4 to 7, AF21), so a lost telemetry segment never holds back a command.

Cameras do not go through here (out of band, a separate package, not written yet).

## What is in the package

| Part | Does |
|---|---|
| `config/site.yaml` | which computers exist, their addresses, which is each site's gateway, which link nodes run where |
| `config/site_bench.yaml` | two computers on one ordinary router, one as rover and one as base (bench test) |
| `config/link.yaml` | what crosses the link: topics, direction, priority, rate cap, services, lanes, lease, TLS |
| `site_config` | loads and checks `site.yaml`: one gateway per site, addresses unique and in the subnet, domain port ranges apart, nodes on the right site |
| `render_bridge` | the rover and base bridge files from `link.yaml` and `site.yaml`, so the two allow lists cannot differ |
| `render_cyclone` | `cyclonedds.xml` and `ros.env` for one computer: its interface, its site's domain and peers |
| `link_heartbeat` (operator PC) | `comms/heartbeat` at 20 Hz |
| `link_watchdog` (rover) | while no heartbeat for `timeout` (0.5 s, also before the first one), requests an e-stop on `mobility/estop_request` every 50 ms. It never releases: a person does |
| `bridge_supervisor` (rover gateway) | heartbeat silent for 10 s but the base router still answers a ping: runs `restart_command` (zenoh-plugin-ros2dds issue 764). At most once per 60 s |
| `link_probe` (rover), `link_echo` (base gateway) | probes at 5 Hz, returned by the base; `comms/link_stats` gives round trip, loss and a level (OK, DEGRADED, POOR, LOST) for the camera bitrate. Never used for the e-stop |
| `systemd/rover-bridge.service`, `scripts/bridge_guard.sh` | runs the bridge on a gateway; refuses to start a second bridge on a domain that has one |
| `scripts/install_comms.sh`, `make_certs.sh` | install on one computer, certificates for mutual TLS |

Node parameters are in `config/comms.yaml`. `docs/TESTING.md` is the test plan, phase by phase; `docs/LINK_TUNING.md`
the router shaping and host tuning.

## Set up

```bash
# every computer: ROS 2 jazzy and Cyclone. The two gateways also need the bridge (1.10.2, same on both)
sudo apt install ros-jazzy-rmw-cyclonedds-cpp
curl -L https://download.eclipse.org/zenoh/debian-repo/zenoh-public-key \
  | sudo gpg --dearmor --yes --output /etc/apt/keyrings/zenoh-public-key.gpg
sudo tee /etc/apt/sources.list.d/zenoh.list >/dev/null <<'EOF'
deb [signed-by=/etc/apt/keyrings/zenoh-public-key.gpg] https://download.eclipse.org/zenoh/debian-repo/ /
EOF
sudo apt update && sudo apt install zenoh-bridge-ros2dds
sudo apt-mark hold zenoh-bridge-ros2dds   # not the snap: the service expects the apt binary

# in a bash shell (zsh users: source setup.zsh instead)
source /opt/ros/jazzy/setup.bash && source install/setup.bash

# edit config/site.yaml (or a copy), then on EVERY computer, with its own name from that file
sudo -E sh $(ros2 pkg prefix rover_comms)/share/rover_comms/scripts/install_comms.sh rpi [SITE_YAML] [LINK_YAML]
```

The installer writes `/etc/rover/ros.env`, `cyclonedds.xml` and `site.yaml` for that computer and sets the kernel
buffers. On the site's gateway it also writes `/etc/rover/bridge.json5` and starts `rover-bridge`; on any other computer
it removes a `rover-bridge` left from an earlier role. Then, in `~/.bashrc` of every computer, **before** the
workspace's `setup.bash`, add `source /etc/rover/ros.env` (it sets the domain, the Cyclone file and `ROVER_HOST`), and:

```bash
ros2 launch rover_comms comms.launch.py   # starts the nodes site.yaml lists for this computer (host:= to override)
```

After a change to a site's hosts, run the installer again on every computer of that site, so their peer lists match.
The other site is not touched.

With `tls: true` make the keys once on a trusted laptop with `make_certs.sh <site.yaml> <dir>` (the rover certificate
names every rover computer, so the gateway can move) and copy only each machine's own `.key` and `.pem` and `ca.pem`
to `/etc/rover`. Keep `ca.key` off the rover. Without TLS keep the network to yourself: anything plugged into either
router is on it, and ports 7447 and 7448 have no authentication.

The supervisor runs `systemctl restart rover-bridge`, which needs permission: give the rover user a sudoers line for
that one command and set `restart_command: ["sudo", "systemctl", "restart", "rover-bridge"]`.

## Things to know

- `ROS_DOMAIN_ID` in the environment wins over `domain` in the bridge file (bridge 1.10.2). Both come from
  `site.yaml`; a shell that has not sourced `/etc/rover/ros.env` is in the wrong domain and sees nothing.
- The bridge forwards a topic only while the other side has a subscriber. Anything that must not be lost needs its own
  acknowledgement (outbox, deferred to `porting/LATER.md`).
- `reliable_routes_blocking` is false: a congested reliable topic drops instead of stalling the direction.
- `max_hz` keeps the newest sample once per period. Never set it on commands.
- Priorities are set on the side that publishes. Services have none. Patterns are anchored (`^name$`), otherwise
  `/mobility/estop` also matches `/mobility/estop_request`.
- An idle bridge (no topic matched on both sides) is not in the ROS graph, so `bridge_guard.sh` only sees a bridge
  that forwards something. After a hard crash the old bridge stays listed until its DDS lease runs out, so the
  restart waits for that.
- Only one computer per site may run the bridge. Only the operator PC runs `link_heartbeat` and teleop.
- A hardware stop is still needed: nothing here replaces it.
