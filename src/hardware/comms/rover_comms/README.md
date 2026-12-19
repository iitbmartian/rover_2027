# rover_comms

Radio link between the rover and the base station. Every computer is in one flat subnet; DDS (Cyclone) stays inside
each site because each site has its own domain id (rover 42, base 43) and each computer lists only its own site's
computers as unicast peers, with multicast off. One [zenoh-bridge-ros2dds](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds)
per site, on that site's *gateway* computer, carries only the listed topics, services and actions across the radio,
on three TCP lanes, so a lost segment of one never holds back another:

| Lane | Priorities | Port | DSCP | Carries |
|---|---|---|---|---|
| control | 1 to 3 | 7447 | EF | heartbeat, drive and arm commands, modes, the brake |
| telemetry | 4 and 5 | 7448 | AF21 | diagnostics, odometry, wheel feedback, link quality |
| video | 6 and 7 | 7449 | AF11 | the one composited camera picture of `rover_cameras`, at most 10 per second |

```
 operator PC (domain 43)                                          rover (domain 42)
  teleop, dashboard            base gateway   radio   NUC (gateway)      cameras, drive, arm
  link_heartbeat, link_echo ── zenoh bridge ═════════ zenoh bridge ───── link_probe
```

A topic crosses only if `configs/comms/link.yaml` lists it: a new topic the base station needs is one line there.
`src/tests/unit/hardware/comms/rover_comms/test_link_names.py` fails when a listed name no longer exists.

## What is in the package

| Part | Does |
|---|---|
| `configs/comms/site.yaml` | which computers exist, their addresses, which is each site's gateway, which link nodes run where |
| `configs/comms/site_bench.yaml` | two computers on one ordinary router, one as rover and one as base (bench test) |
| `configs/comms/link.yaml` | what crosses the link: topics, direction, priority, rate cap, services, actions, lanes, lease, TLS |
| `computers/site_config.py` | loads and checks `site.yaml`: one gateway per site, addresses unique and in the subnet, domain port ranges apart, nodes on the right site |
| `bridge/render_bridge.py` | the rover and base bridge files from `link.yaml` and `site.yaml`, so the two allow lists cannot differ |
| `computers/render_cyclone.py` | `cyclonedds.xml` and `ros.env` for one computer: its interface, its site's domain and peers |
| `heartbeat/` `link_heartbeat` (operator PC) | `comms/heartbeat` at 20 Hz |
| `bridge/` `bridge_supervisor` (rover gateway) | no heartbeat and no probe echo for 10 s but the base gateway still answers a ping: runs `restart_command` (zenoh-plugin-ros2dds issue 764). At most once per 60 s |
| `probe/` `link_probe` (rover), `link_echo` (base gateway) | probes at 5 Hz, returned by the base; `comms/link_stats` gives round trip, loss and a level (OK, DEGRADED, POOR, LOST) |
| `systemd/rover-bridge.service`, `scripts/bridge_guard.sh` | runs the bridge on a gateway; refuses to start a second bridge on a domain that has one |
| `scripts/install_comms.sh`, `make_certs.sh` | install on one computer, certificates for mutual TLS |

Node parameters are in `configs/comms/comms.yaml`. `docs/TESTING.md` is the test plan, phase by phase; `docs/LINK_TUNING.md`
the router shaping and host tuning.

The files named `configs/comms/...` are in the `configs/` folder at the repository root; `rover_configs` installs
them.

## Set up

```bash
# every computer: ROS 2 jazzy and Cyclone
sudo apt install ros-jazzy-rmw-cyclonedds-cpp
# the two gateways (the NUC and one base computer) also need the bridge. From a checkout, this installs the
# version pinned in tools/config.yaml and checks its hash; both gateways must have the same one
sudo python3 tools/debs.py tools/config.yaml
sudo apt-mark hold zenoh-bridge-ros2dds   # not the snap: the service expects the apt binary

# in a bash shell (zsh users: source setup.zsh instead)
source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

`configs/comms/site.yaml` in this repository holds placeholder addresses. Copy it out of the repository (for example to
`~/site_local.yaml`), put in the real addresses and interface names (`ip -br addr`), and give that file to every
command below. Keep it out of git: the repository is public.

The link is encrypted with mutual TLS. Make the keys once, on a trusted laptop:

```bash
sh src/hardware/comms/rover_comms/scripts/make_certs.sh ~/site_local.yaml ~/certs   # prints the expiry date
# copy ca.pem, rover.key and rover.pem to the NUC; ca.pem, base.key and base.pem to the base gateway; then on each
sudo install -d /etc/rover && sudo cp ca.pem rover.key rover.pem /etc/rover/   # the base: base.key base.pem
```

Keep `ca.key` off the rover. The CA is valid for ten years and the two certificates for three; after that date the
link does not come up, so make new ones before it (`openssl x509 -enddate -noout -in /etc/rover/rover.pem`).

Then on EVERY computer, with its own name from the site file:

```bash
sudo -E sh $(ros2 pkg prefix rover_comms)/share/rover_comms/scripts/install_comms.sh nuc ~/site_local.yaml
```

The installer writes `/etc/rover/ros.env`, `cyclonedds.xml` and `site.yaml` for that computer and sets the kernel
buffers. On the site's gateway it also writes `/etc/rover/bridge.json5` and starts `rover-bridge`, after checking that
the keys are there (it stops before writing anything if one is missing) and letting the service's user read them. On
any other computer it removes a `rover-bridge` left from an earlier role. Then, in `~/.bashrc` of every computer, **before** the
workspace's `setup.bash`, add `source /etc/rover/ros.env` (it sets the domain, the Cyclone file and `ROVER_HOST`), and:

```bash
ros2 launch rover_comms comms.launch.py   # starts the nodes site.yaml lists for this computer (host:= to override)
```

After a change to a site's hosts, run the installer again on every computer of that site, so their peer lists match.
The other site is not touched.

The rover certificate names every rover computer, so the gateway can move without new keys. A site file with
`tls: false`, as `configs/comms/site_bench.yaml` has, turns TLS off for that site file only. Use it on a bench: without TLS,
anything plugged into either router is on the link, and ports 7447 to 7449 have no authentication. Both gateways must
use the same setting.

The supervisor restarts the bridge with `sudo -n systemctl restart rover-bridge`. On a gateway the installer writes
`/etc/sudoers.d/rover-bridge`, which allows the user who ran `sudo` that one command and nothing else, and removes it
again when the computer stops being a gateway. If the comms launch runs as another user, give the installer
`RUN_AS=<user>`.

## Things to know

- `ROS_DOMAIN_ID` in the environment wins over `domain` in the bridge file (bridge 1.10.2). Both come from
  `site.yaml`; a shell that has not sourced `/etc/rover/ros.env` is in the wrong domain and sees nothing.
- The bridge forwards a topic only while the other side has a subscriber. Anything that must not be lost needs its own
  acknowledgement.
- For the same reason a new one-off `ros2 topic echo --once` on a latched topic at the other site can show the
  **last value the bridge saw**, which may be old, before the current one arrives. To check a latched value from the
  base, keep `ros2 topic echo /mobility/steer_mode` running and read the newest line.
- `reliable_routes_blocking` is false: a congested reliable topic drops instead of stalling the direction.
- `max_hz` keeps the newest sample once per period. Never set it on commands.
- Priorities are set on the side that publishes. Services have none. Patterns are anchored (`^name$`), otherwise
  `/mobility/steer_mode` also matches `/mobility/steer_modes`.
- An idle bridge (no topic matched on both sides) is not in the ROS graph, so `bridge_guard.sh` only sees a bridge
  that forwards something. After a hard crash the old bridge stays listed until its DDS lease runs out, so the
  restart waits for that.
- Only one computer per site may run the bridge. Only the operator PC runs `link_heartbeat` and teleop.
- The rover's bridge is on the NUC, which also runs navigation: give the bridge a core of its own
  (`docs/LINK_TUNING.md`, section 3).
- Nothing here stops the rover when the link is lost. The drive stops by itself when `cmd_vel` falls silent
  (`command_timeout`); an autonomous run carries on. A hardware stop is still needed.
