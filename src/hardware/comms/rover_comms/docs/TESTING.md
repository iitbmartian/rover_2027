# Testing the link, phase by phase

Each phase needs the one before it to pass. IDs `T*` are the tests of the radio link plan, `G*` the gate tests of the
flat network runbook; where a test here is one of those, it says so. Write the numbers you measure into a table as you
go: the watchdog timeout and the `link_probe` limits are set from them in phase 4.

| Phase | Hardware | Proves |
|---|---|---|
| 0 | this repository, one computer | the code: renderers, checks, nodes, and two real bridges on loopback |
| 1 | two computers, one ordinary router | the two-site setup between real machines: isolation, lanes, safety, recovery |
| 2 | all five computers, the two routers cabled together (no radios) | several computers per site, discovery, adding a base PC, moving the gateway |
| 3 | the same with the two C5c radios in between, on the bench | radio filter, no DDS on the radio, baseline, shaping |
| 4 | on the rover, outside | range, link cuts, soak, the final timeouts |

## Phase 0: one computer

```bash
rover build rover_comms rover_cameras && rover test rover_comms rover_cameras rover_msgs && rover check
```

The `ros` layer includes `test_bridge_pair.py`: it renders both bridge files with `render_bridge`, runs two real
`zenoh-bridge-ros2dds` processes in two domains with the Cyclone file `render_cyclone` makes (multicast off, unicast
peers), and checks over them the heartbeat, the probes, the camera picture, a camera click, a servo jog (to a fake
board), the e-stop release, the stop when the heartbeat ends, and that `bridge_guard.sh` refuses a second bridge.
It is skipped where the bridge is not installed.

## Phase 1: two computers on one router

One computer plays the rover gateway (`rover_pc`), the other the base gateway and operator (`base_pc`). Both on the
same router, by cable or Wi-Fi. Any two laptops with ROS 2 jazzy, the workspace built, and the bridge installed.

### Set up

1. On each computer `ip -br addr`: note the address and interface name. Give both a fixed address (a DHCP reservation in
   the router, or static), since `site.yaml` names them.
2. Copy `config/site_bench.yaml` somewhere (for example `~/site_bench.yaml`, the same file on both computers) and put in
   the two addresses, their `interface:` names, the router's address as both `router:` entries, and `network:`.
3. Check the router lets the two computers talk (some guest or Wi-Fi networks isolate clients):
   `ping -c 20 <other computer>` from each. No loss, else fix that first.
4. On each computer, with its own name:

   ```bash
   sudo -E sh $(ros2 pkg prefix rover_comms)/share/rover_comms/scripts/install_comms.sh rover_pc ~/site_bench.yaml
   sudo -E sh $(ros2 pkg prefix rover_comms)/share/rover_comms/scripts/install_comms.sh base_pc ~/site_bench.yaml
   ```

5. In `~/.bashrc` of each, after any `ROS_DOMAIN_ID` or `ROS_AUTOMATIC_DISCOVERY_RANGE` line you already have and before
   the workspace's `setup.bash`: `source /etc/rover/ros.env`. Open a new shell and check `echo $ROS_DOMAIN_ID $ROVER_HOST`
   (42 rover_pc, 43 base_pc).
6. On `rover_pc` check that the supervisor may restart the bridge (the installer wrote the rule):
   `sudo -n -l /usr/bin/systemctl restart rover-bridge` prints the command and asks no password.
7. On each: `ros2 launch rover_comms comms.launch.py`. It prints which nodes it starts for that computer.

On the bench both sites share one router, so the supervisor pings that router: pulling `base_pc` off the network makes
`rover_pc` restart its bridge once a minute (test 1.12 uses this). With the real routers it pings the base router,
which stands in front of the radio.

### Tests

| # | Test | How | Pass |
|---|---|---|---|
| 1.1 | Services up | both: `systemctl status rover-bridge`, `journalctl -u rover-bridge -n 30` | active, no `WARN`/`ERROR` lines about listen or connect |
| 1.2 | Three lanes | `rover_pc`: `ss -tn state established '( sport >= :7447 and sport <= :7449 )'` | one connection on each port, from `base_pc`. `base_pc`: `ss -tln \| grep 744` shows nothing (the base listens on no port) |
| 1.3 | DSCP marks (T4) | `rover_pc`: `sudo tcpdump -ni <iface> -v -c 20 'tcp portrange 7447-7449'` | `tos 0xb8` on 7447, `0x48` on 7448, `0x28` on 7449, both directions |
| 1.4 | Sites isolated (T1, G5) | stop the bridge on `rover_pc` (`sudo systemctl stop rover-bridge`). On `base_pc`: `ros2 node list` and `ros2 topic list`; again with `ROS_DOMAIN_ID=42 ros2 topic list` | no rover node in either; start the bridge again |
| 1.5 | No DDS between the computers (T19) | `rover_pc`: `sudo tcpdump -ni <iface> 'udp portrange 7400-18500 and host <base_pc>'` for 5 min while both run | zero packets. Each site still sees its own nodes: `ros2 node list` on each shows its own link nodes |
| 1.6 | Heartbeat crosses | `rover_pc`: `ros2 topic hz /comms/heartbeat` | about 20 Hz |
| 1.7 | Allow list (T2) | `rover_pc`: `ros2 topic pub /not_listed std_msgs/msg/String "{data: x}"`; `base_pc`: `ros2 topic list` | `/not_listed` absent on the base |
| 1.8 | Rate caps (T3) | `rover_pc`: `ros2 topic pub -r 50 /mobility/wheel_odom nav_msgs/msg/Odometry "{}"`; `base_pc`: `ros2 topic hz /mobility/wheel_odom` | about 10 Hz |
| 1.9 | Commands not capped | `base_pc`: `ros2 topic pub -r 50 /cmd_vel_teleop geometry_msgs/msg/TwistStamped "{}"`; `rover_pc`: `ros2 topic hz /cmd_vel_teleop` | about 50 Hz |
| 1.10 | Round trip, idle (T5) | `rover_pc`: `ros2 topic echo /comms/link_stats` for a minute; also `ping -c 300 -i 0.2 <base_pc>` | level 0 (OK) after the first 10 to 30 s; note `rtt_ms`, `rtt_p95_ms` beside ping's avg and max |
| 1.11 | Heartbeat lost (G11) | `rover_pc`: run `ros2 launch rover_safety safety.launch.py` and `ros2 topic echo /safety/estop`. Release with `ros2 service call /safety/estop_request std_srvs/srv/SetBool "{data: false}"` while the base runs, then stop the base launch (Ctrl-C) | `data: true` within about 0.5 s; it stays `true` after the launch is back, until released |
| 1.12 | Link cut 60 s (T9) | `base_pc`: `sudo tc qdisc add dev <iface> root netem loss 100%`, wait 60 s, `sudo tc qdisc del dev <iface> root` | e-stop on during the cut; `link_stats` level 3; heartbeat back on `rover_pc` within about 4 s of the restore, without restarting anything |
| 1.13 | Short cuts | repeat 1.12 twenty times with cuts of 5 to 30 s | every time it comes back by itself |
| 1.14 | Latched state (T10) | `rover_pc`: `ros2 topic pub --qos-durability transient_local --qos-reliability reliable /mobility/steer_mode std_msgs/msg/String "{data: crab}"`, `base_pc` keeps an echo of it running, cut as 1.12, change the value, restore; on `base_pc` a running `ros2 topic echo --qos-durability transient_local --qos-reliability reliable /mobility/steer_mode` | the running subscriber's newest line is the latest value |
| 1.15 | Poor link (T16, ladder) | `base_pc`: `sudo tc qdisc add dev <iface> root netem delay 100ms 20ms loss 5% rate 2mbit` for 2 min | no crash; `link_stats` level rises to 2 or 3 at once; after `tc qdisc del` it comes back one step per 10 s; 1.9 still works, slower |
| 1.16 | Bridge crash (T13) | `rover_pc`: `sudo pkill -9 zenoh-bridge` | systemd restarts it; heartbeat back. Write down the time (bridge_guard waits for the old DDS lease) |
| 1.17 | Node crashes (T13) | kill `link_watchdog`, `link_probe`, `bridge_supervisor`, `link_echo` one at a time (`pkill -f lib/rover_comms/<name>`) and start the launch again | the others carry on; a killed watchdog is the one that leaves no stop requests: watch for it |
| 1.18 | Stuck bridge (T14) | `rover_pc`: `sudo systemctl kill -s STOP rover-bridge` | supervisor logs a restart after about 10 to 16 s; not more than once a minute |
| 1.19 | Second bridge refused (T15) | on `base_pc` with everything running: `bash -c 'source /etc/rover/ros.env && sh /etc/rover/bridge_guard.sh'; echo $?` | exit 1 and the refusal message |
| 1.20 | Late start (G6) | after an hour running, start a new node on `rover_pc` (`ros2 run demo_nodes_cpp talker`) | `ros2 topic list` on `rover_pc` shows `/chatter` within seconds (it does not cross: not listed) |
| 1.21 | TLS (T17) | `make_certs.sh ~/site_bench.yaml ~/certs`, copy each side's files to `/etc/rover`, `tls: true` in a copy of `link.yaml`, install again with that file; then once with the base's `base.pem` removed | works with the keys; refused without. Compare `top -p $(pgrep zenoh-bridge)` CPU with and without TLS |

Clean up after 1.12 to 1.15: `sudo tc qdisc del dev <iface> root` (an error just means nothing was set).

## Phase 2: all computers, routers cabled together

Real addresses from `config/site.yaml`, every computer cabled to its site's router, the two routers joined by a cable
where the radios will go. Routers in bridge mode, DHCP off (runbook sections 3.1 and 4). Install on all five computers.

| # | Test | Pass |
|---|---|---|
| 2.1 | G1: ping every address from both sides, 100 each | no loss, one MAC per address in `ip neigh` |
| 2.2 | G4: `ros2 node list` on the NUC | nodes of the Jetson and RPi, nothing of the base; same for base2 against base1 |
| 2.3 | G5: on the NUC with `ROS_DOMAIN_ID=43` set by hand | no base topics either |
| 2.4 | G7: e-stop and `/cmd_vel_teleop` across | as 1.11 and 1.9, now between computers that are not gateways (teleop on base1, the consumer on the NUC) |
| 2.5 | T1, T2, T3, T5, 1.11 to 1.19 again | as in phase 1 |
| 2.6 | G9: pull base2, then a rover computer that is not the gateway | the supervisor restarts nothing; pull the base router and it does, after 13 to 16 s |
| 2.7 | T11: a second viewer (`ros2 topic echo /mobility/wheel_odom` on base2) | byte counters on the cable between the routers (`ip -s link` on a router) move by under 1 % |
| 2.8 | T12, G10: add base3 (main plan 9.2) | under 10 minutes; no file on a rover computer changed |
| 2.9 | Move the base gateway to base2: `gateway: true` there, installer on base2 and base1 | base1's service is removed, base2's runs, topics cross again |

## Phase 3: radios on the bench

Runbook sections 2 and 3 first (radios in bridge mode with their own addresses, `radio_guard.nft` on both routers).

| # | Test | Pass |
|---|---|---|
| 3.1 | T0: `iperf3 -c <other side> -t 60`, both directions, TCP and `-u -b`; `ping -i 0.2 -c 2000` | floor rate and RTT p50, p99, p99.9 recorded |
| 3.2 | G2, T20: `tcpdump -ni radio0 'broadcast or multicast'` on the base router while the rover computers boot | only ARP; drop counters in `nft list ruleset` rise |
| 3.3 | G3, T19: `tcpdump -ni radio0 'udp portrange 7400-18500'` for 5 min | zero |
| 3.4 | T6, G8: `iperf3 -u` at the shaped rate plus `/cmd_vel_teleop`, with and without shaping (`docs/LINK_TUNING.md`) | `rtt_p95_ms` within a few ms of idle with shaping; the number without it written down |
| 3.5 | T8: `tc netem rate 8mbit delay 20ms loss 1%` on both routers' radio ports | level rises; control RTT stays flat |
| 3.6 | phase 1 tests 1.10 to 1.18 over the radio | as there |

## Cameras over the link

In phase 1 and again over the radio, with `rover_cameras` and `rover_safety` on the rover and the commands run on the
operator PC (or from the dashboard once it shows the cameras).

| # | Test | Pass |
|---|---|---|
| C.1 | Feed: `ros2 topic hz /cameras/tiled/compressed` and `ros2 topic bw` on it | about 10 Hz; note the bandwidth with all cameras in the grid and with one large |
| C.2 | `ros2 service call /cameras/select_mode rover_msgs/srv/SelectCameraMode "{x_norm: 0.1, y_norm: 0.1}"`, twice | the mode goes 1, then 0 |
| C.3 | `ros2 action send_goal /cameras/jog_servo rover_msgs/action/JogCameraServo "{camera: cam1, servo: 1, delta: 0.2}"` with `ros2 topic echo /cameras/joint_states` running | the servo turns in small steps and the angle follows |
| C.4 | The same with the e-stop on | aborted with "the e-stop is engaged"; nothing moves |
| C.5 | Cut the link as 1.12 | the picture stops and returns by itself |
| C.6 | 1.9 (commands at 50 Hz) while the feed runs at the radio's floor rate | commands stay at about 50 Hz; if not, lower `output_quality` or `output_rate` in `cameras.yaml` |

## Phase 4: on the rover

With the hardware stop in reach and the rover on blocks for the first runs.

| # | Test | Pass |
|---|---|---|
| 4.1 | Stopping distance: drive at top speed, pull the heartbeat (1.11) | stops; measure the distance and set `link_watchdog.timeout` from it (main plan 5.4) |
| 4.2 | Range: drive away until `link_stats` reaches POOR, then LOST | note distance, RTT, loss at each level; set the `link_probe` limits so DEGRADED comes before control suffers |
| 4.3 | T9, T10, T13, T14 outside | as in phase 1 |
| 4.4 | Lease: a day of driving with `lease_ms: 3000` | no link drops in `journalctl -u rover-bridge` that the radio did not cause |
| 4.5 | T18 soak: 2 h of driving | no memory growth (`ps -o rss` of the bridge each 10 min), no restarts, no e-stops from the link |
