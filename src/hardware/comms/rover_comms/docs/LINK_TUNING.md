# Tuning the link

What the code cannot do: the routers' queues and the computers' own settings. Do these in phase 3 of
`TESTING.md`, after the baseline (3.1) is measured, and measure again after each step so the gain is a number.

## 1. Shape the radio-facing router port

Without this, a video burst fills the queue in front of the radio and every command waits behind it. Shape egress to
about 80 % of the **floor** rate (the lowest sustained `iperf3` result at the farthest operating distance), so the
queue forms in the router, where it is sorted, and not inside the radio.

Linux or OpenWrt router, on both routers, `radio0` being the port towards the C5c:

```bash
tc qdisc replace dev radio0 root cake bandwidth <80% of floor>mbit diffserv4 nowash
tc -s qdisc show dev radio0      # per-tin counters: the control lane (EF) must count in the Voice tin
```

On OpenWrt the same through `sqm-scripts` (`luci-app-sqm`): queue discipline `cake`, script `layer_cake.qos`,
egress set as above; leave ingress off on this port, the other router shapes that direction.

The lanes mark their packets (`link.yaml`: control `0xB8` EF, telemetry `0x48` AF21, video `0x28` AF11).
Check the marks arrive (`TESTING.md` 1.3) and that the C5c does not rewrite them.

If the router cannot shape: keep video under 50 % of the floor (`output_quality` and `output_rate` of
`rover_cameras`' `cameras.yaml`, `max_hz` in `link.yaml`), and give ports 7447 (control), 7448 (telemetry) and 7449
(video) priorities in whatever QoS the router has.

## 2. One lost segment should not cost 200 ms

Linux waits at least 200 ms before retransmitting a lost TCP segment. Towards the other site's gateway only, on each
gateway (example on the rover gateway, base gateway `.111`):

```bash
sudo ip route replace 192.168.69.111/32 dev eth0 rto_min 50ms
ss -ti dst 192.168.69.111         # rto: shows the new floor once traffic flows
```

Not persistent: run it from a unit that starts after `network-online.target`.

## 3. The computers

```bash
# no frequency ramp-up delay, on all five computers (not persistent either)
echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor

# keep the bridge off the cores that spike (gateway only): systemctl edit rover-bridge
[Service]
CPUAffinity=3
```

`CPUAffinity` helps only if the other heavy processes stay off that core; on the RPi gateway nothing heavy should run
anyway. `Nice=-5` is already in the unit.

## 4. Faster control, after shaping

With the link shaped, the 50 Hz teleop timer is the largest single delay (0 to 20 ms). Teleop at 100 Hz
(`rover_mobility` `teleop.yaml` `update_rate`) costs about 60 kbit/s more. The heartbeat is at 20 Hz already. Then set
`link_watchdog.timeout` from the stopping distance and the measured jitter: at least 3 heartbeat periods plus the
p99.9 jitter (about 0.2 to 0.25 s at 20 Hz), never below what phase 4 shows the link can hold.

## 5. Time

`chrony` on every computer, one of them the server, so logs and stamps line up. Control does not depend on it:
staleness is judged on receipt time, and `link_probe` uses the rover's clock only.
