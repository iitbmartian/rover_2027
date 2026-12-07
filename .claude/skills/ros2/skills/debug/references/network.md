# Between machines

## Settings that decide who finds whom

| Variable | Values | Effect |
|---|---|---|
| `ROS_DOMAIN_ID` | 0 (default) to 101 is safe everywhere | different ids never talk |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | `SUBNET` (default), `LOCALHOST`, `OFF`, `SYSTEM_DEFAULT` | how far multicast discovery reaches |
| `ROS_STATIC_PEERS` | `addr1;addr2` | extra hosts to discover, with or without multicast |
| `ROS_LOCALHOST_ONLY` | deprecated since Iron | replaced by the two above |
| `RMW_IMPLEMENTATION` | middleware | use the same on every machine |

Between two hosts, both on `SUBNET` find each other through multicast. A host on `LOCALHOST` is reached from
another only when the other lists it in `ROS_STATIC_PEERS`, and it is then discovered through that peer entry.
`OFF` finds nobody. `rmw_zenoh` ignores the range and peer variables.

On Linux, domain ids 0 to 101 and 215 to 232 stay clear of the ephemeral ports. Each process takes two ports:
above about 120 processes on one host, ports spill into the next domain.

## Checks, in order

1. `printenv | grep -E '^(ROS_|RMW_)'` on both machines. Nodes read these at start, so restart nodes and run
   `ros2 daemon stop` after a change.
2. `ping` in both directions.
3. Multicast: `ros2 multicast receive` on one, `ros2 multicast send` on the other.
4. Firewall: allow UDP between the machines.
5. `ros2 doctor --report` for the network interfaces in use.
6. `ros2 node list --no-daemon --spin-time 10`.

Containers need host networking, or static peers, to be found from outside (unverified).

## Large data and WiFi

| Symptom | Cause | Remedy |
|---|---|---|
| a stream hangs for about 30 s over WiFi | lost IP fragments fill the kernel reassembly buffer | best effort QoS; lower `net.ipv4.ipfrag_time`; raise `net.ipv4.ipfrag_high_thresh` |
| large messages dropped with Cyclone DDS | small receive buffer | raise `net.core.rmem_max` and Cyclone's minimum socket buffer |
| images saturate the link | raw data | compressed transport, lower rate or size, process on the sensor's machine |

```bash
sudo sysctl net.ipv4.ipfrag_time=3                   # seconds, default 30
sudo sysctl net.ipv4.ipfrag_high_thresh=134217728    # bytes, default 262144
```

These are system-wide settings (unverified here). Ask the machine's owner, record the old value, then change.

## Sources

- <https://docs.ros.org/en/jazzy/Tutorials/Advanced/Improved-Dynamic-Discovery.html>
- <https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Domain-ID.html>
- <https://docs.ros.org/en/jazzy/How-To-Guides/DDS-tuning.html>

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors. Changed from the
original. Checked 2026-12-07 for Jazzy.
