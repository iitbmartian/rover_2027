# Recording and replay with rosbag2

Bags stay out of git. Record into a folder outside the repository and share the file separately.

## Record

```bash
ros2 bag record -o ~/bags/<name> --topics /odom /tf /tf_static
ros2 bag record -o ~/bags/<name> -a                       # every topic
ros2 bag info ~/bags/<name>
```

Ctrl-C stops and writes `metadata.yaml`. In a script use `timeout -s INT 60 ros2 bag record ...`: a recorder
started with `&` in a non-interactive shell ignores SIGINT, and a killed one leaves an unreadable folder
(`ros2 bag reindex` may repair it, unverified).

| Option | Use |
|---|---|
| `-s mcap`, `-s sqlite3` | storage format; Jazzy defaults to MCAP |
| `--use-sim-time` | stamp with `/clock`; needs a clock publisher, or the bag stays empty |
| `-b <bytes>`, `-d <seconds>` | split files |
| `--compression-mode file --compression-format zstd` | compress |
| `--exclude-topics`, `-e <regex>` | narrow `-a`, for example drop raw images |

Include `/tf` and `/tf_static` when replay needs transforms. Check `ros2 bag info` for message counts before
leaving the test site.

## Play

**Replaying command topics can move the rover.** Play on a machine and domain with no hardware attached, or play
only sensor topics.

```bash
ros2 bag play ~/bags/<name> --clock                       # publish /clock; set use_sim_time on the nodes
ros2 bag play ~/bags/<name> --topics /odom /tf
ros2 bag play ~/bags/<name> --remap /odom:=/odom_recorded
ros2 bag play ~/bags/<name> -r 0.5 --start-paused         # also -l to loop, --start-offset <seconds>
```

Leave out the topics that the node under test publishes, so one source feeds each topic.

## QoS overrides

Recorder and player adapt to the offered QoS. Override when a late or best effort publisher is missed.

```yaml
# overrides.yaml
/map:
  durability: transient_local
  history: keep_last
  depth: 1
/scan:
  reliability: best_effort
  history: keep_last
  depth: 10
```

```bash
ros2 bag record --qos-profile-overrides-path overrides.yaml -a -o ~/bags/<name>
ros2 bag play --qos-profile-overrides-path overrides.yaml ~/bags/<name>
```

## A bag as test input

1. Cut a short recording that shows the case.
2. Replay it with `--clock` into the node under `use_sim_time`.
3. Record the output topics and compare numbers with tolerances.
4. For CI, prefer a few literal messages in the test over a stored bag.

## Faults

| Symptom | Check | Fix |
|---|---|---|
| bag has zero messages | topic names; `--use-sim-time` without `/clock` | fix the names or start the clock |
| `Could not find metadata` | recorder ended without Ctrl-C | stop with SIGINT; try `ros2 bag reindex` |
| a latched topic is missing | durability | override with `transient_local` |
| replay is ignored by a node | QoS, `use_sim_time`, stale stamps | override, set sim time, use `--clock` |
| custom types fail to record or play | workspace sourced in that shell | source it |

## Sources

- <https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Recording-And-Playing-Back-Data/Recording-And-Playing-Back-Data.html>
- <https://docs.ros.org/en/jazzy/How-To-Guides/Overriding-QoS-Policies-For-Recording-And-Playback.html>
- <https://github.com/ros2/rosbag2/blob/jazzy/README.md>

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors, and from rosbag2
([Apache-2.0](https://www.apache.org/licenses/LICENSE-2.0)), by its contributors. Changed from the original.
Checked 2026-12-07 for Jazzy.
