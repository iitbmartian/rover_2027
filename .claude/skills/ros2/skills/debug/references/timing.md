# Deadlock, time and rates

## A node stops reacting

A synchronous `client.call()` inside a subscription, timer or service callback waits for a response that the same
thread has to deliver. It hangs silently, with an empty log.

| Cause | Fix |
|---|---|
| `call()` in a callback | `call_async()` and a done callback |
| waiting on a future in a callback | return, and continue in the done callback |
| caller and client share a mutually exclusive callback group (the default group) | separate groups and a multi-threaded executor |
| long loop or `sleep` in a callback | a timer that does one step, or an action with its own group |

To see where a Python node is stuck, `py-spy dump --pid <pid>` prints the stacks (unverified here). For C++,
attach `gdb -p <pid>` and run `thread apply all bt` (unverified here). Choosing executors and groups:
[executors](../../nodes/references/executors.md).

## Simulated time

| Symptom | Check | Fix |
|---|---|---|
| clock reads 0, timers never fire | `use_sim_time` true while `/clock` is silent | start the clock source or set it false |
| "extrapolation into the past or future" | `use_sim_time` differs between nodes | set it the same on every node |
| data looks hours old | one side stamps wall time, the other sim time | as above |
| time jumps backwards | a bag replayed in a loop | restart the consumers, or handle the jump |

```bash
ros2 param get /node use_sim_time
ros2 topic info -v /clock
```

A time of zero means "no time yet". Measure timeouts of hardware commands with a clock that keeps running when
`/clock` stops (steady clock).

## Rates and stale data

```bash
timeout -s INT 10 ros2 topic hz /topic
ros2 topic delay /topic          # age of the header stamp
```

| Symptom | Likely cause |
|---|---|
| rate lower than the timer period | callback takes longer than the period |
| delay grows steadily | queue backs up: subscriber slower than publisher, deep history |
| gaps on best effort | drops, common with large messages |
| `hz` low on a large message, publisher reports full rate | serialisation or transport cost; see [network](network.md) |
| machines disagree about age | clocks unsynchronised: set up NTP or chrony |

`hz` is itself a subscriber, so on a loaded system its number is a lower bound.

## Transforms

```bash
ros2 run tf2_ros tf2_echo <target> <source>
ros2 run tf2_tools view_frames       # writes a PDF of the tree
ros2 topic echo --once /tf_static
```

`tf2_echo` reports a missing frame while it is still filling its buffer, so read the later lines. Tree rules and
owners: [frames-tf](../../stack/references/frames-tf.md).

## Tracing

For callback durations and scheduling, `ros2_tracing` records events with low overhead on Linux (unverified
here).

```bash
sudo apt-get install -y ros-jazzy-ros2trace ros-jazzy-tracetools-analysis babeltrace
ros2 run tracetools status            # "Tracing enabled"
ros2 trace --session-name <name>      # Enter starts, Enter stops, output under ~/.ros/tracing
babeltrace ~/.ros/tracing/<name> | less
```

## Sources

- <https://docs.ros.org/en/jazzy/How-To-Guides/Sync-Vs-Async.html>
- <https://docs.ros.org/en/jazzy/How-To-Guides/Using-callback-groups.html>
- <https://docs.ros.org/en/jazzy/Tutorials/Advanced/ROS2-Tracing-Trace-and-Analyze.html>
- <https://design.ros2.org/articles/clock_and_time.html>

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors, and from
design.ros2.org ([CC BY 3.0](https://creativecommons.org/licenses/by/3.0/)), by its authors. Changed from the
original. Checked 2026-12-07 for Jazzy.
