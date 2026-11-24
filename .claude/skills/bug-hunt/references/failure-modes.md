# Failure modes to hunt for in rover code

A checklist for forming hypotheses. Each item says what to try. Not every item applies to every
package.

## Numbers and math

- **Zero or tiny time step.** `dt` of 0 divides by zero in a derivative term. A huge `dt` after a pause
  makes the derivative or integral jump. Try 0, 1e-9, negative, and a 100 times larger value.
- **NaN and infinity.** `min` and `max` in Python and C++ do not propagate NaN, so
  `max(-1, min(1, nan))` returns 1. Clamping can turn a NaN into full throttle. Try NaN in every input.
- **Integer or counter rollover.** A 16 bit tick counter wraps at 65536. Try values just before and after
  the wrap, a jump of exactly half the range, and a counter that goes backwards.
- **Integral windup.** Hold a large error for many steps, then remove it. The output must recover
  quickly and stay inside limits.
- **Unit and sign mix-ups.** Degrees against radians, ticks against metres, a flipped direction flag
  applied twice or not at all. Check that a known input gives a known physical answer.
- **Angle wrap.** Headings across plus or minus pi, joint angles across 0 and 360 degrees.
- **Division and normalization.** A zero length vector, a zero speed, an empty list in a mean or max.
- **Saturation.** What happens at and just beyond each limit, and does the limit exist on every path.
- **Float equality.** Comparing floats with `==`, or using a threshold with no hysteresis so a value
  flickers around it.

## State and time

- **First call after construction.** Previous value is `None` or zero and the first derivative or
  delta is nonsense. Look for a fabricated zero that commands motion.
- **Long gaps.** A node that was idle for a minute and resumes.
- **Reset and re-enable.** After a stop or an e-stop release, is old state (integral, previous error)
  cleared.
- **Clock.** Wall time against simulation time, time going backwards after a sim reset, timestamps from
  the wrong clock.
- **Ordering.** Messages arriving out of order, two inputs needed together but arriving at different
  rates, a callback that reads state another callback is writing.

## Messages and topics

- **Silence.** The input topic stops (joystick unplugged, CAN lost, camera dies). Does the output stop,
  hold the last command, or repeat it forever. A velocity command with no timeout is critical.
- **Stale data.** An old message treated as fresh because nothing checks the stamp.
- **Wrong shape.** Arrays shorter or longer than expected, empty arrays, indexes that assume a length.
- **Bad values in fields.** NaN, infinity, huge numbers, negative where only positive is meant, an
  unset `frame_id` or `child_frame_id`, a zero quaternion.
- **QoS mismatch.** A best effort publisher with a reliable subscriber receives nothing and logs a
  warning only. Latched data missed by a late joiner. Queue depth too small for a burst.
- **Name and namespace.** Absolute names that break when a namespace is added, remaps that point to
  nothing, a topic with two publishers.
- **Rate.** A publisher far faster or slower than the consumer expects, unbounded queues growing.

## Nodes and lifecycle

- **Bad parameters.** Missing, wrong type, out of range, zero where a divisor, a list of the wrong
  length. Does the node refuse to start with a clear message, or run with a broken value.
- **Start order.** The node starts before its inputs, before TF, before the simulator clock.
- **Restart and crash.** Kill the node and restart it. Does it recover, and what did the rover do while
  it was gone.
- **Shutdown.** Ctrl-C during a callback, threads or timers left running, motors left at the last
  command when the node exits.
- **Blocking.** A sleep, service call or file read inside a callback stalls every other callback in the
  same executor.
- **Exceptions in callbacks.** An uncaught exception in a Python callback can leave the node running but
  silent.
- **Threading.** Shared state with a multi-threaded executor and no lock.

## Hardware boundaries (test with fakes, never the real device)

- **CAN or serial.** Short frame, wrong id, duplicate, out of order, flood, bus-off, device missing at
  start, device vanishing mid-run.
- **Encoders.** Stuck value, jump, sign flip, rollover.
- **Joystick.** Axes at rest not exactly zero, axis array shorter than expected, buttons held.
- **Command path watchdog.** Is there one. If not, say so.

## Geometry, estimation and navigation

- **TF.** Missing transform, lookup in the future, frame name typo, loops.
- **Covariance.** Zero or negative covariance, NaN, a matrix of the wrong size.
- **Costmaps and planners.** Goal inside an obstacle, goal off the map, empty map, unreachable goal, a
  start already on the goal, oscillating recovery.
- **Sensor dropout.** Lidar or depth image with all NaN, a frame with zero points, a very late frame.
- **Kinematics.** Zero turning radius, in-place turn with the wheels not yet aligned, wheel index out of
  range, a direction flip table with the wrong length.

## Resources

- **Memory and queues** that only grow, files or sockets never closed, logs written at a high rate in a
  hot loop.
- **CPU.** A loop with no sleep, a callback slower than its timer period.
