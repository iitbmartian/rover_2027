# Sim time and parity

## Clocks

| Clock | Follows | Use |
|---|---|---|
| `Time.fixedTimeAsDouble` | automatic physics steps | stamps of physics data |
| `Time.timeAsDouble` | rendered frames, scaled | frame data |
| `Time.realtimeSinceStartup` | wall time | link timeouts, performance |
| ROS `/clock` | its publisher | nodes with `use_sim_time:=true` |

- Pick one owner of `/clock` per run, and stamp every simulator message on that timeline.
- A node with `use_sim_time:=true` and a silent `/clock` has time stuck at zero: its timers stop.
- Unity time and ROS wall time differ by an offset. Either publish `/clock`, or restamp in the ROS adapter. Say
  which in the README.
- Build `sec` and `nanosec` from a `double`. A `float` loses millisecond precision within hours.
- When physics outruns the frame rate, messages arrive in bursts. Use the stamp, and keep arrival time out of the
  maths.
- A frame longer than Maximum Allowed Timestep makes simulated time fall behind wall time.

## Lockstep

Physics advances only when the controller answers, so frame rate and transport delay leave the loop.

1. Set `Physics.simulationMode = SimulationMode.Script`.
2. Per answer, call the per-step logic and then `Physics.Simulate(Time.fixedDeltaTime)`, a fixed step each time.
3. Keep your own simulation clock and publish it. `Time.fixedTimeAsDouble` keeps following frames.
4. `FixedUpdate` still runs on its own schedule and `Physics.Simulate` leaves it uncalled. Put per-step logic in
   a method that the stepper calls, with one caller at a time.
5. Match each answer to the state it replies to, resend a lost state, and restore the previous mode on exit.

## Parity

Where C# copies Python logic, the Python side is the reference.

- Keep the copy in a plain class free of `UnityEngine` types, using `double`.
- Port the edge cases too: non-finite input, zero and negative `dt`, saturation, reset, negative zero.
- Feed both with the same sequences and compare outputs with a tight tolerance.
- Values that exist in both an Inspector default and a ROS YAML file need a test that compares them. The value
  stored in a scene or prefab needs a look of its own.
- Gains and safety states stay in ROS and are sent to Unity.

```bash
UNITY_EDITOR=<editor folder> python3 src/simulation/rover_unity/project/Tools/Parity/parity.py
```

It compiles with the tools inside the editor folder, with the editor closed. Expect `PARITY OK`. Run it after a
change to either side. On a machine lacking the editor, report the check as unrun.

## Sources

- [Physics.Simulate](https://docs.unity3d.com/6000.1/Documentation/ScriptReference/Physics.Simulate.html)
