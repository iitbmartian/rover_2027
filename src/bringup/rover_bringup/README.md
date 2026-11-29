# rover_bringup

Launch files. Per machine profiles for the Jetson, the NUC and laptops will join the simulator one.

## Run

```bash
./rover sim                          # flat ground with the teleop window
./rover sim ledge --headless         # no windows
```

`launch/sim.launch.py` arguments: `world`, `gui`, `teleop` (in the terminal), `teleop_gui`, `suspension`,
`physics_engine`, `mass_scale`, `mesh_collision`, `sim`, `x`, `y`, `z`, `yaw`.
