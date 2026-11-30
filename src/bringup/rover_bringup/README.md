# rover_bringup

Launch files. Per machine profiles for the Jetson, the NUC and laptops will join the simulator one.

| Launch file | Starts |
|---|---|
| `sim.launch.py` | Gazebo, controllers, drive nodes, teleop |
| `pipeline.launch.py` | the simulator, state estimation, SLAM and navigation |

`pipeline.launch.py` sets the steering mode to `ackermann` when navigation starts. Teleop together with
navigation logs a warning: both publish `cmd_vel`. The SLAM database is deleted at every start unless
`delete_db_on_start:=false`.

## Run

```bash
./rover sim --autonomy flat          # everything, give goals with nav_rviz:=true
./rover sim                          # flat ground with the teleop window
./rover sim ledge --headless         # no windows
```

`launch/sim.launch.py` arguments: `world`, `gui`, `teleop` (in the terminal), `teleop_gui`, `physics_engine`, `mass_scale`, `mesh_collision`, `sim`, `x`, `y`, `z`, `yaw`.
