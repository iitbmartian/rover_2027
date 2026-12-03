# rover_bringup

Launch files. Per machine profiles for the Jetson, the NUC and laptops will join the simulator one.

| Launch file | Starts |
|---|---|
| `sim.launch.py` | Gazebo, controllers, suspension controller, the drive stack, teleop |
| `pipeline.launch.py` | the simulator, state estimation, SLAM and navigation |
| `mobility.launch.py` | the drive stack for `domain:=mock`, `gazebo`, `unity` or `real` |

`pipeline.launch.py` sets the steering mode to `ackermann` when navigation starts. Teleop together with
navigation logs a warning: both publish `cmd_vel`. The SLAM database is deleted at every start unless
`delete_db_on_start:=false`.

Do not run the pipeline with `ROS_LOCALHOST_ONLY=1` or a localhost discovery range: it has more processes than Fast
DDS finds that way, and navigation can fail to come up.

Topic names are in `config/names.yaml`. All three launch files take `names:=<file>` to rename some of them.

## Run

```bash
./rover sim --autonomy flat          # everything, give goals with nav_rviz:=true
./rover sim                          # flat ground with the teleop window
./rover sim ledge --headless         # no windows
```

`launch/sim.launch.py` arguments: `world`, `gui`, `teleop` (in the terminal), `teleop_gui`, `physics_engine`, `mass_scale`, `mesh_collision`, `drive_stack`, `sim`, `x`, `y`, `z`, `yaw`.

## Drive stack

```bash
ros2 launch rover_bringup mobility.launch.py domain:=mock
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true input:=keyboard
ros2 launch rover_bringup mobility.launch.py domain:=unity input:=keyboard   # then press Play in Unity
ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy
ros2 service call /mobility/arm std_srvs/srv/SetBool "{data: true}"   # the real rover starts disarmed
```

Arguments: `domain`, `input` (`keyboard`, `keyboard_terminal`, `joy`, `none`), `include_sim`, `world`, `gui`,
`publish_odom`, `use_sim_time`, `extra_params`, `names`, `keyboard_prefix`, `fake_wheels`, and for Unity `unity_control` (`setpoint`, `effort`, `twist`), `start_endpoint`, `ros_ip`.

Topic names are in `config/names.yaml`, the rover's limits in `rover_description/config/rover_limits.yaml`. See
[targets](../../../docs/structure/targets.md).
