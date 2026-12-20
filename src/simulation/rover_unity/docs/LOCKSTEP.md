# Lockstep and the rover's link


```bash
ros2 launch rover_bringup sim.launch.py sim:=unity unity_control:=effort lockstep:=true link:=rover
ros2 launch rover_teleop teleop.launch.py params:=configs/mobility/parameters/unity.yaml
ros2 launch rover_bringup mobility.launch.py parameters:=unity use_sim_time:=true \
  extra_params:=configs/mobility/parameters/unity_lockstep.yaml
```

Unity steps its physics only when `unity_adapter` answers, so frame rate and ROS-TCP timing leave the loop,
and ROS runs on Unity's physics time (`/clock`). The adapter puts the rover's CAN link back in between:
reading rate, delay, jitter, losses, the steering sensor's step. Without `link:=` there is no delay.

| `link:=` | Readings | Use |
|---|---|---|
| `rover` | 55 Hz | boards as the electronics team described them |
| `rover_fast` | 180 Hz | the most the C++ CAN chain was seen to carry on the Pi |
| `rover_today` | 5 Hz | the one real board today, driving breaks up |

The delays in the three files are measured on the Pi 5 with the C++ driver.
