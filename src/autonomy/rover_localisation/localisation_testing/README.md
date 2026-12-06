# localisation_testing

Tests and compares the localisation algorithms, from a window or from the command line. The cases and the results
are in [`../LOCALISATION.md`](../LOCALISATION.md).

Simulator and performance tests of localisation go in `sim/` here. Unit, node and launch tests go in
`src/tests/autonomy/<package>`.

## The window

```bash
./rover build
source install/setup.bash
ros2 launch localisation_testing localisation_testing.launch.py
```

| Choose | Options |
|---|---|
| algorithms | any of the six |
| sensor setups | wheels, wheels + IMU, wheels + IMU + GPS, each also with noisy wheels |
| Gazebo worlds | `empty_world`, `flat`, `marsyard`, `ledge`, `bars` |
| quick tests, no Gazebo | clean, noisy wheels, wheel radius 5 % off |
| Gazebo | headless, or with its window to watch |
| repeats | 1 to 50 |
| sensor noise | wheel speed and steering, GPS, IMU gyro and accelerometer, IMU orientation variances |

Every chosen world is run with every chosen setup. Start runs them one after the other, each about 2 minutes, and
Cancel stops the running one and writes the report of what finished. Closing the window cancels too.

The noise fields start with the values of
[`localization_base.yaml`](../rover_localization_base/config/localization_base.yaml). A changed one applies to the
runs of that session only: each run gets a copy of the file (`runs/<case>_base.yaml`), which the simulator, the
wheel chain, the GPS conversion and every filter are started with. Wheel and steering noise act in the noisy setups.
Gazebo gives the IMU orientation without noise, so its variances only change what the filters are told.

Before each drive the parameters of the running nodes are read and compared with that copy. A run with a difference
fails and names it. What the nodes had is in `runs/<case>_parameters.yaml`, and the "Settings used" page of the
report also gives the GPS and gyro noise measured while the rover stood.

Launch arguments: `output_dir` (a new folder in `~/localisation_results` when empty) and `test_domain` (73). The
runs use that ROS domain and stay on this machine, because they drive a rover. A run refuses to start when a
simulator already runs on the domain: a left over one takes the controllers of the new one, whose rover then stands.

## The report

| File | Holds |
|---|---|
| `report.pdf` | what was run, a summary per algorithm, tables per world and setup (position, final and heading error, processor use), and for every run the paths, the error over time and its numbers |
| `summary.csv` | the means per algorithm, and per world, setup and algorithm |
| `runs.csv` | one row per run and algorithm |
| `runs/` | per run the result (JSON, with the paths), the log, the base settings and the parameters of the nodes |

| Number | Is |
|---|---|
| rms, final, max (m) | position error against the simulator's `odom`, both seen from their pose at the start of the drive |
| % path | final error over the distance driven |
| yaw (deg) | rms heading error |
| speed (m/s) | rms error of the speed |
| cpu %, MB | of one core and resident memory, of the processes of that filter's launch. Without the wheel chain and the GPS conversion, which all share |
| Hz | estimates per simulated second |
| odometry/gps, origin off | position error of the GPS alone, and how far its origin is from where the rover started |
| wall time, real time factor | of the run, and how well the simulator kept up |

An algorithm that gives no estimate or a value that is not a number is listed as failed and enters no mean.
"common rms" is the mean over the cases every chosen algorithm got through. All filters of a run share one
computer, so compare processor numbers within a run, not between machines.

## Without the window

```bash
./rover test --layer sim localisation_testing                          # empty_world and marsyard, all setups
ros2 run localisation_testing compare_in_sim.py --world empty_world --setup wheels_imu_gps --repeats 3
ros2 run localisation_testing compare_in_sim.py --world bars --setup wheels_imu --algorithm ekf ukf_custom --gui
ros2 run localisation_testing compare_in_sim.py --setup wheels_imu_gps --set gps_horizontal=0.5
ros2 run localisation_testing compare_filters.py clean                 # the quick test
```

`--set` takes the noise fields (`--help` lists them), `--domain` another ROS domain.

## How a run works

It starts Gazebo, the wheel chain, with GPS the conversion, and every chosen filter with its own topic and no
transform. So no filter depends on another one being chosen or working. The GPS conversion is given a start at the
origin, and `odom` to `base_footprint` with the IMU's heading, which it needs to take the antenna offset out.

`empty_world`, `flat` and `marsyard` are driven in loops within 3 m of the start: forward and back, a circle each
way, crab out and back, a turn on the spot (22 m). `ledge` and `bars` are driven 4 m straight over the obstacles
and back, twice (16 m).
