# localisation_testing

Compares the performance of the localisation filters. The cases, the setups and the results are in
[`../LOCALISATION.md`](../LOCALISATION.md).

Simulator and performance tests of localisation go in `sim/` here. Unit, node and launch tests go in
`src/tests/autonomy/<package>`.

## Run

```bash
./rover build
./rover test --layer sim localisation_testing                          # all 12 cases, headless
ros2 run localisation_testing compare_in_sim.py --world empty_world --setup wheels_imu_gps
ros2 run localisation_testing compare_filters.py clean                 # without a simulator
```

Run with no other simulator or rover node in the same ROS domain.
