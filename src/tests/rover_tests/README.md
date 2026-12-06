# rover_tests

Builds and runs the tests of every package.

`src/tests` mirrors `src`: the tests of `src/<group>/<package>` are in `src/tests/<group>/<package>`. The helpers
the tests share are in `../rover_test_utils`. The packages of `src/autonomy/rover_localisation` keep their suites
in `src/tests/autonomy/<package>`, their simulator tests are in `localisation_testing/sim` next to them.

It also holds the simulator checks: `rover_tests/stability_test.py` drives the rover through every steering
mode of the drive stack and checks shaking, tracking, motion and the suspension, and `rover_tests/measure_rover.py` measures one
manoeuvre. Measurements and their history are in `docs/rover_gazebo_verification.md`.

```bash
ros2 run rover_tests stability_test.py --suite flat      # against a running simulator
ros2 run rover_tests run_stability_suite.sh              # starts one per world and runs the suite
ros2 run rover_tests autonomy_check.py                   # against a running pipeline: drives to one goal
ros2 run rover_tests scripted_drive.py                   # against the drive stack with publish_odom:=true
ros2 run rover_tests check_wheel_feedback.py             # against the drive stack
```

## Run

```bash
./rover test                  # everything
./rover test rover_msgs       # one package
```

Every test file carries a layer marker: `unit`, `ros`, `rostest` or `sim`. `sim` tests need a simulator, run only
with `./rover test --layer sim`, and CI does not run them.

## Adding tests for a package

`./rover new` creates the suite with the package. For an existing package make the folder
`src/tests/<group>/<package>/`, add the package to the `test_depend` lines of `package.xml`, and run
`./rover check` to see what the package's contents require.

## Estimation check

`ros2 run rover_tests estimation_check.py [seconds]` judges `imu/data` and `odometry/filtered` against the ground
truth `odom` while the rover drives, in Gazebo or in Unity with `estimation:=true`.
