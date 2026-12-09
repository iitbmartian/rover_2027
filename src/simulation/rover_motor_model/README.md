# rover_motor_model

The simulated motor and joint of a drive wheel or steering joint. It is a Python library. The Gazebo and fake adapters
turn an effort `u` (PWM duty, -1 to 1) into joint torque with it, so a simulated joint behaves like a voltage driven
motor with inertia and friction. Only the simulators and fakes use it, so it sits in `simulation` and no other group
depends on it.

| To change | Look in |
|---|---|
| the torque of a motor at a duty and speed, and its back EMF damping | `rover_motor_model/motor_model.py` (`MotorModel`) |
| a joint with inertia, viscous and dry friction and end stops | `rover_motor_model/joint_plant.py` (`JointPlant`) |
| the motor and joint numbers and their defaults | `rover_motor_model/motor_settings.py` (`MotorParams`, `PlantParams`, `DRIVE_MOTOR`, `STEER_MOTOR`) |
| a node's parameters laid over those defaults | `rover_motor_model/motor_parameters.py` (`MotorParameters`) |

The defaults come from `rover_description/config/rover_motors.yaml` through `RoverValues.motors()` of `rover_node_kit`.
The motor numbers stay guesses until someone measures the real motors.

## Used by

| Package | Uses |
|---|---|
| `rover_gazebo` | `MotorModel` and the settings in `gazebo_drive_node.py` and `joint_torques.py`; `sim.launch.py` of `rover_bringup` |
| `rover_fakes` | `JointPlant` and `MotorParameters` in `mock_adapter_node.py` and `wheel_board.py` |

## Run

```python
from rover_motor_model.joint_plant import JointPlant
from rover_motor_model.motor_settings import DRIVE_MOTOR, DRIVE_PLANT

joint = JointPlant(DRIVE_MOTOR, DRIVE_PLANT)
joint.step(0.5, 0.01)    # duty 0.5 for 10 ms
speed = joint.vel        # rad/s
```

```bash
rover build rover_motor_model
rover test rover_motor_model
```

## Test

Suite: `src/tests/unit/simulation/rover_motor_model` (`test_plant_model.py` for torque, friction and end stops,
`test_motor_parameters.py` for the parameter overrides and their range checks).

## History

These four modules were `motor/` of `rover_drive_adapter`, now `rover_drive_adapter_kit`. The old paths are gone, so
every import comes from this package.
The plant settings `drive_plant` and `steer_plant` are in `config/joint_plants.yaml` of this package; they left `rover_motors.yaml` of `rover_description` and no real adapter reads them.
