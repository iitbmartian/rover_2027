# Rover hardware

The computers, boards, chips, buses, sensors and actuators, each with the source that states it. "unknown" marks
a fact still waiting for a source. Most hardware behaviour is untested: the package READMEs list what.

## Computers

| Computer | Role | Stated in |
|---|---|---|
| Jetson (model unknown) | runs the rover software, `linux/arm64` | [README](../../README.md), [Dockerfile.ci](../../docker/Dockerfile.ci) |
| Intel NUC (model unknown) | runs the rover software, `linux/amd64` | [README](../../README.md), [Dockerfile.ci](../../docker/Dockerfile.ci) |
| Raspberry Pi 5 | runs the CAN driver | [rover_can](../../src/hardware/bus/rover_can/README.md) |
| Development laptops | development, `linux/amd64` | [README](../../README.md) |

How the Jetson, the NUC and the Pi share the work and connect to each other: unknown.

## Microcontroller boards

| Board | Fact | Stated in |
|---|---|---|
| STM32 Black Pill, F401 and F411 | the STM32 boards | team knowledge |
| STM32 | wheels, wrist, link base and gripper, on the CAN bus | [firmware](../../firmware/README.md) |
| ESP32, classic, Arduino core | the ESP32 boards | team knowledge |
| ESP32 | biobox and others | [firmware](../../firmware/README.md) |

Which board is an F401 and which an F411: unknown. The firmware source is outside this repository today.

## CAN controllers

The [F401](https://www.st.com/en/microcontrollers-microprocessors/stm32f401.html) and
[F411](https://www.st.com/en/microcontrollers-microprocessors/stm32f411.html) have no built-in CAN peripheral. A
board with either chip needs an external CAN controller to join the bus.

| Node on the bus | Controller | Crystal | Stated in |
|---|---|---|---|
| Raspberry Pi 5 | MCP2515 on SPI | unknown, read it off the chip's board | [can_bus.yaml](../../src/hardware/bus/rover_can/config/can_bus.yaml) |
| wheel boards | MCP2515 | the firmware assumes 8 MHz | [INTERFACE](../../src/hardware/drive/rover_actuators/docs/INTERFACE.md) |
| wrist, link base, gripper | MCP2515 | the firmware's bit timing assumes 16 MHz | [INTERFACE](../../src/hardware/drive/rover_actuators/docs/INTERFACE.md) |
| shoulder and elbow ODrives | unknown | unknown | |

CAN transceivers and bus termination: unknown.

## Buses and links

| Bus | Fact | Stated in |
|---|---|---|
| CAN `can0` | the rover bus, SocketCAN, 11 bit ids | [INTERFACE](../../src/hardware/drive/rover_actuators/docs/INTERFACE.md) |
| CAN bit rate | 250 kbit/s today, 500 kbit/s target | [CAN](../can/README.md) |
| CAN `can1` | second MCP2515 on the Pi, wired for tests | [design document](../can/rover_can_architecture.tex) |
| I2C | read errors counted by the wheel boards, with AS5600 and BNO055 status | [INTERFACE](../../src/hardware/drive/rover_actuators/docs/INTERFACE.md) |
| Radio link to the base station | planned, with Zenoh transport; radio hardware unknown | [comms](../../src/hardware/comms/README.md) |

Node ids are in [can_bus.yaml](../../src/hardware/bus/rover_can/config/can_bus.yaml).

## Sensors

| Sensor | Where | Stated in |
|---|---|---|
| AS5600, 12 bit absolute angle | steering, wheel boards | [rover_motors.yaml](../../src/interfaces/rover_description/config/rover_motors.yaml) |
| BNO055 gyro | steering rate, wheel boards | [wheels.yaml](../../src/hardware/drive/rover_sensors/config/wheels.yaml) |
| Quadrature counters (part unknown) | steering and drive, wheel boards | [wheels.yaml](../../src/hardware/drive/rover_sensors/config/wheels.yaml) |
| Counters and current readings (parts unknown) | wrist, link base, gripper | [arm.yaml](../../src/hardware/drive/rover_sensors/config/arm.yaml) |
| Motor current (part unknown) | steering and drive, wheel boards | [wheels.yaml](../../src/hardware/drive/rover_sensors/config/wheels.yaml) |
| Limit switches | wheels and link base | [INTERFACE](../../src/hardware/drive/rover_actuators/docs/INTERFACE.md) |
| Chassis IMU | model unknown, driver planned | [rover_sensors](../../src/hardware/drive/rover_sensors/README.md) |
| GPS | model unknown, driver planned | [rover_sensors](../../src/hardware/drive/rover_sensors/README.md) |
| Cameras | models unknown, drivers planned | [cameras](../../src/hardware/cameras/README.md) |
| Lidar | model unknown | |

The simulator carries an IMU, a 16 ring 3D lidar and an RGB-D camera named `zed2i_front`
([rover_sensors.xacro](../../src/interfaces/rover_description/urdf/rover_sensors.xacro)). These come from an
earlier rover model.

## Actuators

| Actuator | Detail | Stated in |
|---|---|---|
| Four drive and four steering motors | PWM and direction from the wheel boards; motor and driver models unknown | [INTERFACE](../../src/hardware/drive/rover_actuators/docs/INTERFACE.md) |
| Wrist, two motors | PWM and direction; models unknown | [arm.yaml](../../src/hardware/drive/rover_actuators/config/arm.yaml) |
| Link base, two motors | PWM and direction; models unknown | [arm.yaml](../../src/hardware/drive/rover_actuators/config/arm.yaml) |
| Gripper N20 motor and one servo | servo pulse 1000 to 2000 us, model unknown | [arm.yaml](../../src/hardware/drive/rover_actuators/config/arm.yaml) |
| Shoulder and elbow, ODrive each | gear ratios 100 and 50; ODrive and motor models unknown | [arm.yaml](../../src/hardware/drive/rover_actuators/config/arm.yaml) |
| Biobox actuators | unknown | |

Drive and steering gear ratios, motor constants and the 24 V bus voltage are guesses until measured
([rover_motors.yaml](../../src/interfaces/rover_description/config/rover_motors.yaml)).

## Operator and power

| Item | Fact | Stated in |
|---|---|---|
| Joystick | Xbox style assumed, unconfirmed on the real pad | [teleop.yaml](../../src/controls/mobility/rover_drive_control/config/teleop.yaml) |
| Hardware e-stop | unknown; the software has its own e-stop | [INTERFACE](../../src/hardware/drive/rover_actuators/docs/INTERFACE.md) |
| Battery and power distribution | unknown | |

## Where the sources disagree

| Topic | One source | Another source |
|---|---|---|
| Onboard computer | Jetson and Intel NUC ([README](../../README.md)) | Raspberry Pi 5 ([rover_can](../../src/hardware/bus/rover_can/README.md)) |
| MCP2515 testing | measured on a test bus on the Pi 5 ([design document](../can/rover_can_architecture.tex)) | the chip is untested on hardware ([rover_can](../../src/hardware/bus/rover_can/README.md)) |
| Link base node id | the firmware uses 9, the wrist's id | the configuration expects 8 ([can_bus.yaml](../../src/hardware/bus/rover_can/config/can_bus.yaml)) |
| Board crystals | wheel code: 8 MHz | other boards: 16 MHz ([INTERFACE](../../src/hardware/drive/rover_actuators/docs/INTERFACE.md)) |
