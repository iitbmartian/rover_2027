# Rover hardware

The computers, boards, chips, buses, sensors and actuators, each with the source that states it. "unknown" marks
a fact still waiting for a source.

## Computers

| Computer | Role | Stated in |
|---|---|---|
| Jetson (model unknown) | runs the rover software, `linux/arm64` | [README](../../README.md), [Dockerfile.ci](../../docker/Dockerfile.ci) |
| Intel NUC (model unknown) | runs the rover software, `linux/amd64` | [README](../../README.md), [Dockerfile.ci](../../docker/Dockerfile.ci) |
| Raspberry Pi 5 | runs the CAN driver | [rover_can_bus](../../src/hardware/can_bus/rover_can_bus/README.md) |
| Development laptops | development, `linux/amd64` | [README](../../README.md) |

How the Jetson, the NUC and the Pi share the work and connect to each other: unknown.

## Microcontroller boards

| Board | Fact | Stated in |
|---|---|---|
| STM32 Black Pill, F401 and F411 | the STM32 boards | team knowledge |
| STM32 | wheels, wrist and link base, on the CAN bus | [firmware](../../firmware/README.md) |
| ESP32, classic, Arduino core | the ESP32 boards | team knowledge |
| ESP32 | biobox and others | [firmware](../../firmware/README.md) |
| ESP32, DOIT ESP32 DEVKIT V1 | the power box: battery and current sensing, DHT11, buzzers, BLE link to the Daly BMS, Wi-Fi to the Pi | [power_box_packet](power_box_packet.md); sketch in [power_box](../../firmware/esp32/power_box/README.md), written and not yet flashed |

Which board is an F401 and which an F411: unknown, except fr (F411, [boards.yaml](../../configs/can/boards.yaml)).
The firmware source is outside this repository today.

Which node drives which board, and which controller each one has: [actuators](actuators.md#controller-of-each-board).
The wheels, wrist and link base are STM32 Black Pill boards; the shoulder and elbow are ODrives; no board
in `configs/can/boards.yaml` is an ESP32.

## CAN controllers

The [F401](https://www.st.com/en/microcontrollers-microprocessors/stm32f401.html) and
[F411](https://www.st.com/en/microcontrollers-microprocessors/stm32f411.html) have no built-in CAN peripheral. A
board with either chip needs an external CAN controller to join the bus.

| Node on the bus | Controller | Crystal | Stated in |
|---|---|---|---|
| Raspberry Pi 5 | MCP2515 on SPI | unknown, read it off the chip's board | [configs/can](../../configs/README.md) |
| wheel boards | MCP2515 | the firmware assumes 8 MHz | [INTERFACE](../../src/hardware/rover_actuators/docs/INTERFACE.md) |
| wrist, link base | MCP2515 | the firmware's bit timing assumes 16 MHz | [INTERFACE](../../src/hardware/rover_actuators/docs/INTERFACE.md) |
| shoulder and elbow ODrives | unknown | unknown | |

CAN transceivers and bus termination: unknown.

## Buses and links

| Bus | Fact | Stated in |
|---|---|---|
| CAN `can0` | by default the drive bus (wheel boards), SocketCAN, 11 bit ids | [INTERFACE](../../src/hardware/rover_actuators/docs/INTERFACE.md) |
| CAN bit rate | 250 kbit/s today, 500 kbit/s target | [CAN](../can/README.md) |
| CAN `can1` | second MCP2515 on the Pi, by default the arm boards; `bus:` of a board moves it | [boards.yaml](../../configs/can/boards.yaml) |
| I2C | read errors counted by the wheel boards, with AS5600 and BNO055 status | [INTERFACE](../../src/hardware/rover_actuators/docs/INTERFACE.md) |
| Radio link to the base station | planned, with Zenoh transport; radio hardware unknown | [comms](../../src/hardware/comms/README.md) |

Node ids are in [configs/can](../../configs/README.md).

## Sensors

| Sensor | Where | Stated in |
|---|---|---|
| AS5600, 12 bit absolute angle | steering, wheel boards | [rover_motors.yaml](../../src/description/rover_description/config/rover_motors.yaml) |
| BNO055 gyro | steering rate, wheel boards | [INTERFACE](../../src/hardware/rover_actuators/docs/INTERFACE.md) |
| Quadrature counters (part unknown) | steering and drive, wheel boards | [INTERFACE](../../src/hardware/rover_actuators/docs/INTERFACE.md) |
| Counters and current readings (parts unknown) | wrist, link base | [configs](../../configs/README.md) |
| Motor current (part unknown) | steering and drive, wheel boards | [INTERFACE](../../src/hardware/rover_actuators/docs/INTERFACE.md) |
| Limit switches | wheels and link base | [INTERFACE](../../src/hardware/rover_actuators/docs/INTERFACE.md) |
| Chassis IMU | model unknown, driver planned | [rover_sensors](../../src/hardware/rover_sensors/README.md) |
| GPS | model unknown, driver planned | [rover_sensors](../../src/hardware/rover_sensors/README.md) |
| Cameras | models unknown, drivers planned | [cameras](../../src/hardware/cameras/README.md) |
| Lidar | model unknown | |

The simulator carries an IMU, a 16 ring 3D lidar and an RGB-D camera named `zed2i_front`
([rover_sensors.xacro](../../src/description/rover_description/urdf/rover_sensors.xacro)). These come from an
earlier rover model.

## Actuators

| Actuator | Detail | Stated in |
|---|---|---|
| Four drive motors | goBILDA 5303-2402-0188, Saturn planetary 188:1, 24 V, then a 2:1 gear stage to the wheel | [goBILDA page](https://www.gobilda.com/5303-series-saturn-planetary-gear-motor-188-1-ratio-24mm-length-8mm-rex-shaft-100-rpm-3-3-5v-encoder/), [spec sheet](https://www.gobilda.com/content/spec_sheets/5303-2402-0188_spec-sheet.pdf), 2:1 from the team |
| Four steering motors | Pro-Range PG36M555-19.2K, planetary 19.2:1, 24 V, ME-37 encoder 7 pulses per turn, then a 1:30 worm that does not back-drive | [robu.in page](https://robu.in/product/pro-range-planetary-gear-dc-motor), electronics and mechanics (2026-12-08) |
| Motor drivers | SmartElex 30D: PWM only, 20 to 30 A continuous, about 60 A peak, brakes at zero duty | electronics (2026-12-08) |
| Wrist, two motors | PWM and direction; models unknown | [configs](../../configs/README.md) |
| Link base, two motors | PWM and direction; models unknown | [configs](../../configs/README.md) |
| Shoulder and elbow, ODrive each | gear ratios 100 and 50; ODrive and motor models unknown | [configs](../../configs/README.md) |
| Biobox actuators | a 12 V LED and a 12 V Peltier, each on one channel of an HL-52S 2-channel relay module (active low), driven from ESP32-CAM GPIO 12 and 13; models unknown | [biobox](../../firmware/esp32/biobox/README.md) |

The motor constants in [rover_motors.yaml](../../src/description/rover_description/config/rover_motors.yaml) are
fitted to the makers' data: [motors](motors.md) shows the working and what is still estimated.

## Operator and power

| Item | Fact | Stated in |
|---|---|---|
| Joystick | Logitech F310, switch on X (XInput, read as an Xbox 360 pad) | [xbox.yaml](../../src/controls/teleop/rover_teleop/config/devices/xbox.yaml) |
| Hardware e-stop | unknown; the software has its own brake | [INTERFACE](../../src/hardware/rover_actuators/docs/INTERFACE.md) |
| Battery and power distribution | unknown | |

## Where the sources disagree

| Topic | One source | Another source |
|---|---|---|
| Onboard computer | Jetson and Intel NUC ([README](../../README.md)) | Raspberry Pi 5 ([rover_can_bus](../../src/hardware/can_bus/rover_can_bus/README.md)) |
| MCP2515 testing | measured on a test bus on the Pi 5 ([architecture overview](../can/rover_can_architecture.pdf)) | the chip is not yet measured ([rover_can_bus](../../src/hardware/can_bus/rover_can_bus/README.md)) |
| Link base node id | the firmware uses 9, the wrist's id | the configuration expects 8 ([configs/can](../../configs/README.md)) |
| Board crystals | wheel code: 8 MHz | other boards: 16 MHz ([INTERFACE](../../src/hardware/rover_actuators/docs/INTERFACE.md)) |
