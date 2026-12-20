# Setup over USB

Official: <https://docs.odriverobotics.com/v/0.6.11/guides/python-package.html> and
<https://docs.odriverobotics.com/v/0.6.11/interfaces/odrivetool.html>

The web GUI (<https://gui.odriverobotics.com>, Chrome or Edge) is the easiest first setup. Export its commands from the
Configuration tab and keep them as a script.

## Install

```bash
python3 -m venv ~/odrive_venv --system-site-packages    # Ubuntu 24.04 blocks pip outside a venv
~/odrive_venv/bin/pip install odrive==0.6.11.post1 matplotlib
~/odrive_venv/bin/odrivetool                            # a Python shell with odrv0
```

Linux needs the udev rules of ODrive Robotics once, or the device opens only as root. Download them from
<https://cdn.odriverobotics.com/files/odrive-udev-rules.rules>, read the file, put it at
`/etc/udev/rules.d/91-odrive.rules`, then run `sudo udevadm control --reload-rules && sudo udevadm trigger`.

## Find a device

```python
import odrive

odrv0 = odrive.find_sync(serial_number="<serial>", timeout=10)   # without a serial: the first one found
```

Name the serial number when two axes are connected, so the settings of one joint never reach the other. A device is
held by one process: close the GUI and `odrivetool` first. `find_async` gives the same objects for `asyncio`, where a
property is read with `await p.read()` and set with `await p.write(x)`. Async objects belong to one thread.

## Configure

The numbers are placeholders: take them from the motor and supply in hand.

```python
from odrive.enums import ControlMode, EncoderId, InputMode, MotorType

axis = odrv0.axis0
odrv0.config.dc_bus_overvoltage_trip_level = 28.0    # V
odrv0.config.dc_bus_undervoltage_trip_level = 20.0   # V
odrv0.config.dc_max_negative_current = -5.0          # A
axis.config.motor.motor_type = MotorType.PMSM_CURRENT_CONTROL
axis.config.motor.pole_pairs = 20                    # magnets / 2
axis.config.motor.torque_constant = 8.27 / 100       # Nm/A = 8.27 / KV
axis.config.motor.current_soft_max = 10.0            # A, the controller stays below it
axis.config.motor.current_hard_max = 16.0            # A, above it the axis disarms
axis.config.motor.calibration_current = 5.0          # A
axis.config.load_encoder = EncoderId.ONBOARD_ENCODER0
axis.config.commutation_encoder = EncoderId.ONBOARD_ENCODER0
axis.controller.config.vel_limit = 2.0               # turn/s of the motor
axis.controller.config.control_mode = ControlMode.VELOCITY_CONTROL
axis.controller.config.input_mode = InputMode.PASSTHROUGH
axis.config.can.node_id = 6                          # configs/can/boards.yaml
odrv0.can.config.baud_rate = 500000                  # fixed rate: a known start time
```

With `baud_rate` 0 (the default from 0.6.11) the ODrive listens until it has recognised the rate, and it stays silent
until then.

## Calibrate

**The motor turns both ways by itself. A joint that moves during it can crush a hand. Take the load off first: the
encoder calibration is wrong when gravity pulls on the motor.**

```python
from odrive.enums import AxisState
from odrive.utils import dump_errors, run_state

run_state(axis, AxisState.MOTOR_CALIBRATION)          # measures resistance and inductance
run_state(axis, AxisState.ENCODER_OFFSET_CALIBRATION) # turns slowly one way and back
dump_errors(odrv0)
```

`run_state` raises `DeviceStateException` when a step fails. `axis.procedure_result` names the reason
([debugging](debugging.md)). Run the encoder calibration again after the motor, magnet or encoder was taken apart.

## Save

Save in `IDLE`. The device can reboot and drop the link, so catch the exception and find it again:

```python
from odrive import DeviceLostException

try:
    odrv0.save_configuration()
except DeviceLostException:
    pass
odrv0 = odrive.find_sync(serial_number="<serial>", timeout=10)
```

Read one changed value back afterwards. Settings that were not saved are gone after power-off.

## Back up

```bash
odrivetool backup-config shoulder.json     # with one device connected, or --serial-number <serial>
odrivetool restore-config shoulder.json
```

The restore leaves out the encoder offset, so calibrate the encoder afterwards. Restore to the same firmware version:
names and defaults change between versions.

## Run an axis by hand

```python
import time
from odrive.enums import AxisState
from odrive.utils import dump_errors, request_state

axis.controller.input_vel = 0.0
request_state(axis, AxisState.CLOSED_LOOP_CONTROL)
try:
    end = time.monotonic() + 2.0
    while time.monotonic() < end and axis.current_state == AxisState.CLOSED_LOOP_CONTROL:
        axis.controller.input_vel = 0.2     # turn/s of the motor
        axis.watchdog_feed()
        time.sleep(0.05)
finally:
    axis.controller.input_vel = 0.0         # holds at zero speed; IDLE would let the joint drop
dump_errors(odrv0)
```

Over USB only `watchdog_feed()` feeds the watchdog. Check `current_state` in every loop: an axis that disarmed ignores
setpoints without raising anything. Plot with `start_liveplotter([axis._pos_estimate_property])`.
