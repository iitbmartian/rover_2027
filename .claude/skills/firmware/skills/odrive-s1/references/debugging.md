# Debugging

Official: <https://docs.odriverobotics.com/v/0.6.11/troubleshooting/troubleshooting.html> and
<https://docs.odriverobotics.com/v/0.6.11/fibre_types/com_odriverobotics_ODrive.html>

## Read the state

```python
from odrive.utils import dump_errors

dump_errors(odrv0)              # active errors, disarm reason and procedure result in words
odrv0.axis0.current_state       # 1 idle, 8 closed loop
odrv0.clear_errors()            # after the cause is known
```

| Field | Holds | Clears |
|---|---|---|
| `active_errors` | what is wrong now; blocks the start | by itself, when the cause is gone |
| `disarm_reason` | why the motor switched off last | `clear_errors()` |
| `procedure_result` | result of the last state, such as a calibration | `clear_errors()`, or the next state |

LED: blue is idle, green is running, red is an error.

## Error bits

| Bits | Name | Usual cause |
|---|---|---|
| `0x00000001` | `INITIALIZING` | still starting |
| `0x00000008` | `MISSING_ESTIMATE` | encoder not calibrated or disconnected, or position control before the zero is set |
| `0x00000010` | `BAD_CONFIG` | motor not calibrated, or a brake resistor enabled without a value |
| `0x00000020` | `DRV_FAULT` | gate driver; hardware damage when it repeats |
| `0x00000040` | `MISSING_INPUT` | no setpoint was given |
| `0x00000100` | `DC_BUS_OVER_VOLTAGE` | braking energy: brake resistor missing or wrong |
| `0x00000200` | `DC_BUS_UNDER_VOLTAGE` | weak battery, thin wires, current limit too high |
| `0x00000400` | `DC_BUS_OVER_CURRENT` | above `dc_max_positive_current` |
| `0x00000800` | `DC_BUS_OVER_REGEN_CURRENT` | beyond `dc_max_negative_current` |
| `0x00001000` | `CURRENT_LIMIT_VIOLATION` | soft and hard limit too close, or a wrong motor calibration |
| `0x00002000`, `0x00004000` | `MOTOR_OVER_TEMP`, `INVERTER_OVER_TEMP` | load held too long, poor cooling |
| `0x00008000` | `VELOCITY_LIMIT_VIOLATION` | faster than `vel_limit` times its tolerance |
| `0x01000000` | `WATCHDOG_TIMER_EXPIRED` | no setpoint within `watchdog_timeout` |
| `0x02000000` | `ESTOP_REQUESTED` | an Estop frame or an end switch |
| `0x04000000` | `SPINOUT_DETECTED` | slipped magnet or encoder, or calibrated under load |
| `0x08000000` | `BRAKE_RESISTOR_DISARMED` | another fault switched the resistor off: fix it and clear |
| `0x10000000` | `THERMISTOR_DISCONNECTED` | thermistor enabled and not wired |
| `0x40000000` | `CALIBRATION_ERROR` | see the procedure result |

Several bits can be set at once. `ODriveError(value)` of `odrive.enums` names them.

## Procedure results

| Value | Name | Meaning |
|---|---|---|
| 0 | `SUCCESS` | the last procedure finished |
| 1 | `BUSY` | running; from firmware 0.6.11 also all the time in closed loop |
| 2 | `CANCELLED` | stopped by the user |
| 3 | `DISARMED` | a fault: read `disarm_reason` |
| 4 | `NO_RESPONSE` | encoder silent or set up wrong |
| 5 | `POLE_PAIR_CPR_MISMATCH` | `pole_pairs` or `cpr` is wrong |
| 6, 7 | `PHASE_RESISTANCE_OUT_OF_RANGE`, `PHASE_INDUCTANCE_OUT_OF_RANGE` | phase wire loose, or the calibration voltage is out of range |
| 8 | `UNBALANCED_PHASES` | one phase badly connected |
| 12 | `HOMING_WITHOUT_ENDSTOP` | `min_endstop` is not enabled |
| 14 | `NOT_CALIBRATED` | closed loop was asked for before the calibrations |
| 15 | `NOT_CONVERGING` | the motor hardly moved during calibration: loaded, or too little current |

## Symptoms

| Symptom | Look at |
|---|---|
| nothing on CAN | `node_id` still `0x3F`; bit rate; 60 ohm between CANH and CANL; bus ground to `DC-` |
| silent on CAN after a bus fault | with automatic bit rate the ODrive listens again after bus-off and needs traffic: set `baud_rate` |
| heartbeats arrive and the host ignores them | the host expects another length than 8 bytes, or another node id |
| closed loop is on and the host says not ready | the host wants procedure result 0, and reads `BUSY` |
| heartbeat shows an error in a healthy axis | an old `disarm_reason`: send Clear_Errors |
| an axis drops out while the arm rests | the watchdog: no setpoints while still |
| position is NaN | `absolute_setpoints` is on and the zero is not set |
| the angle is off by whole motor turns after a restart | the number of turns is lost at power-off ([zero](control.md#zero-of-the-joint)) |
| hums or shakes at rest | `vel_gain` too high |
| weak and hot at rest | slipped encoder or magnet: calibrate again |
| `AttributeError` in Python | package and firmware have different versions |
| `Could not claim interface` | the GUI or another `odrivetool` holds the device |
| USB drops out when the motor runs | ground loop or noise: use a USB isolator and keep the cable away from the phases |
