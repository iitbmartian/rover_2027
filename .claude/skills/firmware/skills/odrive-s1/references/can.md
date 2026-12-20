# CAN: CANSimple

Official: <https://docs.odriverobotics.com/v/0.6.11/manual/can-protocol.html> and
<https://docs.odriverobotics.com/v/0.6.11/guides/can-guide.html>

Standard 11 bit ids, `id = node_id << 5 | command`, little endian, floats in IEEE 754. Set reserved bytes to 0 when
sending and ignore them when receiving.

## Frames to the ODrive

| Command | Name | Bytes |
|---|---|---|
| `0x02` | Estop | none; disarms with `ESTOP_REQUESTED` |
| `0x07` | Set_Axis_State | 0: state uint32 |
| `0x0B` | Set_Controller_Mode | 0: control mode uint32, 4: input mode uint32 |
| `0x0C` | Set_Input_Pos | 0: position float32 turn, 4: velocity feed forward int16 x 0.001 turn/s, 6: torque feed forward int16 x 0.001 Nm |
| `0x0D` | Set_Input_Vel | 0: velocity float32 turn/s, 4: torque feed forward float32 Nm |
| `0x0E` | Set_Input_Torque | 0: torque float32 Nm |
| `0x0F` | Set_Limits | 0: velocity limit float32 turn/s, 4: current limit float32 A |
| `0x11` | Set_Traj_Vel_Limit | 0: float32 turn/s |
| `0x12` | Set_Traj_Accel_Limits | 0: acceleration float32, 4: deceleration float32, turn/s2 |
| `0x16` | Reboot | 0: 0 reboot, 1 save, 2 erase, 3 update mode; in `IDLE` only |
| `0x18` | Clear_Errors | 0: identify uint8, 1 blinks the LED |
| `0x19` | Set_Absolute_Position | 0: position float32 turn |
| `0x1A` | Set_Pos_Gain | 0: float32 |
| `0x1B` | Set_Vel_Gains | 0: gain float32, 4: integrator gain float32 |

The int16 velocity feed forward ends at 32.767 turn/s. `axis0.config.can.input_vel_scale` and `input_torque_scale`
change its step.

## Frames from the ODrive

| Command | Name | Bytes | Period by default |
|---|---|---|---|
| `0x01` | Heartbeat | 0: error uint32, 4: state uint8, 5: procedure result uint8, 6: trajectory done uint8 | 100 ms |
| `0x09` | Get_Encoder_Estimates | 0: position float32 turn, 4: velocity float32 turn/s | 10 ms |
| `0x03` | Get_Error | 0: active errors uint32, 4: disarm reason uint32 | off |
| `0x14` | Get_Iq | 0: setpoint float32 A, 4: measured float32 A | off |
| `0x15` | Get_Temperature | 0: inverter float32, 4: motor float32, degrees C | off |
| `0x17` | Get_Bus_Voltage_Current | 0: float32 V, 4: float32 A | off |
| `0x1C` | Get_Torques | 0: target float32 Nm, 4: estimate float32 Nm | off |
| `0x00` | Get_Version | 1 to 3: hardware, 4 to 6: firmware major, minor, revision | on request |

- **The heartbeat arrives with 8 bytes**, of which 7 carry data. A decoder that accepts one exact length has to expect 8.
- Its error field is `active_errors | disarm_reason`.
- The position is NaN when `absolute_setpoints` is on and the reference frame is not set yet.
- Periods are `axis0.config.can.<name>_msg_rate_ms`: `heartbeat`, `encoder`, `iq`, `error`, `temperature`,
  `bus_voltage`, `torques`. They are milliseconds, and 0 is off.
- A frame sent with the RTR bit asks for one answer at once.

## Bus load

A frame of 8 bytes has about 111 to 135 bits, near 0.25 ms at 500 kbit/s. One axis with the default periods sends 110
frames a second, close to 3% of the bus. Two axes and their commands at 50 Hz need about 8%. Set
`encoder_msg_rate_ms` to the rate the controls use.

## Node id

Each ODrive needs its own id, from 0 to 62. `0x3F` is the unaddressed state and the broadcast address. Set the id over
USB ([setup](setup.md)), or over CAN with the Address frame (`0x06`) and the serial number: ODrive's script
`can_enumerate.py` does this and blinks the LED of each device.

## Start an axis

1. Wait for a heartbeat. State 1 is `IDLE`, 8 is `CLOSED_LOOP_CONTROL`.
2. Send Clear_Errors when the error field is set and the cause is known.
3. Send Set_Controller_Mode.
4. In position mode, read the position and make it the first setpoint.
5. Send Set_Axis_State with 8.
6. Wait for a heartbeat with state 8 and error 0, then send setpoints. A refused request leaves the axis in state 1
   with the reason in the procedure result.

Keep watching the state. An axis that disarmed or rebooted reports 1, and may have lost the control mode that was sent
over CAN.

## Watchdog

```python
axis.config.watchdog_timeout = 0.5   # s
axis.config.enable_watchdog = True
```

When it expires, the axis goes to `IDLE` with `WATCHDOG_TIMER_EXPIRED`, and **a loaded joint falls**. Decide with the
person what each joint does on silence:

| Joint | Watchdog |
|---|---|
| held by its gearbox or a mechanical brake | on: silence ends in a safe stop |
| carried by the motor alone | on only with something that holds the joint, since expiry drops it; off means that the last velocity or position stays in force when the host dies |

Only setpoint frames and the entry into closed loop feed it. The host has to repeat the setpoint while the joint holds
still, several times within the timeout. A host that repeats a zero velocity frame only in velocity mode leaves the
watchdog unfed in position mode.

## Look at the bus

```bash
candump can1,0C1:7FF,0C9:7FF        # node 6: heartbeat and encoder estimates
cansend can1 0C7#01000000           # node 6 to IDLE
```

**`IDLE` switches the motor off and a loaded joint falls. Support it before the second command.**

## Any other parameter

Frames `0x04` (RxSdo) and `0x05` (TxSdo) read and write each parameter by a number from `flat_endpoints.json`. The
numbers differ between firmware versions: compare the version with Get_Version before a write.
