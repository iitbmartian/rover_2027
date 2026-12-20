# Hardware

Official: <https://docs.odriverobotics.com/v/0.6.11/hardware/s1-datasheet.html> (with the pinout drawings) and
<https://docs.odriverobotics.com/v/0.6.11/manual/hardware-config.html>

## Ratings

| Quantity | Value |
|---|---|
| supply | 12 to 50.5 V, typically 16 to 48 V |
| motor current | 20 A in free air, 40 A on the heat spreader plate, 40 to 80 A peak depending on the supply voltage |
| usable part of the supply voltage | 78% |
| optional logic supply | 10 to 14 V, a hard limit; keeps CAN alive while the motor supply is off |
| 5 V outputs, together | 150 mA |
| 3.3 V output | 150 mA |
| protection | IP20 with the case |

**`DC+` and `DC-` do not tolerate reversed polarity, and a wrong connection can destroy the board. Check both with a
meter before connecting.**

## Power and regeneration

A joint that slows down or sinks feeds power back into the supply. Set these for the battery in use:

| Parameter | Set to |
|---|---|
| `config.dc_bus_overvoltage_trip_level` | a full battery plus about 2 V |
| `config.dc_bus_undervoltage_trip_level` | an empty battery minus about 2 V |
| `config.dc_max_positive_current` | the discharge rating, with margin for noise |
| `config.dc_max_negative_current` | the charge rating, as a negative number |

The S1 has an output for a brake resistor (`R+`, `R-`). Each S1 needs its own resistor: never share one. Enable it with
`config.brake_resistor0.resistance` in ohm and `config.brake_resistor0.enable = True`. With
`enable_dc_bus_voltage_feedback` it also takes the excess when the supply voltage rises. A ramp start below the normal
supply voltage heats the resistor all the time.

## Connectors

| Connector | Part | Mating housing |
|---|---|---|
| J16, J17: CAN, both the same, for a daisy chain | JST `SM04B-GHS-TB` | `GHR-04V-S` |
| J11: I/O header, 30 pins | JST `S30B-PUDSS-1` | `PUDP-30V-S` |
| J1: debug | JST `BM05B-GHS-TB` | `GHR-05V-S` |

Motor phases go to `A`, `B`, `C` in any order. Calibrate the encoder again after phases were swapped.

## CAN wiring

1. Wire `CANH` and `CANL` as one line with 120 ohm at both ends. With the power off a meter reads 60 ohm between them.
2. On an S1 at the end of the line, switch the DIP switch to `CAN 120R`.
3. **CAN on the S1 is not isolated.** Its signals refer to `DC-`. Connect the ground of the bus to `DC-` at the star
   point of the system. The `GND` pins of J16 and J17 only connect to each other.
4. Use a USB isolator between a laptop and a powered S1, as the ODrive kit guide does.

## Encoders

| Encoder | `EncoderId` | Notes |
|---|---|---|
| onboard, MA702 magnetic | `ONBOARD_ENCODER0` (13) | absolute within one turn; calibration survives a restart |
| incremental on ENC0 | `INC_ENCODER0` (1) | set `inc_encoder0.config.cpr`; without an index it needs calibration after each restart |
| Hall | `HALL_ENCODER0` (8) | 6 steps per pole pair; poor for position and slow motion |
| SPI absolute | `SPI_ENCODER0` (5) | chip select on GPIO 12 |
| RS485 absolute, such as AMT21 or OA1 | `RS485_ENCODER0` (10) | excludes an SPI encoder; beside the onboard encoder use `rs485_encoder_group1` with `RS485_ENCODER1` (11) |

- The onboard encoder needs a diametrically magnetised magnet on the shaft end, at least 4 mm wide and 2.5 mm thick,
  about 1 mm from the chip. `onboard_encoder0.get_field_strength()` should read 0.045 or more.
- `axis0.config.commutation_encoder` drives the motor and sits on its shaft. `axis0.config.load_encoder` gives the
  position, and can be a second encoder behind the gearbox.
- Changing `load_encoder` or `commutation_encoder` clears the offsets that belong to it.

## Pins

| GPIO | Use |
|---|---|
| 3, 9, 10 | incremental encoder A, B, index; 2.7 kohm pull-up to 5 V |
| 1, 2, 11 | Hall A, B, C group; 2.7 kohm pull-up to 5 V |
| 4 | motor thermistor |
| 5, 7, 8 | isolated inputs: power `V+ ISO` and `GND ISO`, and add an external pull resistor |
| 6 | isolated output |
| 12 | SPI chip select only |

Inputs take 5 V, except the isolated ones when their supply is 3.3 V.

## Temperature

The inverter limits its own current when hot. For the motor, wire its thermistor to `THERMISTOR+` and `THERMISTOR-`
and set `axis0.motor.motor_thermistor.config`: `r_ref`, `beta`, `temp_limit_lower`, `temp_limit_upper`, `enabled`.
Current falls from the lower limit to zero at the upper one, so a hot motor loses its holding torque gradually. 5
degrees above it the axis disarms.
