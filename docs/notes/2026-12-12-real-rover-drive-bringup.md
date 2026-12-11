# Real rover drive bring-up: findings of 12 Dec 2026

Personal notes, not committed. Read-only checks on the rover Pi (`freshie2@192.168.69.102`), nothing started, stopped or
flashed from the PC side. Plot: `~/rover_plots/br_clean_recording.png`. Bag: `~/bags/1212_020432_cleanbr` on the Pi.

## Summary

| # | Finding | Status |
|---|---|---|
| 1 | Two devices answered as **br** (CAN id `0x064` at 100 Hz, `0x066` at 17 Hz instead of 50 and 8). The measured steering angle flipped about 3.6 rad every 20 ms. | Cause: a code-upload mistake. Gone at 02:03, clean since. |
| 2 | **br drive speed reads exactly 0.000** for the whole recording while the setpoint swings between -5 and +5 rad/s. Drive effort sits at full 47% of the time. | **Open. Main cause of the maxed drive effort.** |
| 3 | **br steering chatters**: effort flips between -1 and +1 about 1.5 times a second (about 0.8 Hz), at full 16% of the time. The angle follows the setpoint on average (rms error 0.14 rad). | Open. Looks like a limit cycle from the gain plus about 100 ms of delay. The Pi runs old code (`6ebb338`) without the stable steering gains on `drive-testing`. |
| 4 | **fr, fl, bl send nothing** (no sensors, no replies, no stray IDs). The controller gives them zero effort by design. | Open. Check power, LEDs, CAN wires, boards left in bootloader. |
| 5 | Feedback dropouts: a 4.2 s gap in `joint_states` at 2.1 s, drive effort exactly 0 for 4 s. Pi load average 6 to 7 while recording. | Open. Do not record while testing. |
| 6 | No lookup or naming error found. Setpoints, efforts and each wheel's behaviour match per wheel. | Closed for br. |

## Why the effort goes to full

`u = kv*sp + ks*sign + kr*rate + kp*e + I + D`. The real drive gains are `kp 0.05, ki 0.3, ks 0`. With a drive setpoint of
2 to 5 rad/s the feedforward is about 0.6, plus the P term, plus the integral growing every tick while the measured speed
stays 0. The sum reaches 1.0 and the loop reports "saturated". Nothing is wrong in the PID; it never sees the wheel respond.

Two things can give a speed of 0.000 with duty applied:
1. The wheel does not turn (motor or driver without power, brake, nothing connected).
2. The wheel turns but the speed path is dead (encoder, `drive_counts_per_motor_rev` is `to_be_confirmed`, wiring).

The drive current frames are also invalid (-32768) on every wheel. Test with the wheel lifted: does br spin at duty?

## The double sender (found, now closed)

| Time | br `0x064` |
|---|---|
| 01:17, 01:22 | 50 Hz, one stream |
| about 01:25 | doubled (inferred from angle jumps) |
| 01:27 | 50 Hz, steady -2.86 rad |
| 01:32 to 02:01 | 98 to 100 Hz, two streams: one steady at -0.64 rad, one at +2.4 to +3.1 rad |
| 02:03 | 49.9 Hz, one stream, steady -0.14 rad |

The older recording (`~/bags/1212_000406_test4`, 20 minutes) had br at 50 Hz throughout, so the doubling came later. It
explains the angle square wave, the +-100 rad/s velocity spikes and the CAN receive drops (101,232 dropped). It does not
explain the maxed drive effort, which is in every recording (finding 2).

The -2.86 rad reading on br during the doubled phase was probably the second board, not a wrong zero: with one sender, br
reads about -0.1 to -0.35 at rest and tracks the setpoint.

## Still to confirm on the bench

- All of `configs/boards/*.yaml` `invert.*`, `steer_zero`, current offsets/scales and limit wiring are `to_be_confirmed`.
- Firmware `STEER_ZERO` per board: fr 2.644583, fl 0.48934, br -0.777728, bl 0 (BL has no calibration). Read each wheel's
  raw angle when straight and compare.
- CAN node ids and hashes: fr 1 `0xb76c`, fl 2 `0x9bb3`, br 3 `0x5476`, bl 4 `0x99f7`.
- Steering sign of br: duty leads the angle by about 100 ms with correlation +0.84, so the sign is right.

## Next steps

1. Lift the wheels. Check that br drive spins at duty and that a speed reading appears.
2. Bring fr, fl, bl back onto the bus, then repeat the recording.
3. Sync the Pi to the latest `drive-testing` (`PI=freshie2@192.168.69.102 tools/pi/sync.py`) for the stable steering gains.
4. Record only while testing, and keep the Pi load down.
