# configs/mobility/targets

The settings of one target on top of the shared files in the folder above. Present: `real_drive.yaml`, the real rover.

## The real rover's gains: where they come from, and what to recalculate

The loop gains are duty per rad (steering) and duty per rad/s (drive). They follow the motors, so they are only as good as
the motor data behind them. **The numbers below are from datasheets and from an assumed feedback delay. None of them has been
checked on the rover. Please recalculate them with measured values, and check the gains on the rover before relying on them.**

| Part | Data | Gives |
|---|---|---|
| Drive motor, goBILDA 5303-2402-0188 (188:1, then a 2:1 stage) | [page](https://www.gobilda.com/5303-series-saturn-planetary-gear-motor-188-1-ratio-24mm-length-8mm-rex-shaft-100-rpm-3-3-5v-encoder/), [spec sheet](https://www.gobilda.com/content/spec_sheets/5303-2402-0188_spec-sheet.pdf) | no load speed 5.3 rad/s at the wheel, so `kv` 0.19; stall 60 A at 24 V, so 0.4 ohm |
| Steering motor, Pro-Range PG36M555-19.2K, then a 1:30 worm | [page](https://robu.in/product/pro-range-planetary-gear-dc-motor) (variant PG36M555-19.2K; it refuses automated fetches) | 468 rpm at 24 V, so 1.63 rad/s of steering with no load and `kr` 0.61; rated 2.5 A, 0.726 N m |
| Feedback chain | 20 Hz wheel data and a 0.1 s speed window (an assumption, not measured) | about 100 ms of loop delay |

The working, with the estimates marked, is in [docs/hardware/motors.md](../../../docs/hardware/motors.md).

**The steering gains** (`loops.yaml`, repeated in `real_drive.yaml` so the real target keeps them whatever the base file says): `kp` 2.5, `ki` 0.8, `kd` 0.05, deadzone 5 deg (0.0873 rad, `real_drive.yaml` only). The
earlier base values of `loops.yaml` (`kp` 14.7, `ki` 4.9, `kd` 0.49) kept the loop bandwidth of the old simulated motor, which is right without
delay and **unstable on this chain from about 50 ms**. On the model (steering speed 1.63 rad/s per unit duty, a lag of
0.03 s), the peak sensitivity Ms is 1.5 or below when the gains are good and 2 or below when they are acceptable:

| Steering gains | 80 ms | 100 ms | 150 ms |
|---|---|---|---|
| `kp` 14.7, `ki` 4.9, `kd` 0.49 (earlier `loops.yaml`) | unstable | unstable | unstable |
| `kp` 3.0, `ki` 1.0, `kd` 0.1 | 1.56 | 1.73 | 2.35 |
| `kp` 2.5, `ki` 0.8, `kd` 0.05 (`loops.yaml` and this file) | 1.47 | 1.60 | 2.05 |

A rule from those numbers: keep `kp` times the steering speed per duty times the delay at or below about 0.4
(2.5 x 1.63 x 0.1 = 0.41, Ms 1.6). The drive gains here (`kp` 0.05, `ki` 0.3) are stable on the model (Ms 1.3 on a stand,
1.2 on the ground at 100 ms); the base drive gains (`kp` 0.3, `ki` 1.0) are not on this chain.

### Recalculate, then check on the rover

1. **Measure the real loop delay** of steering and of the drive: a small step on the bench, setpoint to the first move of the
   feedback, or the feedback jitter (p95) with the auto tuner's `apply: false`. Replace the 100 ms.
2. **Measure the steering motor**: winding resistance, stall current at 24 V, speed per unit duty with no load and with the
   wheel on the ground. Replace 1.63 rad/s and the 1.9 ohm estimate.
3. **Recompute the gains** with the rule above, or on the model: `LoopMargins.peak_sensitivity` in
   `rover_drive_control/tuning/checks/loop_margins.py`, and `src/tests/tools/drive_harness/tuner_batch.py` for a batch of
   plants. Keep Ms at or below 1.6 at your measured delay and at 1.5 times it.
4. **Check on the rover**, wheels off the ground, a power switch for the motors in reach (the e-stop holds the wheels with the
   loops and is not a power cut), and a 3 A current limit on the steering motor if you have one:
   - a 0.1 rad step: it settles in two swings or fewer, with no buzzing at standstill;
   - the full range slowly, then at the speed limit: no overshoot past the 5 deg deadzone, no hunting while parked;
   - a drive step to 1 rad/s and back: the speed follows with no ringing.
   Stop at the first sign of hunting.
5. Only then raise a gain, one at a time, and write what you measured here.

The warning on this, with the current the steering motor drew in the model, is in section 0 of
[drive_parameters](../../../docs/hardware/drive_parameters.md).
