# Running the rover on the Raspberry Pi

How to set up the Pi, check the boards, drive, test one board and record, by hand.

**From the laptop, in one command:** [`rover up`](../rover_dashboard/README.md#the-whole-rover-from-the-laptop) does
sections 2, 5 and 7 from the dashboard.

| Step | When |
|---|---|
| [Safety first](#safety-first) | before every first test |
| [1. One-time setup](#1-one-time-setup) | a new Pi |
| [2. After every reboot](#2-after-every-reboot) | CAN is down |
| [3. Flash the boards](#3-flash-the-boards) | the firmware or `configs/` changed |
| [4. Check the boards](#4-check-the-boards) | before power goes to the motors |
| [5. Run the stack](#5-run-the-stack) | every run |
| [6. Drive](#6-drive) | every run |
| [7. Test one board](#7-test-one-board) | a new or repaired board |
| [8. Record and stop](#8-record-and-stop) | every run |
| [Troubleshooting](#troubleshooting) | something is wrong |
| [Where things are](#where-things-are) | changing these scripts |

## Safety first

- Lift all wheels off the ground for any first test.
- Keep a switch that cuts motor power within reach. **The brake is not a power cut**: with `brake_hold: true` the
  control loops keep driving the motors to hold the wheels while the brake is on.
- The real-rover gains come from datasheets and an assumed delay. They have **not** been tried on the rover
  ([where they come from](../../configs/mobility/targets/README.md)).
- Motor and sensor directions are not verified. A reversed one makes steering run away from its target.
- The wheel firmware ignores the AS5600 magnet status. A missing or badly placed magnet gives a believable but
  wrong steering angle.
- The F310 mapping has no hold-to-move button: a touched or drifting stick moves the rover.
- A drive motor that gets power while its speed reads 0 can burn. Stop at once.
- Motor current is not calibrated, so nothing in software limits it. Fit a fuse.

| Wheel | Node id | Motors | Sensors | Heartbeat, reply | Status | Firmware project | `CONFIG_HASH` |
|---|---|---|---|---|---|---|---|
| `fr` | 1 | `029` | `024` | `022`, `026` | `023` | `Blackpill_Wheel_Node_1_F401` | `0xb76c` |
| `fl` | 2 | `049` | `044` | `042`, `046` | `043` | `Blackpill_Wheel_Node_FL_F401` | `0x9bb3` |
| `br` | 3 | `069` | `064` | `062`, `066` | `063` | `Blackpill_Wheel_Node_BR_F401` | `0x5476` |
| `bl` | 4 | `089` | `084` | `082`, `086` | `083` | `Blackpill_Wheel_Node_BL_F401` | `0x99f7` |

## 1. One-time setup

From your laptop, copy the checkout to the Pi:

```bash
rover connect --setup pi                # the address, the user and the folder ~/rover_2027
rover sync pi --no-build                # copies the checkout
rover connect pi                        # a shell on the Pi, in that folder
```

On the Pi:

```bash
tools/rover setup                       # once, needs internet and sudo
source ~/.bashrc                        # puts rover on the PATH in this terminal
rover build                             # new terminals then source install/setup.bash
echo 'export ROS_DOMAIN_ID=10' >> ~/.bashrc
```

Later `rover sync pi` copies what changed and builds only the packages that need it:
[what sync does](../connect/README.md#what-sync-does). So that a plain `colcon build` on the Pi does the same, put this in its
`~/.colcon/defaults.yaml`:

```yaml
build:
  symlink-install: true
  cmake-args: [-DBUILD_TESTING=OFF]
  packages-skip: [rover_tests]
```

## 2. After every reboot

```bash
cd ~/rover_2027                         # rover build put install/setup.bash in ~/.bashrc
sudo $(ros2 pkg prefix rover_can_bus)/lib/rover_can_bus/setup_can.sh
ip -details link show can0 | grep -E "state|bitrate"      # UP, ERROR-ACTIVE, 500000
```

A bus with no board answering shows `ERROR-PASSIVE`.

## 3. Flash the boards

Build the project of the wheel (table above) from `firmware/stm32/` in STM32CubeIDE and flash it with motor power
off. Check `CONFIG_HASH` in its `Core/Inc/board_config.h`. A board with another hash is not ready and its speed and
angle are dropped. A change in `configs/` can change the expected hash; `rover can doctor` prints it.

## 4. Check the boards

Do this for **each wheel**, with motor power off.

```bash
candump can0,024:7FF,044:7FF,064:7FF,084:7FF     # sensors, 50 Hz from each board
cansend can0 062#0102                            # heartbeat to br; 066 answers, starting 0300
cansend can0 063#00                              # sensor status of br: AS5600, IMU, IMU ok, I2C errors
rover can doctor                                 # needs the stack running (section 5)
```

The heartbeat reply is: sum (2 bytes), state, protocol version, config hash (2 bytes, low first), last motor
sequence, overflows. State bits: 1 restarted, 2 left limit, 4 right limit, 8 steer cut, 16 filter fault,
32 motors timed out.

Then move each wheel by hand and watch `/hw/<w>/state` (section 5):

| Do | Expect |
|---|---|
| point the wheel straight | steering angle about 0 |
| turn left, then right | angle rises, then falls, with no jumps |
| spin forward, then backward | speed positive, then negative, never stuck at 0 |
| press each limit switch | the matching side shows pressed |

## 5. Run the stack

`rover stack` starts CAN, the board nodes and mobility for all four wheels. The brake starts
released, and only a person engages it: **the sticks move the rover as soon as the stack is up.** Start the stack on the
Pi and the joystick on the operator computer, with `export ROS_DOMAIN_ID=10` on both:

```bash
rover stack start input=none     # on the Pi; input=joy when the gamepad is on the Pi (the default)
rover stack start boards         # or loops: a part of the stack for the bench window (section 7)
rover stack start health         # battery, power box and computer readings alone; every start includes them
rover stack joy                  # on the operator computer: the F310 with the settings of the real rover
rover stack status               # also: watch, log, record [name], unrecord, stop
```

`rover stack` runs `tools/pi/rover.sh` of this checkout. To start parts of it from the laptop: [stack](../stack/README.md).

Or one terminal each:

```bash
rover launch can
rover ros2 launch rover_bringup hardware.launch.py boards:=fr,fl,br,bl
rover launch mobility domain:=real input:=joy
rover ros2 service call /safety/brake_request std_srvs/srv/SetBool "{data: true}"   # it starts released
```

```bash
ros2 topic echo /hw/fl/state --qos-reliability best_effort   # one topic per wheel
candump can0,029:7FF,049:7FF,069:7FF,089:7FF                          # drive, steer, sequence; 0 = stop
```

A wheel whose board is not healthy gets zero; the other wheels still drive.

## 6. Drive

```bash
rover ros2 service call /safety/brake_request std_srvs/srv/SetBool "{data: false}"   # release
rover ros2 service call /safety/brake_request std_srvs/srv/SetBool "{data: true}"    # stop
```

Logitech F310 (switch on X): **Start** brake and release, left stick drive and steer, **Back** next steering mode,
**RB** and **LB** speed up and down. The other controls move the arm.

Keyboard window, with `input:=none` for mobility so only one input drives:

```bash
ssh -Y <user>@<pi-address>
cd ~/rover_2027
ros2 launch rover_teleop teleop.launch.py input:=keyboard      # X brake, W S drive, A D steer, 1-4 mode
```

## 7. Test one board

Lift the wheel and unplug the other motors; for the arm, keep clear of it.

**The Bench runs any board by hand with one form**: `fl fr bl br wrist base shoulder elbow`. It is F3 of `rover panel`,
the Bench screen of the dashboard, and this window, on your computer in the Pi's domain (`export ROS_DOMAIN_ID=10`),
from this checkout with `install/setup.bash` sourced:

```bash
python3 tools/pi/bench_gui.py --pi <user>@<pi-address>        # --boards br,wrist  --max-duty 0.4 (wheels, at most 0.9)
```

| Boards | Start on the Pi | Boxes |
|---|---|---|
| wheels, duty | `rover stack start boards`: CAN and the board nodes | drive, steer (duty) and seconds |
| wheels, angle and speed | `rover stack start loops`: boards, `wheel_boards`, `wheel_controller` | angle (deg, + left) and speed (wheel rad/s, + forward), no seconds |
| wrist, base | `rover stack start boards`, with `can1` up | motor1, motor2 (duty) and seconds |
| shoulder, elbow | the same | speed (motor turn/s) and seconds |

- The boxes, limits, start values and readings to draw are in [configs/bench/boards.yaml](../../configs/bench/boards.yaml),
  per board class. A new board of a known class needs only its name there. The signs are not: they stay in
  `real_drive.yaml` (wheels) and `configs/arm/boards.yaml` (arm).
- Every board shows its readings and whether it is ready. A wheel also shows its heartbeat reply (config hash, state
  bits, last sequence, overflows), limit switches and motors frame. The ODrive boards report state and errors but no
  position, because the CAN configuration has no encoder frame for them.
- **Check sensors** (wheels) asks the board for its AS5600 magnet, IMU and I2C state. It runs `cansend` and `candump`
  on the Pi over SSH, because rover_can_bus carries only the frames of the wheel class. It needs `--pi` and an SSH key.
- A run stops after its seconds. A setpoint holds until **Stop**: a stopped wheel gets zero effort while another wheel
  still has a setpoint. Once the last one stops, the loops hold the wheels still (`stale_brake`). **STOP ALL**, Space or
  Escape stops every board. Only the brake cuts the effort with which the loops hold the wheels, and only a person
  engages it.
- Shoulder and elbow start in closed loop at zero speed, then turn. After the run they **hold** (zero speed, still in
  closed loop). The arm's signs, zeros and limits are not verified yet: start low, one motor at a time.
- In angle and speed the loops of `wheel_controller` drive the wheel, so release the brake first. Speed alone holds the
  angle measured when it is sent. The loops give a wheel with an unknown steering angle zero effort on both motors, so
  the Bench refuses it. The real-rover steering gains are still to be checked (Safety first): start with one wheel, lifted.
- The panel and the dashboard share one Bench while `rover up` runs on the same laptop and ROS domain: both may be open,
  each with its own mode and boards. A board that one of them runs is refused to the other until it stops.
- The seconds of a run count from when the board's node listens. A run that is cut short says why beside `running`.
- The heartbeat shown is the one the board's node judged (`hw/<board>/health`); `LOST` is more than 1 s without a reply.
- The Bench refuses a board that another node commands (`wheel_boards`, `arm_boards`), and setpoints while
  `swerve_kinematics` runs. On a lost link a wheel board stops its motors 200 ms after the last motors frame, and the
  loops hold the wheels still 0.3 s after the last setpoint.

**Window with sensors** (CAN and the board nodes running, mobility stopped, because both publish
`/hw/<wheel>/command`):

```bash
python3 tools/pi/wheel_gui.py br
```

Hold a button to run a motor, for at most 3 s. Start at power 0.10. Forward must read a positive speed, left must
raise the angle. It has no brake of its own once mobility is stopped.

**Drive motor only, no ROS** (stop the stack first):

```bash
rover stack stop
python3 tools/pi/spin.py br 100       # 10 % forward for 2 s; -100 backward
```

**Drive with some boards missing:** needs no setting. A wheel whose board is silent or not healthy gets no command from
`wheel_boards` and gives no feedback, and the other wheels still drive.

To keep the brake from holding the wheels with the motors on the bench, set `brake_hold: false` under
`wheel_boards` and `wheel_controller`.

## 8. Record and stop

```bash
rover stack record <name>    # every topic but the raw CAN frames, plus candump; rover stack unrecord closes it
candump -l can0                                               # every CAN frame, in this folder
df -h ~                                                       # a bag grows about 1 GB an hour
```

Close the bag with Ctrl+C (or `pkill -INT -f record_bag.py`) before powering off. If power was lost, rebuild its
index on a computer with `ros2 bag reindex <folder> sqlite3`. Stop the stack with `rover stack stop`.

## Troubleshooting

| Symptom | Cause and fix |
|---|---|
| no sensor frames from a board | its power, CAN connector or firmware |
| `ERROR-PASSIVE` on `can0` | nothing acknowledges: boards off, wiring or 120 ohm terminators |
| `none is being sent to it` | the board node (`<w>_board`) is not running, or its `accept_commands` is false |
| `config_hash ..., the launch has ...` | set `CONFIG_HASH` and reflash |
| all motor frames zero | brake on, or that board unhealthy or not ready |
| steering angle unknown or wrong | AS5600 magnet or wiring; steering zero |
| a launch ignores Ctrl+C when started in the background | `rover stack stop` |
| Pi over 80 C or under-voltage | add cooling, use a 5 V 5 A supply |
| Pi unreachable over SSH | `hostname -I` on the Pi; put both on the same network |

## Where things are

| For | Open | Runs on |
|---|---|---|
| starting, stopping and recording the stack | `rover.sh` | Pi |
| CAN at every boot | `install_can_service.sh` | Pi, once |
| one drive motor without ROS | `spin.py` | Pi |
| one wheel board without ROS, in a window | `can_wheel_gui.py` | Pi |
| one wheel with its sensors, in a window | `wheel_gui.py` | Pi |
| recording a bag | `record_bag.py` | Pi |
| the server of the dashboard | `rover_up.py`, `up/` | laptop |
| the Bench window, and the Bench of every screen | `bench_gui.py`, `bench/`, `up/bench_session.py` | laptop |
| copying the checkout: `rover sync` | `sync.py` | laptop |

## Tests

```bash
python3 -m pytest src/tests/tools/tests/test_bench_*.py src/tests/tools/tests/test_up_*.py
```
