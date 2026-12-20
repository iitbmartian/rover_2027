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
  ([where they come from](../../configs/mobility/parameters/README.md)).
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
rover sync pi --direct --no-build       # copies the checkout
rover connect pi                        # a shell on the Pi, in that folder
```

On the Pi:

```bash
tools/rover setup                       # once, needs internet and sudo
source ~/.bashrc                        # puts rover on the PATH in this terminal
rover build                             # new terminals then source install/setup.bash
echo 'export ROS_DOMAIN_ID=10' >> ~/.bashrc
```

Later `rover sync` copies what changed and builds only the packages that need it:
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
rover stack start boards         # or loops: a part of the stack, for a test of one board (section 7)
rover stack start health         # battery, power box and computer readings alone; every start includes them
rover stack joy                  # on the operator computer: the F310 with the settings of the real rover
rover stack status               # also: watch, log, record [name], unrecord, stop
```

`rover stack` runs `tools/pi/rover.sh` of this checkout, which also has `brake` (engages it) and `restart-can`. To start
parts of it from the laptop: [stack](../stack/README.md).

Or one terminal each:

```bash
rover launch hardware boards:=fr,fl,br,bl    # the buses of those boards, the board nodes, the Bench, wheel_joints
rover launch teleop input:=joy       # the brake and the joystick; input:=none is the brake alone
rover launch mobility
rover ros2 service call /safety/brake_request std_srvs/srv/SetBool "{data: true}"   # it starts released
```

```bash
ros2 topic echo /hw/fl/state --qos-reliability best_effort   # one topic per wheel
candump can0,029:7FF,049:7FF,069:7FF,089:7FF                          # drive, steer, sequence; 0 = stop
```

A wheel whose board is not healthy gets zero; the other wheels still drive.

Check that the stack works:

```bash
rover can doctor                                              # PASS, WARN or FAIL per check, with a fix
ros2 topic echo hw/fr/health --once                           # ready, or the reason
ros2 topic hz mobility/joint_states                           # present only while all four steering joints are fine
ros2 topic echo mobility/joint_health --once --field status   # top row `joint_states`, a row and a reason per joint
ros2 topic echo mobility/state --once                         # `running`, or the reason the drive stands still
```

The reasons and what to do about each are in [rover_joints](../../src/hardware/joints/rover_joints/README.md#troubleshooting)
and [rover_drive_control](../../src/controls/mobility/rover_drive_control/README.md#troubleshooting).

## 6. Drive

```bash
rover ros2 service call /safety/brake_request std_srvs/srv/SetBool "{data: false}"   # release
rover ros2 service call /safety/brake_request std_srvs/srv/SetBool "{data: true}"    # stop
```

Logitech F310 (switch on X): **Start** brake and release, left stick drive and steer, **Back** next steering mode,
**RB** and **LB** unused. The other controls move the arm ([rover_teleop](../../src/controls/teleop/rover_teleop/README.md#controls)).

Keyboard window, with the stack started by `rover stack start input=none` so only one input drives:

```bash
ssh -Y <user>@<pi-address>
cd ~/rover_2027
ros2 launch rover_teleop teleop.launch.py input:=keyboard brake:=false      # X brake, W S drive, A D steer, 1-4 mode
```

## 7. Test one board

Lift the wheel and unplug the other motors; for the arm, keep clear of it.

**The Bench runs any board by hand**: `fl fr bl br wrist base gripper shoulder elbow`. It is the node `bench` of
`rover_bench`, which `hardware.launch.py` starts with the stack, and its action `bench/run`. Run it from this checkout on
the Pi or on your computer in the Pi's domain (`export ROS_DOMAIN_ID=10`), with `install/setup.bash` sourced:

```bash
rover bench br 0.2 0 2                  # br: motor1 duty 0.2, motor2 duty 0, for 2 s
rover bench gripper 0.1 1 --servo 0.5   # gripper: motor1 duty 0.1 and the servo at 0.5, for 1 s
rover bench elbow --velocity 0.3 1      # ODrive axis: 0.3 motor turn/s for 1 s
rover bench stop                        # every board the bench runs
```

- **There is no limit on duty or time.** The numbers go to the board as typed, and a run lasts as long as its seconds
  say. Ctrl+C cancels the run, `rover bench stop` stops every board, and the brake ends every run. When the terminal is
  lost without a cancel, a run goes on until its time is up. The wrist, gripper, shoulder and elbow have no limit switch
  the Bench could rely on: keep clear of them.
- Only what cannot be sent is refused, with the reason: a duty outside -1 to 1, a servo outside 0 to 1, a value the board
  has no motor for, seconds that are not a number above 0, every value 0, an unknown board, an engaged brake.
- The Bench writes `hw/<board>/bench_command`; the board's command mux gives it priority over the controls while it
  sends, and hands the board back when the run is over. The boards and values are in
  [configs/bench/boards.yaml](../../configs/bench/boards.yaml); the signs stay in `configs/joints/mobility/wheels.yaml` (wheels) and
  `configs/arm/boards.yaml` and `configs/joints/arm/arm.yaml` (arm).
- Shoulder and elbow start in closed loop at zero speed, then turn. After the run they **hold** (zero speed, still in
  closed loop). The Bench knows no angle limits: for the shoulder and the elbow `arm/run_joint` is safer
  once their zeros are set. The arm's signs and limits are not verified yet: start low, one motor at a time.
- The Bench pages of the dashboard and the panel (F3) use the same action, with lower limits
  ([pages.yaml](bench/pages.yaml)).

**One motor by hand:** use the Bench (`rover bench br 0.1 0 2`, above). It goes through the command mux, so the
brake still holds the wheel.

**Drive with some boards missing:** needs no setting. A wheel whose board is silent or not healthy gets no command from
`wheel_joints` and gives no feedback, and the other wheels still drive.

To keep the brake from holding the wheels with the motors on the bench, set `brake_hold: false` under
`wheel_controller` (the real rover's file already does).

## 8. Record and stop

```bash
rover stack record <name>    # every topic but the raw CAN frames, plus candump; rover stack unrecord closes it
candump -l can0                                               # every CAN frame, in this folder
df -h ~                                                       # a bag grows about 1 GB an hour
```

Close the bag with Ctrl+C (or `pkill -INT -f record_bag.py`) before powering off. If power was lost, rebuild its
index on a computer with `ros2 bag reindex <folder> sqlite3`. Bags and logs are in `~/rover_data`. Stop the stack
with `rover stack stop`.

## Troubleshooting

| Symptom | Cause and fix |
|---|---|
| no sensor frames from a board | its power, CAN connector or firmware |
| `ERROR-PASSIVE` on `can0` | nothing acknowledges: boards off, wiring or 120 ohm terminators |
| `none is being sent to it` | the board node (`<w>_board`) is not running, or its `accept_commands` is false |
| `config_hash ..., the launch has ...` | set `CONFIG_HASH` and reflash |
| all motor frames zero | brake on, or that board unhealthy or not ready |
| steering angle unknown or wrong | AS5600 magnet or wiring; steering zero; `mobility/joint_health` says `magnet_missing`, `sensors_disagree` or `not_calibrated` |
| `mobility/state` says `no_joint_states` | a steering joint is not usable: `mobility/joint_health` names it and its reason |
| a run of `rover bench` is `refused` | the result names the reason: brake, no mux listening, a value out of range ([rover_bench](../../src/hardware/rover_bench/README.md#troubleshooting)) |
| a launch ignores Ctrl+C when started in the background | `rover stack stop` |
| Pi over 80 C or under-voltage | add cooling, use a 5 V 5 A supply |
| Pi unreachable over SSH | `hostname -I` on the Pi; put both on the same network |

## Where things are

| For | Open | Runs on |
|---|---|---|
| starting, stopping and recording the stack | `rover.sh` | Pi |
| CAN at every boot | `install_can_service.sh` | Pi, once |
| recording a bag | `record_bag.py` | Pi |
| the server of the dashboard | `rover_up.py`, `up/` | laptop |
| copying the checkout to one computer: `rover sync <computer> --direct` | `sync.py` | laptop |

## Tests

```bash
python3 -m pytest src/tests/tools/tests/test_up_*.py
```
