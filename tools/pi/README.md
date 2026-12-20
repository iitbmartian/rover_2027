# Running the rover on the Raspberry Pi

How to set up the Pi, check the four wheel boards, drive, test one wheel and record.

**From the laptop, in one command:** [`rover up`](../../src/station/rover_dashboard/README.md#the-whole-rover-from-the-laptop)
does sections 2, 5 and 7 from the dashboard. The rest of this page is the same work by hand.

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

Copy the checkout from your computer to the Pi (add `-n` to preview):

```bash
rsync -avc --exclude=/build --exclude=/install --exclude=/log --exclude=/test-results --exclude=/bags \
  --exclude=/.git --exclude=__pycache__ --exclude=/firmware ./ <user>@<pi-address>:~/rover_2027_main/
```

In zsh write `"${HOST}:path"`, not `$HOST:path`: zsh reads `:r` after a variable as a modifier.

On the Pi:

```bash
cd ~/rover_2027_main
tools/rover setup                       # once, needs internet and sudo
source ~/.bashrc                        # puts rover on the PATH in this terminal
rover build                             # new terminals then source install/setup.bash
cp tools/pi/{rover.sh,spin.py,wheel_gui.py,record_bag.py} ~/
echo 'export ROS_DOMAIN_ID=10' >> ~/.bashrc
```

Later, from your computer, copy only what changed and build only the packages that need it:

```bash
PI=<user>@<pi-address> tools/pi/sync.py       # -n shows what it would do, --all builds everything
```

It always builds with `--symlink-install` and without the tests (`-DBUILD_TESTING=OFF`). An edit to an existing
Python, YAML or launch file needs no build, only a restart of the node. A new or deleted file, C++, CMake or package
files rebuild that package; messages and C++ headers also rebuild the packages that depend on them. Put this in the
Pi's `~/.colcon/defaults.yaml` so a plain `colcon build` there does the same:

```yaml
build:
  symlink-install: true
  cmake-args: [-DBUILD_TESTING=OFF]
  packages-skip: [rover_tests]
```

## 2. After every reboot

```bash
cd ~/rover_2027_main                    # rover build put install/setup.bash in ~/.bashrc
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
released, and only a person engages it: **the sticks move the rover as soon as the stack is up.** Start the stack on the Pi and the joystick on the
operator computer (the same domain on both, `export ROS_DOMAIN_ID=10`):

```bash
rover stack start input=none     # on the Pi; input=joy when the gamepad is on the Pi (the default)
rover stack start boards         # or loops: a part of the stack, for a test of one board (section 7)
rover stack start health         # battery, power box and computer readings alone; every start includes them
rover stack joy                  # on the operator computer: the F310 with the settings of the real rover
rover stack status               # also: watch, brake, log, record [name], unrecord, stop
```

`rover stack` runs `bash tools/pi/rover.sh <action>` of this checkout, which does the same without the CLI.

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
cd ~/rover_2027_main
ros2 launch rover_teleop teleop.launch.py input:=keyboard      # X brake, W S drive, A D steer, 1-4 mode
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
  [configs/bench/boards.yaml](../../configs/bench/boards.yaml); the signs stay in `real_drive.yaml` (wheels) and
  `configs/arm/boards.yaml` (arm).
- Shoulder and elbow start in closed loop at zero speed, then turn. After the run they **hold** (zero speed, still in
  closed loop). The arm's signs, zeros and limits are not verified yet: start low, one motor at a time.
- The dashboard and the panel get the Bench back later, through the same action (issue #216).

**Window with sensors** (CAN and the board nodes running, mobility stopped, because both publish
`/hw/<wheel>/command`):

```bash
python3 ~/wheel_gui.py br
```

Hold a button to run a motor, for at most 3 s. Start at power 0.10. Forward must read a positive speed, left must
raise the angle. It has no brake of its own once mobility is stopped.

**Drive motor only, no ROS** (stop the stack first):

```bash
bash ~/rover.sh stop
python3 ~/spin.py br 100       # 10 % forward for 2 s; -100 backward
```

**Drive with some boards missing:** needs no setting. A wheel whose board is silent or not healthy gets no command from
`wheel_boards` and gives no feedback, and the other wheels still drive.

To keep the brake from holding the wheels with the motors on the bench, set `brake_hold: false` under
`wheel_boards` and `wheel_controller`.

## 8. Record and stop

```bash
mkdir -p ~/bags
rover stack record <name>    # every topic but the raw CAN frames, plus candump; rover stack unrecord closes it
candump -l can0                                               # every CAN frame, in this folder
df -h ~                                                       # a bag grows about 1 GB an hour
```

Close the bag with Ctrl+C (or `pkill -INT -f record_bag.py`) before powering off. If power was lost, rebuild its
index on a computer with `ros2 bag reindex <folder> sqlite3`. Stop the stack with `bash ~/rover.sh stop`.

## Troubleshooting

| Symptom | Cause and fix |
|---|---|
| no sensor frames from a board | its power, CAN connector or firmware |
| `ERROR-PASSIVE` on `can0` | nothing acknowledges: boards off, wiring or 120 ohm terminators |
| `none is being sent to it` | the board node (`<w>_board`) is not running, or its `accept_commands` is false |
| `config_hash ..., the launch has ...` | set `CONFIG_HASH` and reflash |
| all motor frames zero | brake on, or that board unhealthy or not ready |
| steering angle unknown or wrong | AS5600 magnet or wiring; steering zero |
| a launch ignores Ctrl+C when started in the background | `bash ~/rover.sh stop` |
| Pi over 80 C or under-voltage | add cooling, use a 5 V 5 A supply |
| Pi unreachable over SSH | `hostname -I` on the Pi; put both on the same network |
