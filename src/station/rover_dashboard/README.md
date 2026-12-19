# rover_dashboard

Operator dashboard for the base station. It shows live ROS data from the rover through `foxglove_bridge`, in a
browser. Started with `rover up`, it also starts and stops the rover, works the brake and tests the wheels.

## The whole rover from the laptop

```bash
rover up <user>@<pi-address> --setup   # once per Pi: asks for its password
rover up                               # every time after that, the address is remembered
```

Without the rover, the same dashboard on a simulator:

```bash
rover up --sim                                        # Gazebo, flat world
rover up --sim gazebo --world marsyard --autonomy     # with SLAM and Nav2
rover up --sim unity                                  # then press Play in the Unity editor
```

Press **Full stack** there too. Drive with W A S D on the Drive screen, or with a gamepad when one is plugged in. The battery
is made up, and "Pi" on the Health screen is this laptop. The simulator has a ROS domain of its own (42) and refuses the
rover's, so it cannot move the real rover. Bench and the CAN boards are for the real rover only. Unity needs the
ROS-TCP-Endpoint that `rover setup` fetches.

The page opens on the **Launch** screen.

| Button | On the Pi | On the laptop |
|---|---|---|
| Full stack | CAN, boards and mobility. The brake starts released | starts the joystick |
| Bench | stops mobility, starts the boards alone | stops the joystick |
| Stop all | stops the stack and closes a recording | stops the joystick |

- **Bench screen:** what [bench_gui.py](../../../tools/pi/README.md#7-test-one-board) does, with the same limits.
  Switching to Angle and speed starts the wheel loops on the Pi. Every motor stops when the screen is left or the
  window loses focus, and one second after the page stops answering.
- **Health screen:** battery, cells, power box and computers, with the verdicts of
  [rover_health](../../hardware/rover_health/README.md), which Full stack and Bench start on the Pi. The battery is in
  the top bar too. The limits are placeholders until the bench test of the power box.
- **Parameters screen (F9):** every value of the YAML files in one tree, with its meaning, the value on the rover and the
  value in the file. One value that several nodes use is one row.

  | Changed | Apply | Save | Apply and restart |
  |---|---|---|---|
  | live values only | on | on | off |
  | one or more marked restart | off | off | on |

  **Apply** changes the running rover and leaves the files. **Save** also writes the files and copies them to the Pi.
  **Apply and restart** writes the files and restarts only the programs that read the values when they start; a question
  before it names them. Nothing engages the brake, so stop the rover first. A change under CAN restarts the whole CAN
  system, and a wheel board is refused after a change of its values until it is flashed.
  Editing the files in an editor works as before: the page follows, and says so when a value you are editing changed.
- **Live parameters**, beside Launch: save a YAML file in `configs/` on this laptop and the running nodes take the new
  values within about a second. A refused value is shown with its reason and the old one stays. An accepted file is
  copied to the Pi, unless the Pi's copy differs from what you started with. **Undo** puts the file and the values back.
  The same in a terminal: `rover params watch`, `diff` and `apply`.
- **Driving from the page:** W A S D on the Drive screen, the same rules as the keyboard window. Only one thing drives:
  **J** stops the joystick and gives the keys the wheel, or starts it again. The rover stops when the window loses focus
  and 0.3 s after the page stops answering.
- **Goals:** switch to Autonomous on the Autonomy screen, then **Go to a point** and a click on the map, or a route of
  waypoints. Manual cancels.
- **Arm in Full stack:** on by default; the box under the buttons leaves the arm boards and controls out.
- **Systems screen:** start, stop and restart of a board run `rover can` on the Pi. A bus that stops reporting shows
  "No data" for its boards.
- **Two bench windows:** the Bench screen can stay open beside `bench_gui.py`. It shows the readings and sends nothing
  while the other one is sending.
- **With the panel:** `rover panel` on this laptop uses this same Bench while `rover up` runs, so both may be open and run
  different boards.
- **Page without data:** the page gets a new bridge by itself about 8 s after parts start on the Pi, whoever started
  them.
- **Closing:** Ctrl+C ends the page and the joystick. The stack on the Pi keeps running and the brake stays as it
  was. The next `rover up` finds it, and Full stack then only adds the joystick.
- **Who can press the buttons:** only the browser that `rover up` opened on this laptop. The page on another device
  shows data alone.
- `--setup` copies your SSH key, and installs `rover-can.service`, which brings up CAN at every boot
  ([install_can_service.sh](../../../tools/pi/install_can_service.sh)). It lets the Pi's user restart that one service
  without a password. Run it again after a change of `configs/can/buses.yaml` or `driver.yaml`.

Without `rover up` the page is **view only**, as below.

## On the laptop, with the rover

The Pi runs the rover stack (CAN, actuators, sensors, mobility; [tools/pi](../../../tools/pi/README.md)), the laptop the
joystick and the dashboard, both with `ROS_DOMAIN_ID=10` on the same network.

Once on the laptop:

```bash
sudo apt install ros-jazzy-foxglove-bridge   # the bridge between ROS and the browser
node --version                               # Node.js 20 or newer, with npm
rover build                                  # the rover's message types, which the bridge needs
```

Every time, after the stack on the Pi is up:

```bash
src/station/rover_dashboard/start.sh
```

It starts the view-only bridge (port 8765) and the web page (port 5173), installing the page's packages the first time.
Open **http://localhost:5173**. Ctrl+C stops both.

| To | Do |
|---|---|
| open it on another device on the rover network | go to `http://<laptop address>:5173` (the script prints the address). If it does not load, `sudo ufw allow 5173/tcp && sudo ufw allow 8765/tcp` on the laptop |
| keep it to this laptop | `ADDRESS=127.0.0.1 src/station/rover_dashboard/start.sh` |
| use the build of another checkout | `WORKSPACE=~/monorepo/rover_2027_gains src/station/rover_dashboard/start.sh` |
| use another ROS domain | `DOMAIN=<n> src/station/rover_dashboard/start.sh` (it uses 10 whatever the shell exports) |

What to expect:
- **Panels empty after the Pi restarts:** a bridge started before the Pi's stack passes on only the latched brake
  state. Stop the script and start it again, then reload the page.
- **Link lost:** no ROS data arrives at all, so the stack on the Pi is stopped or the laptop is on another network.
- **Brake (X):** shows the brake from `safety/brake`. Without `rover up`, pressing it only logs an error, since the
  bridge allows no service call. Brake with the joystick (Start toggles it) or `~/rover.sh brake` on the Pi.
- **Drive keys, steering modes, CAN buttons, goals and routes** send nothing, for the same reason.
- **+ Topic** in the top bar adds a panel that shows any topic as text; add as many as needed. Each has Pause,
  Close and Pop out, and keeps its topic after a reload. Odometry shows the pose and twist only.
- No camera, map, navigation, link statistics or arm data on the rover yet, so those panels stay empty.

The bridge started by hand, with the same settings as the script:

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=10
ros2 run foxglove_bridge foxglove_bridge --ros-args -p address:=0.0.0.0 -p port:=8765 \
  -p "client_topic_whitelist:=['^$']" -p "service_whitelist:=['^$']" -p "capabilities:=['connectionGraph']"
cd src/station/rover_dashboard/web && npm install && npm run dev -- --host 0.0.0.0
```

## With the simulator

Start the simulator (`rover sim flat -- publish_odom:=true`, or `rover sim marsyard --autonomy --headless --
publish_odom:=true` for the map and planned path), then `DOMAIN=0 src/station/rover_dashboard/start.sh`
(0, or the `ROS_DOMAIN_ID` the simulator was started with). Drive with the simulator's teleop window. The mouse wheel zooms the map;
**Global costmap** and **Local costmap** are a few Mbit/s each, so they are sent only while shown.

## Without ROS

Add `?source=mock` to the address for a made up rover.

```bash
cd src/station/rover_dashboard/web
npm install
npm test
npm run build    # static files in web/dist
```

`?scenario=link_lost` or `?scenario=board_lost` shows a failure on the made up rover, `?screen=systems` opens on a
screen, `?bridge=ws://host:8765` reads from a bridge on another machine.

| Path | Holds |
|---|---|
| `config/dashboard.yaml` | topic names, cameras, timeouts, speed steps |
| `web/src/data/` | message types, the `DataSource` interface, the bridge client, the mock rover, the latest values |
| `web/src/panels/` | every panel, and the starting layout of each screen (`index.ts`) |
| `web/src/main.ts` | top bar, keys, render loop |

Keys: F1 to F9 screens, W A S D drive, Shift boost, Space stop, 1 to 4 steering mode, + and - speed, X brake,
L lock or unlock the layout, Tab next camera, J keyboard or joystick, H the list of controls. The Controls button at
the bottom right (or H) shows them and changes them; the defaults are `bindings` in `config/dashboard.yaml`, and a
change is kept in that browser.

**More monitors:** **New window** in the top bar opens the current screen in its own window, with its own layout.
**Pop out** on a panel's tab opens just that panel. Drag the window to the other monitor and press F11 for full screen.
Every window has the brake and takes the keys while it is the one clicked on. The timer, waypoints and keys are the
same in all of them. **Full** on a tab enlarges that panel until Restore.

**Layout:** press Unlock layout (or L), then drag panels by their tab, drag the edges to resize, close them or add more.
Lock it again before driving. Each screen's layout is kept in that browser; Reset layout brings back the default.

In the simulator the CAN, arm, link and camera panels stay empty: the simulator has none of them as the browser reads them.

Not built yet: H.264 video, camera aiming, link statistics, joystick display, decoding in a Web Worker. Sending from the
browser waits for `teleop_keys`, which turns the drive keys into `cmd_vel`, to be ported to `rover_teleop`. colcon
skips the package (`COLCON_IGNORE`).
