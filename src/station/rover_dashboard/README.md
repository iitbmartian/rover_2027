# rover_dashboard

Operator dashboard for the base station. It shows live ROS data from the rover through `foxglove_bridge`, in a
browser. On this branch it is **view only, but for the pan and tilt cameras**: it can choose their view and turn them.
Driving, the brake and CAN control stay on the joystick and the Pi.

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

It starts the bridge (port 8765) and the web page (port 5173), installing the page's packages the first time.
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
- **Brake (X):** shows the brake from `safety/brake`. Pressing it only logs an error, since the bridge allows no
  brake service call. Brake with the joystick (Start toggles it) or `~/rover.sh brake` on the Pi.
- **Drive keys, steering modes, CAN buttons, goals and routes** send nothing, for the same reason.
- **+ Topic** in the top bar adds a panel that shows any topic as text; add as many as needed. Each has Pause,
  Close and Pop out, and keeps its topic after a reload. Odometry shows the pose and twist only.
- No ZED camera, map, navigation, link statistics or arm data on the rover yet, so those panels stay empty.

The bridge started by hand, with the same settings as the script:

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=10
ros2 run foxglove_bridge foxglove_bridge --ros-args -p address:=0.0.0.0 -p port:=8765 \
  -p "client_topic_whitelist:=['^$']" -p include_hidden:=true -p "capabilities:=['connectionGraph','services']" \
  -p "service_whitelist:=['^/cameras/select_mode$','^/cameras/jog_servo/_action/(send_goal|get_result)$']"
cd src/station/rover_dashboard/web && npm install && npm run dev -- --host 0.0.0.0
```

## Pan and tilt cameras

The camera boards of [rover_cameras](../../hardware/cameras/rover_cameras/README.md) send one picture of them all.
Choose **Pan and tilt cameras** in a camera panel, or in the camera list below it (Tab cycles to it too).

| To | Do |
|---|---|
| show one camera large | click it. A click on the large view goes back to all of them |
| turn the large one | the arrow keys or the buttons at the bottom right, 2 degrees a press; hold a key to keep turning |

The angles appear once a camera has moved. While the brake is on, a turn is refused and the event log says so. A dead
camera shows NO SIGNAL; "video stopped" means the whole picture no longer arrives, so do not trust what you see.

On the rover network the Jetson runs `ros2 launch rover_cameras cameras.launch.py` and the Pi needs nothing new.
Over the radio link ([rover_comms](../../hardware/comms/rover_comms/README.md)) run the dashboard on the base
station's domain: `DOMAIN=43 src/station/rover_dashboard/start.sh`.

The browser can ask the rover for these two things only: `cameras/select_mode` and a jog of `cameras/jog_servo`.
Anyone who can open the bridge's port can do the same, so keep it to this laptop (`ADDRESS=127.0.0.1`) on a network
you do not trust.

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

Keys: F1 to F5 screens, W A S D drive, Shift boost, Space stop, 1 to 4 steering mode, + and - speed, X brake,
arrows turn the large pan and tilt camera, L lock or unlock the layout, Tab next camera, J keyboard or joystick, H the list of controls. The Controls button at
the bottom right (or H) shows them and changes them; the defaults are `bindings` in `config/dashboard.yaml`, and a
change is kept in that browser.

**More monitors:** **New window** in the top bar opens the current screen in its own window, with its own layout.
**Pop out** on a panel's tab opens just that panel. Drag the window to the other monitor and press F11 for full screen.
Every window has the brake and takes the keys while it is the one clicked on. The timer, waypoints and keys are the
same in all of them. **Full** on a tab enlarges that panel until Restore.

**Layout:** press Unlock layout (or L), then drag panels by their tab, drag the edges to resize, close them or add more.
Lock it again before driving. Each screen's layout is kept in that browser; Reset layout brings back the default.

In the simulator the CAN, arm, link and camera panels stay empty: the simulator has none of them as the browser reads them.

Not built yet: H.264 video, aiming the ZED (`camera/aim_request` has no driver), link statistics, joystick display, decoding in a Web Worker. Sending from the
browser waits for `teleop_keys`, which turns the drive keys into `cmd_vel`, to be ported to `rover_teleop`. colcon
skips the package (`COLCON_IGNORE`).
