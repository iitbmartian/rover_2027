# rover_dashboard

The rover in a browser: drive it, start and stop it, change parameters and see its health.

| I want to | Go to |
|---|---|
| run the real rover from the page | [The whole rover from the laptop](#the-whole-rover-from-the-laptop) |
| try it on a simulator | [On a simulator](#on-a-simulator) |
| only look, without any button | [View only](#view-only) |
| work on the page without ROS | [Develop the page](#develop-the-page) |

## The whole rover from the laptop

Once per laptop:

```bash
sudo apt install ros-jazzy-foxglove-bridge   # the bridge between ROS and the browser
node --version                               # Node.js 20.19 or newer, with npm
rover build                                  # the rover's message types
rover up <user>@<pi-address> --setup         # an SSH key, and CAN at every boot of the Pi; asks for its password
```

Every time:

```bash
rover up                                     # the address is remembered; Ctrl+C closes the page
```

The page opens on the Launch screen. **Lift the wheels for a first test. The brake starts released.**

| Button | On the Pi | On the laptop |
|---|---|---|
| Full stack | starts CAN, boards, mobility and the arm | starts the joystick |
| Stop all | stops the stack and closes a recording | stops the joystick |

The box under the buttons leaves the arm boards and controls out of Full stack.

**Closing the page leaves the stack on the Pi running** and the brake as it was. The next `rover up` finds it. Only the
browser that `rover up` opened on this laptop has working buttons; another device on the network sees data alone.

## The screens

| Key | Screen | Use it to |
|---|---|---|
| F1 | Drive | drive with the camera, wheels and map in view |
| F2 | Autonomy | send a goal or a route of waypoints; switch to Autonomous first, Manual cancels |
| F3 | Arm | see the arm and its cameras |
| F4 | Science | see the science data |
| F5 | Systems | start, stop or restart a board, see the buses and the radio |
| F6 | Launch | start and stop the rover, follow live parameters |
| F7 | Health | see battery, power box and computers |
| F8 | Parameters | change any value of the YAML files |

| Key | Does |
|---|---|
| **X** | **brake** |
| **Space** | **stop** |
| W A S D, Shift | drive, boost |
| 1 to 4 | steering mode |
| + and - | speed |
| J | keyboard or joystick |
| Tab | next camera |
| L | lock or unlock the layout |
| H | list of controls, where the keys can be changed |

A change of the keys is kept in that browser. The defaults are `bindings` in
[dashboard.yaml](config/dashboard.yaml).

### Drive

Only one thing drives at a time: J stops the joystick and gives the keys the wheel, or starts it again. The rover stops when
the window loses focus, and 0.3 s after the page stops answering.

### Parameters

Every value of the YAML files in one tree: its meaning, the value on the rover and the value in the file.

| You changed | Apply | Save | Apply and restart |
|---|---|---|---|
| live values only | on | on | off |
| one or more marked restart | off | off | on |

- **Apply** changes the running rover and leaves the files.
- **Save** also writes the files here and on the Pi, and says so. A file the Pi did not take is tried again every 10 s
  while the dashboard is open. Other values that someone changed on the Pi stay.
- **Apply and restart** writes the files and restarts the programs that read the values at their start, after a question
  that names them. Stop the rover first: nothing engages the brake. A change under CAN restarts the whole CAN system, and
  a wheel board is refused after a change of its values until it is flashed.

Saving a file of `configs/` in an editor works too: the running nodes take it within about a second, and **Undo** on the
Launch screen puts it back. A file is copied to the Pi unless the Pi's copy differs from what you started with. The same in
a terminal: [params](../params/README.md).

### Health

Battery, power box and computers, with the verdicts of [rover_health](../../src/hardware/rover_health/README.md). The
battery turns yellow, then red, under the voltages of [battery.yaml](../../configs/health/battery.yaml), and a voltage
that is old or unknown shows as "no data". The limits are placeholders until a test with the battery.

## Arrange the page

- **Panels:** unlock the layout (L), drag a panel by its tab, drag its edges, close it or add one. Lock it before driving.
  **Reset layout** brings back the default. Each browser keeps its own layout.
- **More monitors:** **New window** opens the screen in its own window, **Pop out** opens one panel. Every window has the
  brake, and takes the keys while it is the one clicked on. **Full** enlarges a panel until Restore.
- **Sounds:** a browser plays none before the first click on the page, so click once: the button at the top then says
  **Sound on**. Press it to turn them off. One window plays, and `rover panel` here is then quiet. The list:
  [sounds](../panel/README.md#sounds).
- **Any topic:** **+ Topic** adds a panel that shows a topic as text, with Pause, Close and Pop out.

## On a simulator

```bash
rover up --sim                                        # Gazebo, flat world
rover up --sim gazebo --world marsyard                # --headless for no window; SLAM and Nav2: rover_nav2
rover up --sim unity                                  # then press Play in the Unity editor
```

Press Full stack there too. The simulator has ROS domain 42 and refuses the rover's, so it cannot move the real rover. The
battery is made up, and "Pi" on the Health screen is this laptop. The CAN, arm, link and camera panels stay empty. Unity
needs the ROS-TCP-Endpoint that `rover setup` fetches.

## View only

```bash
tools/rover_dashboard/start.sh       # http://localhost:5173, with the stack already running on the Pi
```

It shows data and sends nothing: the brake, drive keys, CAN buttons and goals do nothing here. Brake with the joystick (Start)
or from a terminal.

| To | Do |
|---|---|
| open it on another device | go to `http://<laptop address>:5173`, which the script prints. If it does not load: `sudo ufw allow 5173/tcp && sudo ufw allow 8765/tcp` |
| keep it to this laptop | `ADDRESS=127.0.0.1 tools/rover_dashboard/start.sh` |
| use the build of another checkout | `WORKSPACE=<folder> tools/rover_dashboard/start.sh` |
| use another ROS domain | `DOMAIN=<n> tools/rover_dashboard/start.sh`; it is 10 whatever the shell exports |
| show a simulator started with `rover sim` | start it, the teleop and the controls ([rover_bringup](../../src/bringup/rover_bringup/README.md#gazebo)), then `DOMAIN=0 tools/rover_dashboard/start.sh` |

**Global costmap** and **Local costmap** on the map take a few Mbit/s each, so they are sent only while shown.

## Debugging

| You see | Do |
|---|---|
| Link lost | no ROS data at all: is the stack running, and is the laptop on the rover network? |
| panels empty after the Pi restarts, in view only | stop `start.sh`, start it again, reload the page. With `rover up` it heals by itself in about 8 s |
| "No data" for the boards of a bus | that bus stopped reporting: `rover can doctor` |
| a button does nothing | is this the browser that `rover up` opened? |
| the Pi asks for a password | `rover up <user>@<pi-address> --setup` |
| CAN is down after a reboot | run `--setup` again, also after a change of `configs/can/buses.yaml` or `driver.yaml` |
| camera, link or arm panels empty | the rover does not publish them yet |

`--setup` installs `rover-can.service` with [install_can_service.sh](../pi/install_can_service.sh). It lets the Pi's user
restart that one service without a password.

While `rover up` runs, its port and token are in `~/.config/rover/server.json`, readable by you alone.

## Develop the page

```bash
cd tools/rover_dashboard/web
npm install
npm run dev          # then open the printed address with ?source=mock for a made up rover
npm test
npm run build        # static files in web/dist
```

| Add to the address | Shows |
|---|---|
| `?source=mock` | a made up rover |
| `?scenario=link_lost`, `?scenario=board_lost` | a failure on it |
| `?screen=systems` | that screen first |
| `?bridge=ws://<host>:8765` | a bridge on another machine |

Not built yet: H.264 video, camera aiming, link statistics, joystick display, decoding in a Web Worker.

## Where things are

| For | Open |
|---|---|
| topic names, cameras, timeouts, keys, speed steps | [`config/dashboard.yaml`](config/dashboard.yaml) |
| message types, the bridge client, the mock rover, the latest values | `web/src/data/` |
| the panels, and the starting layout of each screen | `web/src/panels/`, `index.ts` |
| windows, layout, map and key settings | `web/src/ui/` |
| the top bar, the keys and the render loop | `web/src/main.ts` |
| the bridge and page without `rover up` | `start.sh` |
| the server behind the buttons | [`tools/pi`](../pi/README.md): `rover_up.py` and `up/` |

colcon skips this folder (`COLCON_IGNORE`).

## Tests

`npm test` in `web/` tests the page. The server behind it:

```bash
python3 -m pytest src/tests/tools/tests/test_up_*.py
```
