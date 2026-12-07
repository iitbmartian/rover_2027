# rover_dashboard

Operator dashboard for the base station. It shows live ROS data through `foxglove_bridge`; it has been run against
Gazebo, not yet against the rover.

## With the simulator

Run `rover setup` once (it installs `foxglove_bridge`), then `rover build`. Three terminals:

```bash
rover sim flat -- publish_odom:=true teleop_gui:=false
ros2 launch rover_bringup base_station.launch.py sim_camera:=/camera/image_raw   # with the workspace sourced
cd src/interfaces/rover_dashboard/web && npm install && npm run dev              # then open the address it prints
```

`teleop_gui:=false` because the teleop window sends `cmd_vel` too, and the two would fight.

## With navigation

For the map, the planned path and sending the rover to a point, start the simulator with the autonomy stack instead
(the other two terminals stay the same):

```bash
rover sim marsyard --autonomy --headless -- publish_odom:=true
```

Give it about a minute, switch the top bar to **Autonomous**, then on the Autonomy screen press **Go to a point** and
click the map. For a route, add waypoints by clicking the map and press **Start route**; Nav2 drives them in order and
skips one it cannot reach. **Cancel goal** stops either, so does **Manual**, and so does the E-stop (it does not resume on release).
In Autonomous the dashboard's drive keys are off. The switch is the dashboard's own: a joystick or another teleop can
still send `cmd_vel` alongside navigation. The mouse wheel zooms the map. **Global costmap** and **Local costmap** show what the planner and the controller avoid;
they are large (a few Mbit/s), so they are sent only while shown.

## Without ROS

Add `?source=mock` to the address for a made up rover.

```bash
cd src/interfaces/rover_dashboard/web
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

Keys: F1 to F5 screens, W A S D drive, Shift boost, Space stop, 1 to 4 steering mode, + and - speed, X E-stop,
L lock or unlock the layout, Tab next camera, J keyboard or joystick, H the list of controls. The Controls button at
the bottom right (or H) shows them and changes them; the defaults are `bindings` in `config/dashboard.yaml`, and a
change is kept in that browser.

The dashboard does not arm the drive. Gazebo arms itself. The real rover starts disarmed (`auto_arm: false` in
`rover_mobility`), so it has to be armed some other way before it moves.

**More monitors:** **New window** in the top bar opens the current screen in its own window, with its own layout.
**Pop out** on a panel's tab opens just that panel. Drag the window to the other monitor and press F11 for full screen.
Every window has the E-stop and takes the keys while it is the one clicked on. The timer, waypoints and keys are the
same in all of them. **Full** on a tab enlarges that panel until Restore.

**Layout:** press Unlock layout (or L), then drag panels by their tab, drag the edges to resize, close them or add more.
Lock it again before driving. Each screen's layout is kept in that browser; Reset layout brings back the default.

WASD is turned into `cmd_vel` by `rover_mobility`'s `teleop_keys`, not in the browser.

In the simulator there are no CAN boards, arm, link statistics or camera servos, so those panels show no data. Only the
front camera has a picture, as JPEG from the raw image; the rover's cameras are to send H.264.

Not built yet: H.264 video, camera aiming, link statistics, joystick display, decoding in a
Web Worker. The package is still skipped by colcon (`COLCON_IGNORE`).
