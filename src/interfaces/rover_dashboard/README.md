# rover_dashboard

Operator dashboard for the base station. It runs on **mock data**: nothing in it talks to the rover yet.

```bash
cd src/interfaces/rover_dashboard/web
npm install
npm run dev      # then open the address it prints
npm test
npm run build    # static files in web/dist
```

`?scenario=link_lost` or `?scenario=board_lost` shows a failure, `?screen=systems` opens on a screen.

| Path | Holds |
|---|---|
| `config/dashboard.yaml` | topic names, cameras, timeouts, speed steps |
| `web/src/data/` | message types, the `DataSource` interface, the mock rover, the latest values |
| `web/src/panels/` | every panel, and the starting layout of each screen (`index.ts`) |
| `web/src/main.ts` | top bar, keys, render loop |

Keys: F1 to F5 screens, W A S D drive, Shift boost, Space stop, 1 to 4 steering mode, + and - speed, X E-stop,
L lock or unlock the layout, Tab next camera, J keyboard or joystick.

The dashboard does not arm the drive. The rover starts disarmed (`auto_arm: false` in `rover_mobility`), so it has to
be armed some other way before it moves.

**Layout:** press Unlock layout (or L), then drag panels by their tab, drag the edges to resize, close them or add more.
Lock it again before driving. Each screen's layout is kept in that browser; Reset layout brings back the default.

To connect the rover: a `DataSource` for foxglove_bridge in place of `MockSource`. The package is still skipped by
colcon (`COLCON_IGNORE`).

Not on the rover yet: video, camera aiming, link statistics, autonomy mode and goals, and the node that turns the
WASD state into `cmd_vel`.
