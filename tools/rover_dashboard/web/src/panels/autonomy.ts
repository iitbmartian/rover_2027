import type { App, Panel } from "../app";
import { config } from "../config";
import type { Costmap } from "../data/navigation";
import type { Odometry } from "../data/types";
import { button, el, panel, readout, text } from "../ui/dom";
import { compass } from "../ui/format";
import { mapView, type Point } from "../ui/map";
import { modeSwitch } from "../ui/mode";
import "./autonomy.css";

// The route being planned, until Start route hands it to navigation. Shared by the panels, and through the browser
// by every window.
const KEPT = "waypoints";
const kept = (): Point[] => {
  try {
    return JSON.parse(localStorage.getItem(KEPT) ?? "[]") as Point[];
  } catch {
    return [];
  }
};
const waypoints: Point[] = kept();
let version = 0;
const edit = (change: () => void) => {
  change();
  version++;
  localStorage.setItem(KEPT, JSON.stringify(waypoints));
};
addEventListener("storage", (event) => {
  if (event.key !== KEPT) return;
  waypoints.splice(0, waypoints.length, ...kept());
  version++;
});

export function waypointMapPanel(app: App): Panel {
  const map = mapView();
  // what a click on the map does. Sending the rover is never the resting state: it is chosen for one click.
  let click: "waypoint" | "goal" | undefined = "waypoint";
  const choose = (next: typeof click) => {
    click = next;
    add.setAttribute("aria-pressed", String(click === "waypoint"));
    go.setAttribute("aria-pressed", String(click === "goal"));
  };
  const go = button("Go to a point", () => choose(click === "goal" ? "waypoint" : "goal"));
  const add = button("Add waypoint", () => choose(click === "waypoint" ? undefined : "waypoint"));
  choose(click);
  const undo = button("Undo last", () => edit(() => waypoints.pop()));
  const clear = button("Clear all", () => edit(() => (waypoints.length = 0)));
  // off unless asked for: they are large for a radio link
  const shown = new Set((localStorage.getItem("costmaps") ?? "").split(",").filter(Boolean) as Costmap[]);
  const layers = (["global", "local"] as const).map((which) => {
    const toggle = button(`${which === "global" ? "Global" : "Local"} costmap`, () => {
      if (!shown.delete(which)) shown.add(which);
      localStorage.setItem("costmaps", [...shown].join());
      toggle.setAttribute("aria-pressed", String(shown.has(which)));
    }, `costmap ${which}`);
    toggle.setAttribute("aria-pressed", String(shown.has(which)));
    return toggle;
  });
  map.root.addEventListener("click", (event) => {
    if (click === "waypoint") edit(() => waypoints.push(map.toWorld(event)));
    else if (click === "goal") {
      void app.navigation.send(map.toWorld(event));
      choose("waypoint");
    }
  });
  return {
    root: el("div", { class: "camera" }, map.root, el("div", { class: "chip top-left buttons map-tools" }, go, add, undo, clear, ...layers)),
    render() {
      undo.disabled = clear.disabled = !waypoints.length;
      const nav = app.navigation, onMap = nav.pose();
      go.disabled = !onMap || !nav.autonomous;
      go.title = !onMap ? "Navigation is not running" : !nav.autonomous ? "Switch to Autonomous first" : "";
      if (go.disabled && click === "goal") choose("waypoint");
      map.draw(onMap ?? app.store.get<Odometry>(config.topics.wheel_odom)?.pose,
        { mapped: !!onMap, grid: nav.grid, path: nav.path,
          globalCost: shown.has("global") ? nav.costmap("global") : undefined,
          localCost: shown.has("local") ? nav.costmap("local") : undefined, goal: nav.active ? nav.goal : undefined, waypoints });
    },
  };
}

const note = (words: string) => el("p", { class: "dim" }, words);

export function goalPanel(app: App): Panel {
  const toggle = modeSwitch(app);
  const why = note("");
  const mode = panel("Mode", toggle.root, why);
  const goal = readout(["State", "Distance left", "Time left"]);
  const cancel = button("Cancel goal", () => void app.navigation.cancel(), "warn");
  const start = button("Start route", () => void app.navigation.follow([...waypoints]));
  const box = panel("Goal", goal.root, el("div", { class: "buttons fill" }, start, cancel),
    note("Start route drives the waypoints in order. Changes to them count from the next start."));

  function render() {
    const nav = app.navigation, left = nav.remaining;
    toggle.render();
    mode.meta.textContent = nav.active ? "Goal active" : "No goal active";
    text(why, !nav.pose()
      ? "Navigation is not running. Start the simulator with \u2011\u2011autonomy and give it a minute."
      : nav.autonomous ? "Drive keys are off. Manual cancels the goal." : "Switch to Autonomous to send a goal.");
    goal.set("State", nav.state);
    start.disabled = !nav.autonomous || !nav.pose() || !waypoints.length || nav.waypoint !== undefined || app.linkLost();
    goal.set("Distance left", left ? `${left.distance.toFixed(1)} m` : "—");
    goal.set("Time left", left ? `${Math.round(left.seconds)} s` : "—");
    // not tied to what is reported: a cancel must be possible even if the status was missed
    cancel.disabled = app.linkLost();
  }
  return { root: el("div", { class: "stack" }, box.root, mode.root), render };
}

export function waypointListPanel(app: App): Panel {
  const list = el("ol", { class: "waypoints" });
  let shown = -1;
  let heading: number | undefined;
  function render() {
    const next = app.navigation.waypoint;
    if (shown === version && heading === next) return;
    shown = version;
    heading = next;
    list.replaceChildren(...(waypoints.length
      ? waypoints.map((p, i) => el("li", i === next ? { class: "sel" } : {},
          el("b", {}, String(i + 1)), el("span", { class: "num" }, `x ${p.x.toFixed(1)} m, y ${p.y.toFixed(1)} m`)))
      : [el("li", { class: "dim" }, "Click the waypoint map to add one.")]));
  }
  return { root: el("div", { class: "stack" }, panel("Waypoints", list).root), render };
}

export function positionPanel(app: App): Panel {
  const position = readout(["Speed", "Heading", "x (east)", "y (north)"]);
  const box = panel("Position", position.root);

  function render() {
    const onMap = app.navigation.pose();
    const odom = app.store.get<Odometry>(config.topics.wheel_odom);
    const place = onMap ?? odom?.pose;
    box.meta.textContent = onMap ? "On the map" : "Wheel odometry, no map";
    position.set("Speed",
      odom && !app.linkLost() ? `${Math.hypot(odom.twist.linear.x, odom.twist.linear.y).toFixed(2)} m/s` : "—");
    position.set("Heading", place ? `${compass(place.yaw)}°` : "—");
    position.set("x (east)", place ? `${place.x.toFixed(1)} m` : "—");
    position.set("y (north)", place ? `${place.y.toFixed(1)} m` : "—");
  }
  return { root: el("div", { class: "stack" }, box.root), render };
}

/** The three above as one panel, for layouts that were saved with it. */
export function navigationPanel(app: App): Panel {
  const parts = [goalPanel(app), waypointListPanel(app), positionPanel(app)];
  return {
    root: el("div", { class: "stack" }, ...parts.flatMap((p) => [...p.root.children] as HTMLElement[])),
    render: () => parts.forEach((p) => p.render()),
  };
}
