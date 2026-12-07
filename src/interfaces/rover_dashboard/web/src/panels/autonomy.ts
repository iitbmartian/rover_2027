import type { App, Panel } from "../app";
import { config } from "../config";
import type { Odometry } from "../data/types";
import { button, el, panel, readout } from "../ui/dom";
import { compass } from "../ui/format";
import { mapView, type Point } from "../ui/map";
import "./autonomy.css";

// planned here only: nothing on the rover takes waypoints yet. Shared by the two panels.
const waypoints: Point[] = [];
let version = 0;
const edit = (change: () => void) => {
  change();
  version++;
};

export function waypointMapPanel(app: App): Panel {
  const map = mapView();
  let adding = true;
  const add = button("Add waypoint", () => {
    adding = !adding;
    add.setAttribute("aria-pressed", String(adding));
  });
  add.setAttribute("aria-pressed", String(adding));
  const undo = button("Undo last", () => edit(() => waypoints.pop()));
  const clear = button("Clear all", () => edit(() => (waypoints.length = 0)));
  map.root.addEventListener("click", (event) => {
    if (adding) edit(() => waypoints.push(map.toWorld(event)));
  });
  return {
    root: el("div", { class: "camera" }, map.root, el("div", { class: "chip top-left buttons" }, add, undo, clear)),
    render() {
      undo.disabled = clear.disabled = !waypoints.length;
      map.draw(app.store.get<Odometry>(config.topics.wheel_odom)?.pose, waypoints);
    },
  };
}

export function navigationPanel(app: App): Panel {
  const { store } = app;
  const list = el("ol", { class: "waypoints" });
  let shown = -1;
  const off = (label: string) => {
    const node = button(label, () => {});
    node.disabled = true;
    return node;
  };
  const note = () => el("p", { class: "dim" }, "Navigation is not connected yet.");
  const mode = panel("Mode", el("div", { class: "buttons fill" }, off("Manual"), off("Autonomous")), note());
  mode.meta.textContent = "Not reported";

  const goal = readout(["Distance left", "Time left"]);
  const goalPanel = panel("Goal", goal.root, el("div", { class: "buttons fill" }, off("Start route"), off("Cancel goal")), note());

  const position = readout(["Speed", "Heading", "x (east)", "y (north)"]);
  const positionPanel = panel("Position", position.root);
  positionPanel.meta.textContent = "Wheel odometry";

  const root = el("div", { class: "stack" },
    mode.root, goalPanel.root, panel("Waypoints", list).root, positionPanel.root);

  function render() {
    if (shown !== version) {
      shown = version;
      list.replaceChildren(...waypoints.map((p, i) =>
        el("li", {}, el("b", {}, String(i + 1)), el("span", { class: "num" }, `x ${p.x.toFixed(1)} m, y ${p.y.toFixed(1)} m`))));
    }
    const odom = store.get<Odometry>(config.topics.wheel_odom);
    const lost = app.linkLost();
    position.set("Speed", odom && !lost ? `${Math.hypot(odom.twist.linear.x, odom.twist.linear.y).toFixed(2)} m/s` : "—");
    position.set("Heading", odom ? `${compass(odom.pose.yaw)}°` : "—");
    position.set("x (east)", odom ? `${odom.pose.x.toFixed(1)} m` : "—");
    position.set("y (north)", odom ? `${odom.pose.y.toFixed(1)} m` : "—");
  }
  return { root, render };
}
