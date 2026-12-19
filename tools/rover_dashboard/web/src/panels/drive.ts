import type { App, Panel } from "../app";
import { config } from "../config";
import { DRIVE_VALID, STEER_VALID, type Odometry, type Text, type WheelFeedback } from "../data/types";
import { el, panel, text } from "../ui/dom";
import { mapView } from "../ui/map";

const WHEELS = { fl: "Front left", fr: "Front right", bl: "Back left", br: "Back right" } as const;
const WHEEL_RADIUS = 0.15; // m, display only
export const capital = (word: string) => word.charAt(0).toUpperCase() + word.slice(1);

export function wheelsPanel(app: App): Panel {
  const { store } = app;
  const t = config.topics;
  const rows = Object.entries(WHEELS).map(([wheel, name]) => {
    const cells = [el("td", {}, name), el("td", { class: "num" }), el("td", { class: "num" }), el("td", { class: "num" }), el("td")];
    return { wheel, cells, row: el("tr", {}, ...cells) };
  });
  const wheels = panel("Wheels",
    el("table", {},
      el("tr", {}, ...["Wheel", "Steer °", "m/s", "A", "State"].map((h) => el("th", {}, h))),
      ...rows.map((r) => r.row)));

  function render() {
    const mode = store.get<Text>(t.steer_mode)?.data;
    const feedback = store.get<WheelFeedback>(t.wheel_feedback);
    wheels.meta.textContent = mode ? capital(mode) : "";
    for (const { wheel, cells } of rows) {
      const module = feedback?.modules.find((m) => m.wheel === wheel);
      const valid = !!module && (module.flags & (STEER_VALID | DRIVE_VALID)) === (STEER_VALID | DRIVE_VALID);
      const stale = !valid || store.age(t.wheel_feedback) > config.stale_after;
      text(cells[1], valid ? ((module.steer_position * 180) / Math.PI).toFixed(1) : "—");
      text(cells[2], valid ? (module.drive_velocity * WHEEL_RADIUS).toFixed(2) : "—");
      // NaN: not measured, as in the simulator
      text(cells[3], valid && !Number.isNaN(module.drive_current) ? module.drive_current.toFixed(1) : "—");
      text(cells[4], stale ? "Stale" : "Normal");
      cells[4].className = stale ? "warn" : "ok";
    }
  }
  return { root: wheels.root, render };
}

export function mapPanel(app: App): Panel {
  const map = mapView();
  return {
    root: map.root,
    render() {
      const nav = app.navigation, onMap = nav.pose();
      map.draw(onMap ?? app.store.get<Odometry>(config.topics.wheel_odom)?.pose,
        { mapped: !!onMap, grid: nav.grid, path: nav.path, goal: nav.active ? nav.goal : undefined });
    },
  };
}

export function eventsPanel(app: App): Panel {
  const { store } = app;
  const list = el("ol");
  const events = panel("Events", list);
  events.root.classList.add("events");
  events.meta.textContent = "Newest first";
  let shown = "";

  function render() {
    const key = `${store.events.length}:${store.events[0]?.time.getTime()}`;
    if (key !== shown) {
      shown = key;
      list.replaceChildren(...store.events.map((e) =>
        el("li", {}, el("span", { class: "num dim" }, e.time.toLocaleTimeString([], { hour12: false })),
          el("span", { class: e.level === "info" ? "" : e.level }, e.text))));
    }
  }
  return { root: events.root, render };
}
