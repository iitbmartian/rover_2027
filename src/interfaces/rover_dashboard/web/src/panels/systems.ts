import type { App, Panel } from "../app";
import { config } from "../config";
import { BOARD_STATES, type BoardHealth, type CanHealth, type LinkStats } from "../data/types";
import { button, el, panel, readout, text } from "../ui/dom";
import { capital } from "./drive";
import "./systems.css";

const WHEELS: Record<string, string> = { fl: "Front left", fr: "Front right", bl: "Back left", br: "Back right" };
const LEVELS = ["dim", "ok", "warn", "bad", "dim"] as const; // by BOARD_STATES
const title = (name: string) => WHEELS[name] ?? capital(name);
const seconds = (value: number) => (value < 0 ? "none" : `${value.toFixed(2)} s`);

export function boardsPanel(app: App): Panel {
  const { store } = app;
  const t = config.topics;
  let selected: string | undefined;
  let busy = false;

  // one card per reported board, made when the board first shows up
  const grid = el("div", { class: "boards" });
  const cards = new Map<string, ReturnType<typeof card>>();
  function card(board: BoardHealth) {
    const root = button("", () => (selected = board.name));
    const state = el("b", { class: "live" });
    const values = readout(["Frames/s", "Heartbeat delay", "Last frame"]);
    const reason = el("span", { class: "meta live" });
    root.append(
      el("header", {}, el("b", {}, title(board.name)), el("span", { class: "meta" }, `node ${board.node_id}`)),
      state, values.root, reason);
    grid.append(root);
    return { root, state, values, reason };
  }

  // one action at a time, so that a restart is not interleaved with another request
  async function run(action: () => Promise<void>) {
    busy = true;
    try {
      await action();
    } finally {
      busy = false;
    }
  }
  const enable = (board: string, on: boolean) =>
    app.request(config.services.can_boards, { boards: [board], enable: on });

  const start = button("Start board", () => {
    const board = selected;
    if (board) run(() => enable(board, true));
  });
  const restart = button("Restart board", () => {
    const board = selected;
    if (board) run(async () => {
      await enable(board, false);
      await enable(board, true);
    });
  });
  const stop = button("Stop board", () => {
    const board = selected;
    if (board && confirm(`Stop the ${title(board)} board?`)) run(() => enable(board, false));
  }, "warn");
  const stack = button("Restart CAN stack", () => {
    if (confirm("Restart the whole CAN stack? All boards are interrupted."))
      run(() => app.request(config.services.can_control, { action: "restart", boards: [] }));
  }, "bad");
  const chosen = el("span");
  const actions = el("div", { class: "panel buttons actions" }, chosen, start, restart, stop, stack);

  const root = el("div", { class: "column fill" }, grid, actions);

  function render() {
    const health = store.get<CanHealth>(t.can_health);
    for (const board of health?.boards ?? []) {
      let view = cards.get(board.name);
      if (!view) cards.set(board.name, (view = card(board)));
      view.root.setAttribute("aria-pressed", String(board.name === selected));
      text(view.state, BOARD_STATES[board.state] ?? "Unknown");
      view.state.className = `dot live ${LEVELS[board.state] ?? "dim"}`;
      view.values.set("Frames/s", String(Math.round(board.rx_rate)));
      view.values.set("Heartbeat delay",
        board.heartbeat_delay < 0 ? "none" : `${Math.round(board.heartbeat_delay * 1000)} ms`);
      view.values.set("Last frame", seconds(board.last_age));
      text(view.reason, board.reason);
    }
    text(chosen, selected ? `Selected: ${title(selected)}` : "Select a board");
    for (const node of [start, restart, stop]) node.disabled = busy || !selected;
    stack.disabled = busy;
  }

  return { root, render };
}

export function healthPanel(app: App): Panel {
  const { store } = app;
  const t = config.topics;
  const bus = panel("CAN bus");
  const busValues = readout(["State", "Load", "Error frames", "Dropped by kernel", "Unknown IDs", "Driver"]);
  bus.root.append(busValues.root);
  const radio = panel("Radio");
  const radioValues = readout(["Latency", "Loss", "Use"]);
  radio.root.append(radioValues.root);
  const cameras = readout(config.cameras.map((c) => c.name));
  for (const camera of config.cameras) cameras.set(camera.name, "no video yet", "dim");

  const root = el("div", { class: "stack" }, bus.root, radio.root, panel("Cameras", cameras.root).root);

  function render() {
    const health = store.get<CanHealth>(t.can_health);
    text(bus.meta, !health ? "No data yet" : store.age(t.can_health) > config.stale_after ? "Stale" : "");
    if (health) {
      busValues.set("State", health.connected ? health.bus_state : "disconnected",
        health.connected && health.bus_state === "ok" ? "ok" : "bad");
      busValues.set("Load", `${Math.round(health.bus_load * 100)} %`);
      busValues.set("Error frames", String(health.error_frames));
      busValues.set("Dropped by kernel", String(health.kernel_dropped));
      busValues.set("Unknown IDs", String(health.unknown_ids));
      busValues.set("Driver", health.driver_alive ? "alive" : "not responding", health.driver_alive ? "ok" : "bad");
    }
    const link = store.get<LinkStats>(t.link);
    if (link) {
      radioValues.set("Latency", `${Math.round(link.latency)} ms`);
      radioValues.set("Loss", `${Math.round(link.loss * 100)} %`);
      radioValues.set("Use", `${Math.round(link.use)} / ${Math.round(link.rated)} Mbit/s`);
    }
  }
  return { root, render };
}
