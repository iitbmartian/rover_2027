import type { App, Panel } from "../app";
import { config } from "../config";
import { BOARD_STATES, type BoardHealth, type CanHealth, type LinkStats } from "../data/types";
import { button, el, panel, readout, text } from "../ui/dom";
import { capital } from "./drive";
import "./systems.css";

const WHEELS: Record<string, string> = { fl: "Front left", fr: "Front right", bl: "Back left", br: "Back right" };
const LEVELS = ["dim", "ok", "warn", "bad", "dim"] as const; // by BOARD_STATES
/** The boards of both buses: drive (can0) and arm (can1). */
export function canBoards(store: { get<T>(topic: string): T | undefined }): BoardHealth[] {
  const t = config.topics;
  return [t.can_health, t.can_health_arm].flatMap((topic) => store.get<CanHealth>(topic)?.boards ?? []);
}

const title = (name: string) => WHEELS[name] ?? capital(name);
const seconds = (value: number) => (value < 0 ? "none" : `${value.toFixed(2)} s`);

export function boardsPanel(app: App): Panel {
  const { store } = app;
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
    for (const board of canBoards(store)) {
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

export function busPanel(app: App): Panel {
  const { store } = app;
  const bus = panel("CAN bus");
  const busValues = readout(["State", "Load", "Error frames", "Dropped by kernel", "Unknown IDs", "Driver"]);
  bus.root.append(busValues.root);

  function render() {
    const health = store.get<CanHealth>(config.topics.can_health);
    text(bus.meta, !health ? "No data yet" : store.age(config.topics.can_health) > config.stale_after ? "Stale" : "");
    if (!health) return;
    busValues.set("State", health.connected ? health.bus_state : "disconnected",
      health.connected && health.bus_state === "ok" ? "ok" : "bad");
    busValues.set("Load", `${Math.round(health.bus_load * 100)} %`);
    busValues.set("Error frames", String(health.error_frames));
    busValues.set("Dropped by kernel", String(health.kernel_dropped));
    busValues.set("Unknown IDs", String(health.unknown_ids));
    busValues.set("Driver", health.driver_alive ? "alive" : "not responding", health.driver_alive ? "ok" : "bad");
  }
  return { root: el("div", { class: "stack" }, bus.root), render };
}

export function radioPanel(app: App): Panel {
  const radio = panel("Radio");
  const values = readout(["Latency", "Loss", "Use"]);
  radio.root.append(values.root);

  function render() {
    const link = app.store.get<LinkStats>(config.topics.link);
    if (!link) return;
    values.set("Latency", `${Math.round(link.latency)} ms`);
    values.set("Loss", `${Math.round(link.loss * 100)} %`);
    values.set("Use", `${Math.round(link.use)} / ${Math.round(link.rated)} Mbit/s`);
  }
  return { root: el("div", { class: "stack" }, radio.root), render };
}

export function cameraStatusPanel(app: App): Panel {
  const cameras = readout(config.cameras.map((c) => c.name));

  function render() {
    for (const { name, image } of config.cameras) {
      const live = !!image && app.store.age(image) <= config.stale_after;
      cameras.set(name, live ? "streaming" : "no video yet", live ? "ok" : "dim");
    }
  }
  return { root: el("div", { class: "stack" }, panel("Cameras", cameras.root).root), render };
}

/** The three above as one panel, for layouts that were saved with it. */
export function healthPanel(app: App): Panel {
  const parts = [busPanel(app), radioPanel(app), cameraStatusPanel(app)];
  return {
    root: el("div", { class: "stack" }, ...parts.flatMap((p) => [...p.root.children] as HTMLElement[])),
    render: () => parts.forEach((p) => p.render()),
  };
}
