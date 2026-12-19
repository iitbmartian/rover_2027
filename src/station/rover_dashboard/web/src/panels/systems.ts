import type { App, Panel } from "../app";
import { config, heartbeatTopic } from "../config";
import { BOARD_STATES, type BoardHealth, type BoardHeartbeat, type CanHealth, type LinkStats } from "../data/types";
import { button, el, panel, readout, text } from "../ui/dom";
import { capital } from "./drive";
import "./systems.css";

const WHEELS: Record<string, string> = { fl: "Front left", fr: "Front right", bl: "Back left", br: "Back right" };
const LEVELS = ["dim", "ok", "warn", "bad", "dim"] as const; // by BOARD_STATES
interface Reader { get<T>(topic: string): T | undefined; age(topic: string): number }
export interface Bus { name: string; health: CanHealth; stale: boolean }

/** The buses heard so far. The drive bus has one of two topic names, by the age of the rover's code. */
export function canBuses(store: Reader): Bus[] {
  const t = config.topics;
  const drive = store.age(t.can_health) <= store.age(t.can_health_old) ? t.can_health : t.can_health_old;
  return [["can0", drive], ["can1", t.can_health_arm]].flatMap(([name, topic]) => {
    const health = store.get<CanHealth>(topic);
    return health ? [{ name, health, stale: store.age(topic) > config.can_stale_after }] : [];
  });
}

/** The bus says whether frames come, the board's own node whether it takes commands. A board that
 * sends and is not ready is unhealthy, however well its frames arrive. */
function withHeartbeat(store: Reader, board: BoardHealth): BoardHealth {
  const own = store.get<BoardHeartbeat>(heartbeatTopic(board.name));
  if (!own) return board;
  const refuses = board.state === 1 && !own.ready;
  const flags = own.flags.length ? ` (${own.flags.join(", ")})` : "";
  return {
    ...board, heartbeat_delay: own.heartbeat_delay,
    ...(refuses && { state: 2, reason: `not ready: ${own.reason || "no reason given"}${flags}` }),
  };
}

/** The boards of both buses. One whose bus says nothing any more is unknown, whatever it was. */
export function canBoards(store: Reader): (BoardHealth & { bus: string; stale: boolean })[] {
  return canBuses(store).flatMap(({ name, health, stale }) =>
    health.boards.map((board) => ({ ...withHeartbeat(store, board), bus: name, stale, ...(stale && { state: 0, reason: "" }) })));
}

/** "fl healthy; fr, br lost", and the colour of the worst. */
export function boardSummary(store: Reader, bus: string): { words: string; level: "ok" | "warn" | "bad" | "dim" } {
  const boards = canBoards(store).filter((b) => b.bus === bus);
  if (!boards.length || boards[0].stale) return { words: "no data", level: "dim" };
  const groups = new Map<number, string[]>();
  for (const b of boards) groups.set(b.state, [...(groups.get(b.state) ?? []), b.name]);
  const words = [...groups].map(([state, names]) => `${names.join(", ")} ${BOARD_STATES[state]?.toLowerCase() ?? "unknown"}`);
  return { words: words.join("; "), level: groups.has(3) ? "bad" : groups.size === 1 && groups.has(1) ? "ok" : "warn" };
}

/** What to look at for a bus state that is not ok. */
const ADVICE: Record<string, string> = {
  "error passive": "check board power, wiring and the 120 ohm terminators",
  "bus off": "restart the bus, then check wiring and bit rate",
};

const title = (name: string) => WHEELS[name] ?? capital(name);
const seconds = (value: number) => (value < 0 ? "none" : `${value.toFixed(2)} s`);

export function boardsPanel(app: App): Panel {
  const { store } = app;
  let selected: string | undefined;
  let busy = false;

  // one card per reported board, made when the board first shows up
  const grid = el("div", { class: "boards" });
  const cards = new Map<string, ReturnType<typeof card>>();
  function card(board: BoardHealth & { bus: string }) {
    const root = button("", () => (selected = board.name));
    const state = el("b", { class: "live" });
    const values = readout(["Frames/s", "Heartbeat delay", "Last frame"]);
    const reason = el("span", { class: "meta live" });
    root.append(
      el("header", {}, el("b", {}, title(board.name)), el("span", { class: "meta" }, `${board.bus}, node ${board.node_id}`)),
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
  const { launcher } = app;
  const enable = (board: string, on: boolean) =>
    app.request(config.services.can_boards, { boards: [board], enable: on });
  /** Through `rover up`, which runs `rover can` on the rover: the bridge of the page is view only. */
  async function ask(verb: "start" | "stop" | "restart", board: string | null) {
    try {
      await launcher.post("/api/action", { action: "can", verb, board });
      await launcher.refresh();
    } catch (error) {
      store.log((error as Error).message, "warn");
    }
  }

  const start = button("Start board", () => {
    const board = selected;
    if (board) run(() => (launcher.available ? ask("start", board) : enable(board, true)));
  });
  const restart = button("Restart board", () => {
    const board = selected;
    if (board && launcher.available) run(() => ask("restart", board));
    else if (board) run(async () => {
      await enable(board, false);
      await enable(board, true);
    });
  });
  const stop = button("Stop board", () => {
    const board = selected;
    if (board && confirm(`Stop the ${title(board)} board?`)) run(() => (launcher.available ? ask("stop", board) : enable(board, false)));
  }, "warn");
  const stack = button("Restart CAN stack", () => {
    if (confirm("Restart the whole CAN stack? All boards are interrupted."))
      run(() => (launcher.available ? ask("restart", null)
        : app.request(config.services.can_control, { action: "restart", boards: [] })));
  }, "bad");
  const chosen = el("span");
  const actions = el("div", { class: "panel buttons actions" }, chosen, start, restart, stop, stack);

  const root = el("div", { class: "column fill" }, grid, actions);

  function render() {
    for (const board of canBoards(store)) {
      let view = cards.get(board.name);
      if (!view) cards.set(board.name, (view = card(board)));
      view.root.setAttribute("aria-pressed", String(board.name === selected));
      text(view.state, board.stale ? "No data" : BOARD_STATES[board.state] ?? "Unknown");
      view.state.className = `dot live ${LEVELS[board.state] ?? "dim"}`;
      view.values.set("Frames/s", board.stale ? "—" : String(Math.round(board.rx_rate)));
      view.values.set("Heartbeat delay",
        board.stale ? "—" : !((board.heartbeat_delay ?? -1) >= 0) ? "none" : `${Math.round(board.heartbeat_delay! * 1000)} ms`);
      view.values.set("Last frame", board.stale ? "—" : seconds(board.last_age));
      text(view.reason, board.reason);
    }
    const here = launcher.available || app.mock;
    const job = launcher.state?.job;
    const can = !!job && /^(start|stop|restart) /.test(job.name);
    const last = job && !job.running && job.ok === false ? `: ${job.lines.at(-1) ?? ""}` : "";
    text(chosen, !here ? "View only. Start with `rover up` to use these buttons"
      : can && (job.running || job.ok === false) ? `${job.name} ${job.running ? "..." : "failed"}${last}`
      : selected ? `Selected: ${title(selected)}` : "Select a board");
    const waits = busy || !here || !!job?.running;
    for (const node of [start, restart, stop]) node.disabled = waits || !selected;
    stack.disabled = waits;
  }

  return { root, render };
}

const BUS_ROWS: [string, (h: CanHealth) => string, (h: CanHealth) => "" | "ok" | "warn" | "bad"][] = [
  ["State", (h) => (h.connected ? h.bus_state : "disconnected"), (h) => (h.connected && h.bus_state === "ok" ? "ok" : "bad")],
  ["Load", (h) => `${Math.round(h.bus_load * 100)} %`, () => ""],
  ["Error frames", (h) => String(h.error_frames), () => ""],
  ["Send failures", (h) => String(h.driver_send_failed), (h) => (h.driver_send_failed ? "warn" : "")],
  ["Dropped by kernel", (h) => String(h.kernel_dropped), (h) => (h.kernel_dropped ? "warn" : "")],
  ["Unknown IDs", (h) => String(h.unknown_ids), (h) => (h.unknown_ids ? "warn" : "")],
  ["Driver", (h) => (h.driver_alive ? "alive" : "not responding"), (h) => (h.driver_alive ? "ok" : "bad")],
];

export function busPanel(app: App): Panel {
  const names = ["can0", "can1"];
  const cells = new Map<string, HTMLElement>();
  const table = el("table", { class: "bus-table" },
    el("tr", {}, el("th"), ...names.map((name) => el("th", {}, name))),
    ...BUS_ROWS.map(([row]) => el("tr", {}, el("th", {}, row), ...names.map((name) => {
      const cell = el("td", {}, "—");
      cells.set(`${name} ${row}`, cell);
      return cell;
    }))));
  const advice = el("p", { class: "bus-advice warn" });
  const bus = panel("CAN buses", advice, table);

  function render() {
    const buses = canBuses(app.store);
    text(bus.meta, !buses.length ? "No data yet" : buses.every((b) => b.stale) ? "No data any more" : "");
    for (const name of names) {
      const found = buses.find((b) => b.name === name);
      for (const [row, read, level] of BUS_ROWS) {
        const cell = cells.get(`${name} ${row}`)!;
        text(cell, !found ? "—" : found.stale ? "no data" : read(found.health));
        const colour = !found || found.stale ? "dim" : level(found.health);
        if (cell.className !== colour) cell.className = colour;
      }
    }
    const words = buses.filter((b) => !b.stale && ADVICE[b.health.bus_state])
      .map((b) => `${b.name}: ${ADVICE[b.health.bus_state]}`);
    text(advice, words.join("\n"));
    advice.hidden = !words.length;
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
