// The power box and the computers, as rover_health reports them. It judges the computers; the battery
// is judged here, by configs/health/battery.yaml.
import type { App, Panel } from "../app";
import { config } from "../config";
import { BatteryJudge } from "../data/battery";
import type { ComputerReadings, DiagnosticArray, DriveStatus, PowerBoxStatus } from "../data/types";
import { el, panel, readout, text } from "../ui/dom";
import { duration, number } from "../ui/format";
import "./health.css";

type Level = "ok" | "warn" | "bad" | "dim";
const LEVELS: Level[] = ["ok", "warn", "bad", "dim"]; // by DiagnosticStatus.level
const NOT_RUNNING = "No data. Full stack and Bench start rover_health on the rover";
const WORST: Level[] = ["bad", "warn", "dim", "ok"]; // a required verdict that is silent is not an ok
interface Reader { get<T>(topic: string): T | undefined; age(topic: string): number }

const percent = (part: number | undefined) => number(part === undefined ? undefined : part * 100, 0, "%");

/** The verdict of a whole domain, with its reasons in words. */
export function verdict(store: Reader, topic: string): { level: Level; words: string; known: boolean } {
  const top = store.get<DiagnosticArray>(topic)?.status[0];
  if (!top) return { level: "dim", words: NOT_RUNNING, known: false };
  if (store.age(topic) > config.health_stale_after) return { level: "dim", words: "No data any more", known: false };
  return { level: LEVELS[top.level] ?? "dim", words: top.message || "ok", known: true };
}

// rover_msgs/DriveStatus: not a fault while the brake holds the wheels, a fault in the other states
const DRIVE_LEVELS: Record<number, Level> = { 0: "dim", 1: "ok", 2: "ok", 3: "ok", 4: "warn", 5: "bad", 6: "warn" };

/** What the wheel loops say on mobility/state, in the words of wheel_controller. */
export function loopsVerdict(store: Reader): { level: Level; words: string; known: boolean } {
  const topic = config.topics.drive_state;
  const state = store.get<DriveStatus>(topic);
  if (!state || store.age(topic) > config.health_stale_after) return { level: "dim", words: "No data any more", known: false };
  const level = DRIVE_LEVELS[state.state] ?? "dim";
  const running = state.state === 1 && state.reason !== ""; // running, a drive joint gives no speed
  return { level: running ? "warn" : level, words: state.reason || "ok", known: true };
}

/** The drive: whether joint_states are published (mobility/joint_health), then what the loops do (mobility/state). */
export function driveVerdict(store: Reader): { level: Level; words: string; known: boolean } {
  const parts = [verdict(store, config.topics.health_mobility), loopsVerdict(store)].filter((p) => p.known);
  if (parts.length === 0) return { level: "dim", words: NOT_RUNNING, known: false };
  const level = WORST.find((l) => parts.some((p) => p.level === l))!;
  const words = parts.filter((p) => p.level === level).map((p) => p.words).join("; ");
  return { level, words: level === "ok" ? "ok" : words, known: true };
}

/** The newest reading, undefined once it is old: an old battery voltage must not look like a new one. */
function fresh<T>(store: Reader, topic: string): T | undefined {
  return store.age(topic) <= config.health_stale_after ? store.get<T>(topic) : undefined;
}

const judges = new WeakMap<Reader, BatteryJudge>(); // one for each rover, whoever asks

/** "24.1 V" and how low that is; "no data" for an old or unknown voltage, undefined before the first. */
export function batteryWords(store: Reader): { words: string; level: Level } | undefined {
  if (!store.get(config.topics.power_box)) return undefined;
  const volts = fresh<PowerBoxStatus>(store, config.topics.power_box)?.battery_voltage;
  if (volts === undefined || !Number.isFinite(volts)) return { words: "no data", level: "dim" };
  if (!judges.has(store)) judges.set(store, new BatteryJudge());
  return { words: number(volts, 1, "V"), level: judges.get(store)!.judge(volts) };
}

/** What the sounds need to know of the battery and the verdicts. */
export function heardHealth(store: Reader): { batteryLow?: boolean; healthBad?: boolean } {
  const whole = worst(store, DOMAINS.filter((d) => !d.battery)); // the battery has its own sound
  const level = batteryWords(store)?.level;
  return {
    batteryLow: level === undefined || level === "dim" ? undefined : level !== "ok",
    healthBad: whole.known ? whole.level === "bad" : undefined,
  };
}

function verdictLine() {
  const root = el("p", { class: "verdict" });
  return {
    root,
    render(store: Reader, topic: string) {
      const { level, words } = verdict(store, topic);
      text(root, words);
      const look = `verdict dot ${level}`;
      if (root.className !== look) root.className = look;
    },
  };
}

export function powerPanel(app: App): Panel {
  const { store } = app;
  const box = readout(["Battery voltage", "Current", "Temperature", "Humidity"]);
  const root = el("div", { class: "stack health" }, panel("Power box", box.root).root);

  function render() {
    const p = fresh<PowerBoxStatus>(store, config.topics.power_box);
    const battery = batteryWords(store);
    const known = battery && battery.level !== "dim";
    box.set("Battery voltage", known ? number(p?.battery_voltage, 2, "V") : "no data", battery?.level ?? "dim");
    box.set("Current", number(p?.current, 1, "A"));
    box.set("Temperature", number(p?.temperature, 1, "°C"));
    box.set("Humidity", number(p?.humidity, 0, "%"));
  }
  return { root, render };
}

const COMPUTER_ROWS: [string, (c: ComputerReadings) => string, (c: ComputerReadings) => Level | ""][] = [
  ["CPU temperature", (c) => number(c.cpu_temperature, 0, "°C"), () => ""],
  ["CPU speed", (c) => number(c.cpu_frequency / 1000, 1, "GHz"), () => ""],
  ["Slowed down", (c) => (c.throttled ? "yes" : "no"), (c) => (c.throttled ? "warn" : "")],
  ["Supply voltage", (c) => (c.under_voltage ? "too low now" : c.under_voltage_since_boot ? "was too low" : "ok"),
    (c) => (c.under_voltage ? "bad" : c.under_voltage_since_boot ? "warn" : "")],
  ["Load, 1 min", (c) => number(c.load_1m, 2), () => ""],
  ["Memory used", (c) => percent(c.memory_used), () => ""],
  ["Disk used", (c) => percent(c.disk_used), () => ""],
  ["Running for", (c) => duration(c.uptime), () => ""],
];

export function computersPanel(app: App): Panel {
  const { store } = app;
  const t = config.topics;
  const computers: [string, string][] = [["Pi", t.computer_pi], ["Jetson", t.computer_jetson], ["NUC", t.computer_nuc]];
  const line = verdictLine();
  const cells = new Map<string, HTMLElement>();
  const table = el("table", { class: "bus-table" },
    el("tr", {}, el("th"), ...computers.map(([name]) => el("th", {}, name))),
    ...COMPUTER_ROWS.map(([row]) => el("tr", {}, el("th", {}, row), ...computers.map(([name]) => {
      const cell = el("td", {}, "—");
      cells.set(`${name} ${row}`, cell);
      return cell;
    }))));
  const root = el("div", { class: "stack health" }, panel("Computers", line.root, table).root);

  function render() {
    line.render(store, t.health_computers);
    for (const [name, topic] of computers) {
      const reading = fresh<ComputerReadings>(store, topic);
      for (const [row, read, level] of COMPUTER_ROWS) {
        const cell = cells.get(`${name} ${row}`)!;
        text(cell, reading ? read(reading) : "—");
        const look = reading ? level(reading) : "dim";
        if (cell.className !== look) cell.className = look;
      }
    }
  }
  return { root, render };
}

/** The verdict of the battery. */
function batteryVerdict(store: Reader): { level: Level; words: string; known: boolean } {
  const battery = batteryWords(store) ?? { level: "dim" as const, words: "no data" };
  const low = battery.level === "warn" || battery.level === "bad" ? " is low" : "";
  return { level: battery.level, words: battery.words + low, known: battery.level !== "dim" };
}

const DOMAINS = [
  { label: "Computers", required: true, say: (store: Reader) => verdict(store, config.topics.health_computers) },
  { label: "Drive", required: false, say: driveVerdict }, // only while the drive stack runs
  { label: "Battery", required: false, say: batteryVerdict, battery: true }, // a rover without a power box has none
];

/** The worst verdict of the rover, with the domains that have it. */
export function roverVerdict(store: Reader): { level: Level; words: string; known: boolean } {
  return worst(store, DOMAINS);
}

function worst(store: Reader, domains: typeof DOMAINS): { level: Level; words: string; known: boolean } {
  const all = domains.map((d) => ({ ...d, ...d.say(store) }));
  if (!all.some((d) => d.known)) return verdict(store, config.topics.health_computers);
  // a power box that was heard and went silent counts like a silent required part
  const heard = store.get(config.topics.power_box) !== undefined;
  const judged = all.filter((d) => d.known || d.required || (d.battery && heard));
  const level = WORST.find((l) => judged.some((d) => d.level === l))!;
  const words = judged.filter((d) => d.level === level)
    .map((d) => `${d.label.toLowerCase()}: ${d.known ? d.words : "no data"}`);
  return { level, words: level === "ok" ? "ok" : words.join("; "), known: true };
}

/** One line for each part of the rover, the worst first in the verdict above them. */
export function healthSummaryPanel(app: App): Panel {
  const { store } = app;
  const line = el("p", { class: "verdict" });
  const rows = DOMAINS.map((domain) => ({ ...domain, state: el("b"), reason: el("span", { class: "meta" }) }));
  const list = el("div", { class: "domains" },
    ...rows.map((row) => el("div", { class: "domain" }, el("span", {}, row.label), row.state, row.reason)));
  const root = el("div", { class: "stack health" }, panel("Whole rover", line, list).root);

  function render() {
    const whole = roverVerdict(store);
    text(line, whole.words);
    if (line.className !== `verdict dot ${whole.level}`) line.className = `verdict dot ${whole.level}`;
    for (const row of rows) {
      const { level, words, known } = row.say(store);
      text(row.state, !known ? "not running" : { ok: "ok", warn: "warning", bad: "problem", dim: "unknown" }[level]);
      if (row.state.className !== `dot ${level}`) row.state.className = `dot ${level}`;
      text(row.reason, level === "warn" || level === "bad" ? words : "");
    }
  }
  return { root, render };
}
