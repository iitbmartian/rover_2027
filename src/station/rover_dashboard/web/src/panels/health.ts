// Battery, power box and computers, as rover_health reports and judges them. The limits are its own:
// nothing is judged here.
import type { App, Panel } from "../app";
import { config } from "../config";
import type { BatteryReadings, ComputerReadings, DiagnosticArray, PowerBoxReadings } from "../data/types";
import { el, panel, readout, text } from "../ui/dom";
import { duration, number } from "../ui/format";
import "./health.css";

type Level = "ok" | "warn" | "bad" | "dim";
const LEVELS: Level[] = ["ok", "warn", "bad", "dim"]; // by DiagnosticStatus.level
const ALARMS = ["off", "under-voltage", "BMS silent"]; // PowerBoxReadings.buzzer_alarm
const NOT_RUNNING = "No data. Full stack and Bench start rover_health on the rover";
interface Reader { get<T>(topic: string): T | undefined; age(topic: string): number }

const list = (values: ArrayLike<number> | undefined) => Array.from(values ?? []);
const percent = (part: number | undefined) => number(part === undefined ? undefined : part * 100, 0, "%");

/** The verdict of a whole domain, with its reasons in words. */
export function verdict(store: Reader, topic: string): { level: Level; words: string; known: boolean } {
  const top = store.get<DiagnosticArray>(topic)?.status[0];
  if (!top) return { level: "dim", words: NOT_RUNNING, known: false };
  if (store.age(topic) > config.health_stale_after) return { level: "dim", words: "No data any more", known: false };
  return { level: LEVELS[top.level] ?? "dim", words: top.message || "ok", known: true };
}

/** The newest reading, undefined once it is old: an old battery voltage must not look like a new one. */
function fresh<T>(store: Reader, topic: string): T | undefined {
  return store.age(topic) <= config.health_stale_after ? store.get<T>(topic) : undefined;
}

/** "78 %  24.1 V" for the top bar, undefined without a reading. */
export function batteryWords(store: Reader): { words: string; level: Level } | undefined {
  const battery = fresh<BatteryReadings>(store, config.topics.battery);
  if (!battery || !Number.isFinite(battery.voltage)) return undefined;
  return { words: `${percent(battery.soc)}  ${number(battery.voltage, 1, "V")}`, level: verdict(store, config.topics.health_power).level };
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
  const t = config.topics;
  const line = verdictLine();
  const charge = el("b", { class: "charge" });
  const fill = el("div", { class: "fill" });
  const now = el("span", { class: "dim" });
  const pack = readout(["Voltage", "Current", "Capacity left", "Charge cycles", "Charging allowed", "Discharging allowed", "BMS last heard"]);
  const cells = el("div", { class: "cells" });
  const gap = el("span", { class: "meta" });
  const box = readout(["Temperature", "Humidity", "Buzzer", "Packets lost", "Wi-Fi", "Running for"]);
  const rails = el("div", { class: "rails" });
  const bars: { root: HTMLElement; value: HTMLElement; bar: HTMLElement }[] = [];
  const railText = new Map<string, HTMLElement>();
  const root = el("div", { class: "stack health" },
    panel("Battery", line.root, el("div", { class: "gauge" }, charge, el("div", { class: "bar" }, fill), now), pack.root).root,
    el("section", { class: "panel" }, el("header", {}, el("h2", {}, "Cells"), gap), cells),
    panel("Power box", box.root, rails).root);

  const allowed = (mos: number | undefined) => (mos === 1 ? "yes" : mos === 0 ? "NO" : "—");
  function render() {
    const { level } = verdict(store, t.health_power);
    line.render(store, t.health_power);
    const b = fresh<BatteryReadings>(store, t.battery);
    text(charge, percent(b?.soc));
    const width = `${Math.max(0, Math.min(1, Number.isFinite(b?.soc) ? b!.soc : 0)) * 100}%`;
    if (fill.style.width !== width) fill.style.width = width;
    const look = `fill ${level}`;
    if (fill.className !== look) fill.className = look;
    const flowing = b && Math.abs(b.current) > 0.05;
    text(now, !flowing ? "" : b.current > 0 ? "discharging" : "charging");
    pack.set("Voltage", number(b?.voltage, 2, "V"));
    pack.set("Current", number(b && Math.abs(b.current), 1, "A"));
    pack.set("Capacity left", number(b?.remaining_capacity, 1, "Ah"));
    pack.set("Charge cycles", b && b.cycles >= 0 ? String(b.cycles) : "—");
    pack.set("Charging allowed", allowed(b?.charge_mos), b?.charge_mos === 0 ? "bad" : "");
    pack.set("Discharging allowed", allowed(b?.discharge_mos), b?.discharge_mos === 0 ? "bad" : "");
    pack.set("BMS last heard", !b ? "—" : b.bms_age < 0 ? "never" : `${duration(b.bms_age)} ago`);

    const volts = list(b?.cell_voltages);
    while (bars.length < volts.length) {
      const value = el("span"), bar = el("div");
      const item = el("div", { class: "cell" }, el("div", { class: "cell-bar" }, bar), value, el("small", {}, String(bars.length + 1)));
      cells.append(item);
      bars.push({ root: item, value, bar });
    }
    const known = volts.filter(Number.isFinite);
    const low = Math.min(...known);
    text(gap, known.length ? `largest difference ${number((Math.max(...known) - low) * 1000, 0, "mV")}` : "No data");
    bars.forEach(({ value, bar, root: item }, i) => {
      const v = volts[i];
      text(value, number(v, 2));
      // 3.0 V empty to 4.2 V full: only the height of the bar, the verdict is rover_health's
      const height = Number.isFinite(v) ? `${Math.max(4, Math.min(100, ((v - 3) / 1.2) * 100))}%` : "0%";
      if (bar.style.height !== height) bar.style.height = height;
      item.classList.toggle("lowest", known.length > 1 && v === low && Math.max(...known) > low);
    });

    const p = fresh<PowerBoxReadings>(store, t.power_box);
    box.set("Temperature", number(p?.temperature, 1, "°C"));
    box.set("Humidity", number(p?.humidity, 0, "%"));
    box.set("Buzzer", !p ? "—" : ALARMS[p.buzzer_alarm] ?? String(p.buzzer_alarm), p?.buzzer_alarm ? "bad" : "");
    box.set("Packets lost", percent(p?.link_loss));
    box.set("Wi-Fi", p ? `${p.wifi_rssi} dBm` : "—");
    box.set("Running for", duration(p?.uptime));
    (p?.rail_names ?? []).forEach((name, i) => {
      let node = railText.get(name);
      if (!node) {
        node = el("dd");
        railText.set(name, node);
        rails.append(el("dl", { class: "readout" }, el("div", {}, el("dt", {}, `Rail: ${name.replaceAll("_", " ")}`), node)));
      }
      const amps = p!.rail_currents[i];
      text(node, `${number(p!.rail_voltages[i], 2, "V")}${Number.isFinite(amps) ? `, ${number(amps, 1, "A")}` : ""}`);
    });
    if (!p) for (const node of railText.values()) text(node, "—");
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

const DOMAINS = [
  { label: "Power", topic: "health_power", required: true },
  { label: "Computers", topic: "health_computers", required: true },
  { label: "Drive", topic: "health_mobility", required: false }, // only while the drive stack runs
] as const;
const WORST: Level[] = ["bad", "warn", "dim", "ok"]; // a required verdict that is silent is not an ok

/** The worst verdict of the rover, with the domains that have it. */
export function roverVerdict(store: Reader): { level: Level; words: string; known: boolean } {
  const all = DOMAINS.map((d) => ({ ...d, ...verdict(store, config.topics[d.topic]) }));
  if (!all.some((d) => d.known)) return verdict(store, config.topics.health_power);
  const judged = all.filter((d) => d.known || d.required);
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
      const { level, words, known } = verdict(store, config.topics[row.topic]);
      text(row.state, !known ? "not running" : { ok: "ok", warn: "warning", bad: "problem", dim: "unknown" }[level]);
      if (row.state.className !== `dot ${level}`) row.state.className = `dot ${level}`;
      text(row.reason, level === "warn" || level === "bad" ? words : "");
    }
  }
  return { root, render };
}
