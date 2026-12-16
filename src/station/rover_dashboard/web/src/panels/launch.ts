// Start and stop the rover stack from the browser, through the server that `rover up` runs.
import type { App, Panel } from "../app";
import { config } from "../config";
import { NOT_RUNNING } from "../data/launcher";
import { verdict } from "./health";
import { boardSummary } from "./systems";
import { button, el, panel, readout, text } from "../ui/dom";

const LEVELS = { up: "ok", down: "warn", missing: "bad" } as const;
const ROWS = ["Simulator", "can0", "can1", "CAN and boards", "Mobility", "Wheel boards", "Arm boards", "Brake", "Joystick", "Recording", "Pi clock", "Health"];
const SIM_ROW = "Simulator";
const REAL_ROWS = ["can0", "can1", "CAN and boards", "Mobility", "Wheel boards", "Arm boards", "Pi clock"];
const CLOCK_OFF = 5; // s

/** The notice that stands in for a panel when the server is not there. */
export function notice(app: App, words = ""): HTMLElement {
  return el("p", { class: "notice" }, words || app.launcher.error || NOT_RUNNING);
}

export function launchPanel(app: App): Panel {
  const { launcher, store } = app;
  const host = el("b");
  const problem = el("span", { class: "dim" });
  const note = el("span", { class: "warn" });
  const checks = readout(ROWS);
  const output = el("pre", { class: "job-output" });
  const jobTitle = el("b");
  let shown = "";

  async function send(action: string, confirmation = "") {
    if (confirmation && !confirm(confirmation)) return;
    try {
      await launcher.post("/api/action", { action });
      text(note, "");
    } catch (error) {
      text(note, (error as Error).message);
      store.log((error as Error).message, "warn");
    }
    launcher.refresh();
  }
  const running = () => Object.values(launcher.state?.parts ?? {}).some(Boolean);
  const start = (action: string, what: string) => () =>
    send(action, running() ? `This stops what is running now, then starts ${what}. Continue?` : "");

  const arm = el("input", { type: "checkbox" });
  arm.checked = localStorage.getItem("with_arm") !== "";
  arm.addEventListener("change", () => localStorage.setItem("with_arm", arm.checked ? "1" : ""));
  const armChoice = el("label", {}, arm, " Full stack includes the arm: the right stick and the triggers move it");
  const full = button("Full stack", () => start(arm.checked ? "full" : "full_wheels", "the full stack")(), "big");
  const bench = button("Bench", start("bench", "the wheel bench"), "big");
  const stop = button("Stop all", () => send("stop", "Stop everything on the rover?"), "big bad");
  const record = button("Record", () => send(launcher.state?.recording ? "unrecord" : "record"));
  const check = button("Check", () => send("check"));
  const logs = button("Logs", () => send("logs"));
  const buttons = [full, bench, stop, record, check, logs];

  const body = el("div", { class: "column" },
    el("div", {}, host, " ", problem),
    el("div", { class: "buttons fill" }, full, bench, stop),
    armChoice,
    checks.root,
    el("div", { class: "buttons" }, record, check, logs, note),
    el("div", {}, jobTitle),
    output);
  const missing = notice(app);
  const root = panel("Launch", body, missing);

  function render() {
    const state = launcher.state;
    const here = launcher.available && !!state;
    body.hidden = !here;
    missing.hidden = here;
    if (!here) {
      text(missing, launcher.available && !launcher.error ? "Asking the server..." : launcher.error || NOT_RUNNING);
      return;
    }
    const { job } = state;
    text(host, state.host);
    text(problem, state.reachable ? "connected" : `not connected${state.problem ? `: ${state.problem}` : ""}`);
    problem.className = state.reachable ? "ok" : "bad";
    for (const name of ["can0", "can1"]) {
      const bus = state.can[name] ?? "missing";
      checks.set(name, bus, LEVELS[bus]);
    }
    const part = (name: string, on: boolean) => checks.set(name, on ? "running" : "stopped", on ? "ok" : "dim");
    for (const row of REAL_ROWS) checks.show(row, !state.sim);
    checks.show(SIM_ROW, !!state.sim);
    if (state.sim) {
      // Unity is started by hand: the stack may run and wait for it
      const moves = store.age(config.topics.wheel_feedback) <= config.stale_after;
      if (!state.parts.simulator || moves) part(SIM_ROW, state.parts.simulator);
      else checks.set(SIM_ROW, state.sim === "unity" ? "waiting: press Play in Unity" : "starting", "warn");
    }
    part("CAN and boards", state.parts.hardware);
    part("Mobility", state.parts.mobility);
    part("Joystick", state.joystick);
    part("Recording", state.recording);
    for (const [row, bus] of [["Wheel boards", "can0"], ["Arm boards", "can1"]]) {
      const { words, level } = boardSummary(store, bus);
      checks.set(row, words, level);
    }
    const off = Math.abs(state.clock_behind);
    checks.set("Pi clock", !state.reachable ? "—" : off <= CLOCK_OFF ? "in step"
      : `${off >= 3600 ? `${(off / 3600).toFixed(1)} h` : `${Math.round(off)} s`} ${state.clock_behind > 0 ? "behind" : "ahead"}`,
      off > CLOCK_OFF ? "warn" : "ok");
    const health = verdict(store, config.topics.health_summary);
    checks.set("Health", health.known ? health.words : "no data", health.level);
    const brake = state.brake;
    checks.set("Brake", brake === null ? "unknown" : brake ? "engaged" : "released", brake === null ? "dim" : brake ? "warn" : "ok");
    text(record, state.recording ? "Stop recording" : "Record");
    for (const b of buttons) b.disabled = job.running || !state.reachable;
    stop.disabled = job.running;
    armChoice.hidden = !!state.sim;
    bench.hidden = check.hidden = !!state.sim; // they test the boards of the real rover
    text(jobTitle, job.name ? `${job.name}: ${job.running ? "running..." : job.ok ? "done" : job.ok === false ? "failed" : ""}` : "");
    const lines = job.lines.join("\n");
    if (lines !== shown) {
      const atEnd = output.scrollHeight - output.scrollTop - output.clientHeight < 30;
      shown = lines;
      output.textContent = lines;
      if (atEnd) output.scrollTop = output.scrollHeight;
    }
  }
  return { root: root.root, render };
}
