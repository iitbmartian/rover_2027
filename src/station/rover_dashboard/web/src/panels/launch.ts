// Start and stop the rover stack from the browser, through the server that `rover up` runs.
import type { App, Panel } from "../app";
import { NOT_RUNNING } from "../data/launcher";
import { button, el, panel, readout, text } from "../ui/dom";

const LEVELS = { up: "ok", down: "warn", missing: "bad" } as const;
const ROWS = ["can0", "can1", "CAN driver", "Actuators", "Sensors", "Mobility", "Brake", "Joystick", "Recording"];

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

  const full = button("Full stack", start("full", "the full stack"), "big");
  const bench = button("Bench", start("bench", "the wheel bench"), "big");
  const stop = button("Stop all", () => send("stop", "Stop everything on the rover?"), "big bad");
  const record = button("Record", () => send(launcher.state?.recording ? "unrecord" : "record"));
  const check = button("Check", () => send("check"));
  const logs = button("Logs", () => send("logs"));
  const buttons = [full, bench, stop, record, check, logs];

  const body = el("div", { class: "column" },
    el("div", {}, host, " ", problem),
    el("div", { class: "buttons fill" }, full, bench, stop),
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
    part("CAN driver", state.parts.rover_can_bus);
    part("Actuators", state.parts.rover_actuators);
    part("Sensors", state.parts.rover_sensors);
    part("Mobility", state.parts.rover_bringup);
    part("Joystick", state.joystick);
    part("Recording", state.recording);
    const brake = state.brake;
    checks.set("Brake", brake === null ? "unknown" : brake ? "engaged" : "released", brake === null ? "dim" : brake ? "warn" : "ok");
    text(record, state.recording ? "Stop recording" : "Record");
    for (const b of buttons) b.disabled = job.running || !state.reachable;
    stop.disabled = job.running;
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
