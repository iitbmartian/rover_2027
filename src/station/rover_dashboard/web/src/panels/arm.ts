import type { App, Panel } from "../app";
import { config } from "../config";
import { BOARD_STATES, type ArmCommand, type BaseReadings, type CanHealth, type GripperReadings, type OdriveStatus, type WristReadings } from "../data/types";
import { el, panel, readout, text } from "../ui/dom";
import "./arm.css";

// one message per axis on one topic, and the store keeps only the last: keep one per axis here
const heard = new Map<string, { status: OdriveStatus; at: number }>();

/** Call once at start, before any message arrives. */
export function listenToArm({ source }: App): void {
  source.subscribe(config.topics.odrive_status, (msg) => {
    const status = msg as OdriveStatus;
    heard.set(status.axis, { status, at: performance.now() });
  });
}

export function armCommandPanel(app: App): Panel {
  const { store } = app;
  const t = config.topics;
  const command = panel("Command");
  const targets = readout(["Shoulder target", "Elbow target"]);
  command.root.append(targets.root);

  function render() {
    const target = store.get<ArmCommand>(t.arm_command);
    const old = store.age(t.arm_command) > config.stale_after;
    text(command.meta, !target ? "" : `${target.pos_vel ? "Position" : "Velocity"} control${old ? " · Stale" : ""}`);
    const values = target && (target.pos_vel ? [target.pos1, target.pos2] : [target.vel1, target.vel2]);
    ["Shoulder target", "Elbow target"].forEach((name, i) =>
      targets.set(name, values ? `${values[i].toFixed(2)} ${target.pos_vel ? "rad" : "rad/s"}` : "—", old ? "dim" : "sel"));

  }
  return { root: command.root, render };
}

export function armStatusPanel(app: App): Panel {
  const { store } = app;
  const t = config.topics;
  const axes = ["shoulder", "elbow"].map((axis) => {
    const state = el("span");
    const values = readout(["Axis state", "Axis error"]);
    const name = axis.charAt(0).toUpperCase() + axis.slice(1);
    const root = el("div", { class: "axis" }, el("header", {}, el("b", {}, name), state), values.root);
    return { axis, state, values, root };
  });
  const odrive = panel("ODrive axes", ...axes.map((a) => a.root));
  odrive.meta.textContent = "From heartbeat";

  // a panel of raw sensor counts from one topic, greyed when old
  const counts = <T>(title: string, topic: string, rows: Record<string, (msg: T) => string>) => {
    const values = readout(Object.keys(rows));
    const box = panel(title, values.root);
    const render = () => {
      const msg = store.get<T>(topic);
      const stale = store.age(topic) > config.stale_after;
      text(box.meta, stale ? "Raw counts · Stale" : "Raw counts");
      for (const [name, read] of Object.entries(rows)) values.set(name, msg ? read(msg) : "—", stale ? "dim" : "");
    };
    return { root: box.root, values, render };
  };
  const pairs = {
    "Encoder 1 / 2": (m: WristReadings) => `${m.quad_1} / ${m.quad_2}`,
    "Current 1 / 2": (m: WristReadings) => `${m.current_1} / ${m.current_2}`,
  };
  const wrist = counts<WristReadings>("Wrist", t.wrist, pairs);
  const base = counts<BaseReadings>("Base", t.base, {
    "Encoder 1 / 2": (m) => `${m.quad_1} / ${m.quad_2}`,
    Current: (m) => String(m.current),
  });
  const gripper = counts<GripperReadings>("Gripper", t.gripper, pairs);
  const board = readout(["Board"]);
  gripper.root.append(board.root);

  const root = el("div", { class: "stack" }, odrive.root, wrist.root, base.root, gripper.root);

  function render() {
    for (const { axis, state, values } of axes) {
      const last = heard.get(axis);
      const stale = !last || (performance.now() - last.at) / 1000 > config.stale_after;
      const [label, level] = last?.status.heartbeat_lost ? ["Heartbeat lost", "bad"]
        : stale ? ["Stale", "dim"] : last.status.ready ? ["Ready", "ok"] : ["Not ready", "warn"];
      text(state, label);
      state.className = `dot live ${level}`;
      values.set("Axis state", last ? String(last.status.axis_state) : "—", stale ? "dim" : "");
      values.set("Axis error", last ? String(last.status.axis_error) : "—", stale ? "dim" : last.status.axis_error ? "bad" : "");
    }

    wrist.render();
    base.render();
    gripper.render();
    const health = store.get<CanHealth>(t.can_health)?.boards.find((b) => b.name === "gripper");
    board.set("Board", health ? BOARD_STATES[health.state] : "—", health?.state === 1 ? "ok" : "dim");
  }
  return { root, render };
}
