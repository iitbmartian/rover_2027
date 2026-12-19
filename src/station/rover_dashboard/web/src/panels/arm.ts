import type { App, Panel } from "../app";
import { config } from "../config";
import type { ArmStatus, JointState, OdriveAxisState, Stm32BoardState } from "../data/types";
import { number } from "../ui/format";
import { el, panel, readout, text } from "../ui/dom";
import "./arm.css";

const CLOSED_LOOP = 8; // ODrive axis state that takes commands
const MOTORS: [string, string, string][] = [ // name in arm/motor_command, shown as, unit
  ["shoulder", "Shoulder", "rad/s"], ["elbow", "Elbow", "rad/s"], ["wrist_l", "Wrist left", ""],
  ["wrist_r", "Wrist right", ""], ["base_1", "Base 1", ""], ["base_2", "Base 2", ""],
];

/** What arm_joint_control asks of each motor. It goes quiet while the arm rests. */
export function armCommandPanel(app: App): Panel {
  const { store } = app;
  const t = config.topics;
  const command = panel("Command");
  const targets = readout(MOTORS.map(([, label]) => label));
  command.root.append(targets.root);

  function render() {
    const msg = store.get<JointState>(t.arm_command);
    const old = store.age(t.arm_command) > config.stale_after;
    text(command.meta, !msg ? "No command yet" : old ? "At rest" : "Moving");
    for (const [name, label, unit] of MOTORS) {
      const i = msg?.name.indexOf(name) ?? -1;
      targets.set(label, i < 0 ? "—" : number(msg!.velocity[i], 2, unit), old ? "dim" : "sel");
    }
  }
  return { root: command.root, render };
}

export function armStatusPanel(app: App): Panel {
  const { store } = app;
  const t = config.topics;
  const overall = readout(["Mode", "Brake", "Takes commands", "Waiting"]);
  const axes = ([["shoulder", t.shoulder], ["elbow", t.elbow]] as const).map(([axis, topic]) => {
    const state = el("span");
    const values = readout(["Position", "Velocity", "Axis state", "Axis error"]);
    const name = axis.charAt(0).toUpperCase() + axis.slice(1);
    const root = el("div", { class: "axis" }, el("header", {}, el("b", {}, name), state), values.root);
    return { topic, state, values, root };
  });
  const boards = ([["Wrist", t.wrist], ["Base", t.base]] as const).map(([title, topic]) => {
    const values = readout(["Encoder 1 / 2", "Current 1 / 2", "Limit switches"]);
    const box = panel(title, values.root);
    return { topic, values, box };
  });
  const root = el("div", { class: "stack" },
    panel("Arm", overall.root).root,
    panel("ODrive axes", ...axes.map((a) => a.root)).root,
    ...boards.map((b) => b.box.root));

  function render() {
    const arm = store.get<ArmStatus>(t.arm_state);
    overall.set("Mode", arm?.mode || "—");
    overall.set("Brake", !arm ? "—" : arm.brake ? "engaged" : "released", arm?.brake ? "warn" : "");
    overall.set("Takes commands", !arm ? "—" : arm.ready_boards.join(", ") || "none", arm?.ready_boards.length ? "ok" : "dim");
    overall.set("Waiting", !arm ? "—" : arm.waiting.join("; ") || "none", arm?.waiting.length ? "warn" : "dim");
    for (const { topic, state, values } of axes) {
      const msg = store.get<OdriveAxisState>(topic);
      const stale = store.age(topic) > config.stale_after;
      const [label, level] = !msg ? ["No data", "dim"] : stale ? ["Stale", "dim"]
        : msg.axis_error > 0 ? ["Error", "bad"] : msg.axis_state === CLOSED_LOOP ? ["Ready", "ok"] : ["Not ready", "warn"];
      text(state, label);
      state.className = `dot live ${level}`;
      const old = stale ? "dim" : "";
      values.set("Position", msg ? number(msg.position_estimate, 2, "turns") : "—", old);
      values.set("Velocity", msg ? number(msg.velocity_estimate, 2, "turn/s") : "—", old);
      values.set("Axis state", msg && msg.axis_state >= 0 ? String(msg.axis_state) : "—", old);
      values.set("Axis error", msg && msg.axis_error >= 0 ? `0x${msg.axis_error.toString(16)}` : "—",
        stale ? "dim" : msg && msg.axis_error > 0 ? "bad" : "");
    }
    for (const { topic, values, box } of boards) {
      const msg = store.get<Stm32BoardState>(topic);
      const stale = store.age(topic) > config.stale_after;
      text(box.meta, !msg ? "No data" : stale ? "Stale" : "");
      const pair = (key: "angle" | "current") => `${number(msg!.motor1[key], 0)} / ${number(msg!.motor2[key], 0)}`;
      const pressed = !msg ? [] : ([["motor1", "limit1"], ["motor1", "limit2"], ["motor2", "limit1"], ["motor2", "limit2"]] as const)
        .filter(([m, l]) => msg[m][l] === 1).map(([m, l]) => `${m.slice(-1)}.${l.slice(-1)}`);
      values.set("Encoder 1 / 2", msg ? pair("angle") : "—", stale ? "dim" : "");
      values.set("Current 1 / 2", msg ? pair("current") : "—", stale ? "dim" : "");
      values.set("Limit switches", !msg ? "—" : pressed.length ? `pressed: ${pressed.join(", ")}` : "free", stale ? "dim" : pressed.length ? "warn" : "");
    }
  }
  return { root, render };
}
