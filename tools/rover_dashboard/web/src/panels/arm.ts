import type { App, Panel } from "../app";
import { config } from "../config";
import type { ArmStatus, DiagnosticArray, JointState, OdriveBoardState, Stm32BoardState } from "../data/types";
import { number } from "../ui/format";
import { el, panel, readout, text } from "../ui/dom";
import "./arm.css";

const CLOSED_LOOP = 8; // ODrive axis state that takes commands
const JOINTS: [string, string, string][] = [ // name in arm/joint_cmd, shown as, unit
  ["shoulder_pitch_joint", "Shoulder", "rad/s"], ["elbow_pitch_joint", "Elbow", "rad/s"],
];
const MOTORS: [string, string, string][] = [ // name in arm/motor_command, shown as, unit
  ["wrist_l", "Wrist left", ""],
  ["wrist_r", "Wrist right", ""], ["base_1", "Base 1", ""], ["base_2", "Base 2", ""],
];

/** What arm_joint_control asks of each motor and joint. It goes quiet while the arm rests. */
export function armCommandPanel(app: App): Panel {
  const { store } = app;
  const t = config.topics;
  const command = panel("Command");
  const targets = readout([...JOINTS, ...MOTORS].map(([, label]) => label));
  command.root.append(targets.root);

  function render() {
    let seen = false;
    let moving = false;
    for (const [topic, rows] of [[t.arm_joint_command, JOINTS], [t.arm_command, MOTORS]] as const) {
      const msg = store.get<JointState>(topic);
      const old = store.age(topic) > config.stale_after;
      seen ||= !!msg;
      moving ||= !!msg && !old;
      for (const [name, label, unit] of rows) {
        const i = msg?.name.indexOf(name) ?? -1;
        targets.set(label, i < 0 ? "—" : number(msg!.velocity[i], 2, unit), old ? "dim" : "sel");
      }
    }
    text(command.meta, !seen ? "No command yet" : moving ? "Moving" : "At rest");
  }
  return { root: command.root, render };
}

export function armStatusPanel(app: App): Panel {
  const { store } = app;
  const t = config.topics;
  const overall = readout(["Mode", "Brake", "Takes commands", "Waiting"]);
  const axes = ([["shoulder", t.shoulder], ["elbow", t.elbow]] as const).map(([axis, topic]) => {
    const state = el("span");
    const values = readout(["Mode", "Angle", "Axis state", "Axis error"]);
    const name = axis.charAt(0).toUpperCase() + axis.slice(1);
    const root = el("div", { class: "axis" }, el("header", {}, el("b", {}, name), state), values.root);
    return { joint: `${axis}_pitch_joint`, topic, state, values, root };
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
    const health = store.get<DiagnosticArray>(t.arm_joint_health);
    const silent = store.age(t.arm_joint_health) > config.stale_after;
    for (const { joint, topic, state, values } of axes) {
      const row = health?.status.find((s) => s.name === joint);
      const said = (key: string) => row?.values.find((v) => v.key === key)?.value ?? "";
      const angle = said("zero") === "true" ? Number(said("position")) : NaN;
      values.set("Mode", [said("mode"), said("reason")].filter(Boolean).join(": ") || "—",
        silent ? "dim" : row && row.level > 1 ? "bad" : said("reason") ? "warn" : "");
      values.set("Angle", Number.isFinite(angle) ? number(angle, 3, "rad") : "—", silent ? "dim" : "");
      const msg = store.get<OdriveBoardState>(topic);
      const stale = store.age(topic) > config.stale_after;
      const [label, level] = !msg ? ["No data", "dim"] : stale ? ["Stale", "dim"]
        : msg.axis_error > 0 ? ["Error", "bad"] : msg.axis_state === CLOSED_LOOP ? ["Moves", "ok"] : ["At rest", "dim"];
      text(state, label);
      state.className = `dot live ${level}`;
      const old = stale ? "dim" : "";
      values.set("Axis state", msg && msg.axis_state >= 0 ? String(msg.axis_state) : "—", old);
      values.set("Axis error", msg && msg.axis_error >= 0 ? `0x${msg.axis_error.toString(16)}` : "—",
        stale ? "dim" : msg && msg.axis_error > 0 ? "bad" : "");
    }
    for (const { topic, values, box } of boards) {
      const msg = store.get<Stm32BoardState>(topic);
      const stale = store.age(topic) > config.stale_after;
      text(box.meta, !msg ? "No data" : stale ? "Stale" : "");
      const counts = () => `${number(msg!.motor1.encoder.count, 0)} / ${number(msg!.motor2.encoder.count, 0)}`;
      const amps = () => `${number(msg!.motor1.current, 1)} / ${number(msg!.motor2.current, 1, "A")}`;
      const pressed = !msg ? [] : ([["motor1", "limit1"], ["motor1", "limit2"], ["motor2", "limit1"], ["motor2", "limit2"]] as const)
        .filter(([m, l]) => msg[m][l] === 1).map(([m, l]) => `${m.slice(-1)}.${l.slice(-1)}`);
      values.set("Encoder 1 / 2", msg ? counts() : "—", stale ? "dim" : "");
      values.set("Current 1 / 2", msg ? amps() : "—", stale ? "dim" : "");
      values.set("Limit switches", !msg ? "—" : pressed.length ? `pressed: ${pressed.join(", ")}` : "free", stale ? "dim" : pressed.length ? "warn" : "");
    }
  }
  return { root, render };
}
