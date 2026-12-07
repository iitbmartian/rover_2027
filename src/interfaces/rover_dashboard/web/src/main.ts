// Top bar, keys, event log and the one render loop.
import "@fontsource/source-sans-3/400.css";
import "@fontsource/source-sans-3/600.css";
import "@fontsource/source-sans-3/700.css";
import "@fontsource/b612/400.css";
import "./ui/style.css";
import type { App } from "./app";
import { config } from "./config";
import { MockSource, type Scenario } from "./data/mock";
import { Store } from "./data/store";
import { BOARD_STATES, type Bool, type CanHealth, type LinkStats, type Text } from "./data/types";
import { CHOICES, SCREENS } from "./panels";
import { listenToArm } from "./panels/arm";
import { mainCamera } from "./panels/camera";
import { button, el, text } from "./ui/dom";
import { Countdown } from "./ui/timer";
import { workspace } from "./ui/workspace";
import "./panels/arm.css";
import "./panels/autonomy.css";
import "./panels/systems.css";

const t = config.topics;
const params = new URLSearchParams(location.search);
const source = new MockSource((params.get("scenario") ?? "normal") as Scenario);
const store = new Store(source, Object.values(t), () => performance.now());
const countdown = new Countdown(() => performance.now());

const app: App = {
  source,
  store,
  drive: { input: "keyboard", scale: config.speed_scale },
  cameras: new Set(),
  linkLost: () => store.silence() > config.link_lost_after,
  async request(service, request) {
    const reply = await source.call(service, request);
    store.log(reply.message, reply.success ? "info" : "warn");
  },
};
const state = app.drive;
listenToArm(app);

const screens = Object.keys(SCREENS).map((name) => ({ name, view: workspace(app, name) }));
let current = 0;
let editing = false;
const toggleEstop = () => source.publish(t.estop_request, { data: !store.get<Bool>(t.estop)?.data });
const estop = button("E-stop (X)", toggleEstop, "estop");
const tabs = screens.map(({ name }, i) => {
  const tab = button(name, () => show(i));
  tab.append(el("small", {}, `F${i + 1}`));
  return tab;
});
const stat = (name: string) => {
  const value = el("b");
  return { value, root: el("span", {}, el("span", { class: "dim" }, name), value) };
};
const latency = stat("Latency"), loss = stat("Loss"), link = stat("Link");

const minutes = el("input", {
  type: "number", min: "1", max: "999", step: "1", value: String(config.timer_minutes), "aria-label": "Timer minutes",
});
const timeLeft = el("b", { class: "time" });
const startStop = button("Start", () =>
  countdown.state === "running" ? countdown.pause() : countdown.start(Number(minutes.value)));
const resetTimer = button("Reset", () => countdown.reset());
const minutesBox = el("label", {}, minutes, " min");
const timer = el("div", { class: "timer" }, el("span", { class: "dim" }, "Timer"), minutesBox, timeLeft, startStop, resetTimer);
let timerState = countdown.state;
const adder = el("select", { "aria-label": "Add panel" },
  el("option", { value: "" }, "Add panel"),
  ...CHOICES.map((c, i) => el("option", { value: String(i) }, c.label)));
adder.addEventListener("change", () => {
  if (adder.value) screens[current].view.add(Number(adder.value));
  adder.value = "";
  adder.blur();
});
const resetLayout = button("Reset layout", () => screens[current].view.reset());
const editButton = button("Unlock layout", () => setEditing(!editing));
const editTools = el("div", { class: "edit-tools" }, adder, resetLayout);
editTools.hidden = true;
const banner = el("div", { class: "banner", role: "alert" },
  el("strong"), "The rover stops itself when the link drops. When it returns, release the E-stop, then drive.");

function setEditing(on: boolean) {
  editing = on;
  editTools.hidden = !on;
  // the button says what it will do; highlighted while the layout is open to changes
  text(editButton, on ? "Lock layout" : "Unlock layout");
  editButton.classList.toggle("sel", on);
  for (const { view } of screens) view.setEditing(on);
}

const topbar = el("div", { class: "topbar" },
  estop,
  el("nav", {}, ...tabs),
  editButton,
  el("div", { class: "stats" }, el("span", { class: "warn" }, "Mock data"), latency.root, loss.root, link.root), timer);
const main = el("main", {}, ...screens.map(({ view }) => view.root), banner, editTools);
document.querySelector("#app")!.append(topbar, main);

function show(index: number) {
  current = index;
  screens.forEach(({ view }, i) => (view.root.hidden = i !== index));
  screens[index].view.open();
  tabs.forEach((tab, i) => tab.setAttribute("aria-pressed", String(i === index)));
}

// -- keys ---------------------------------------------------------------------
const held = new Set<string>();

function release() {
  held.clear();
}

addEventListener("keydown", (event) => {
  if (event.ctrlKey || event.altKey || event.metaKey) return;
  const key = event.key.length === 1 ? event.key.toLowerCase() : event.key;
  const fkey = /^F([1-5])$/.exec(key);
  // while typing or choosing from a list, only the screen keys and the E-stop act
  if ((event.target === minutes || event.target instanceof HTMLSelectElement) && !fkey && key !== "x") {
    if (key === "Enter" && event.target === minutes) {
      countdown.start(Number(minutes.value));
      minutes.blur();
    }
    return;
  }
  if (fkey) show(Number(fkey[1]) - 1);
  else if (["w", "a", "s", "d", "Shift"].includes(key)) held.add(key);
  else if (event.repeat) return;
  else if (key === "x") toggleEstop();
  else if (key === " ") release();
  else if (key === "j") {
    release();
    state.input = state.input === "keyboard" ? "joystick" : "keyboard";
  } else if (key >= "1" && key <= String(config.modes.length)) {
    source.publish(t.steer_mode, { data: config.modes[Number(key) - 1] });
  } else if (key === "+" || key === "=" || key === "-") {
    const step = key === "-" ? -config.speed_scale_step : config.speed_scale_step;
    state.scale = Math.round(Math.min(1, Math.max(0.1, state.scale + step)) * 10) / 10;
  } else if (key === "l") {
    release();
    setEditing(!editing);
  } else if (key === "Tab") {
    const slot = mainCamera(app);
    const n = config.cameras.length;
    if (slot) {
      const now = config.cameras.findIndex((c) => c.id === slot.camera);
      slot.camera = config.cameras[(now + (event.shiftKey ? n - 1 : 1)) % n].id;
    }
  } else return;
  event.preventDefault();
});
addEventListener("keyup", (event) => {
  const key = event.key.length === 1 ? event.key.toLowerCase() : event.key;
  held.delete(key);
});
// a key released while the window has no focus is never reported
addEventListener("blur", release);
minutes.addEventListener("focus", release);

// -- events the rover reports -------------------------------------------------
let seen: { estop?: boolean; mode?: string; lost?: boolean; boards: Map<string, number> } = { boards: new Map() };
function watch() {
  const stop = store.get<Bool>(t.estop)?.data;
  const mode = store.get<Text>(t.steer_mode)?.data;
  const lost = app.linkLost() && store.silence() < Infinity;
  if (stop !== seen.estop && seen.estop !== undefined) {
    store.log(stop ? "E-stop active" : "E-stop released", stop ? "bad" : "info");
  }
  if (mode !== seen.mode && seen.mode !== undefined) store.log(`Steering mode: ${mode}`);
  if (lost !== !!seen.lost) store.log(lost ? "Link lost" : "Link back", lost ? "bad" : "info");
  for (const board of store.get<CanHealth>(t.can_health)?.boards ?? []) {
    const before = seen.boards.get(board.name);
    if (before !== undefined && before !== board.state)
      store.log(`Board ${board.name}: ${BOARD_STATES[board.state]}`, board.state === 3 ? "bad" : "info");
    seen.boards.set(board.name, board.state);
  }
  seen = { estop: stop, mode, lost, boards: seen.boards };
}

// -- clocks -------------------------------------------------------------------
let last = performance.now();
setInterval(() => {
  // send while held, and once more as zero: if this stops, the rover stops by its command timeout
  if (state.input === "keyboard" && held.size) {
    const axis = (plus: string, minus: string) => Number(held.has(plus)) - Number(held.has(minus));
    source.publish(t.keys, { fwd: axis("w", "s"), turn: axis("a", "d"), boost: held.has("Shift"), scale: state.scale });
  }
  const now = performance.now();
  source.step(Math.min(0.2, (now - last) / 1000));
  last = now;
}, 50);

function frame() {
  watch();
  const lost = app.linkLost();
  const stop = store.get<Bool>(t.estop)?.data;
  main.classList.toggle("stale", lost);
  // the button itself shows what the rover reports
  const stopped = !lost && !!stop;
  text(estop, stopped ? "E-stop on, release (X)" : "E-stop (X)");
  estop.classList.toggle("on", stopped);
  banner.hidden = !lost;
  if (lost) text(banner.firstElementChild!, `Link lost ${Math.round(store.silence()) || 0} s ago`);
  const stats = store.get<LinkStats>(t.link);
  text(latency.value, lost || !stats ? "no reply" : `${stats.latency} ms`);
  text(loss.value, lost || !stats ? "—" : `${Math.round(stats.loss * 100)} %`);
  text(link.value, !stats ? "—" : `${lost ? 0 : stats.use} / ${stats.rated} Mbit/s`);
  const now = countdown.state;
  if (now === "done" && timerState !== "done") store.log("Timer finished", "bad");
  timerState = now;
  minutesBox.hidden = now !== "idle";
  timeLeft.hidden = now === "idle";
  const seconds = Math.ceil(countdown.remaining());
  text(timeLeft, now === "done" ? "Time up" : `${Math.floor(seconds / 60)}:${String(seconds % 60).padStart(2, "0")}`);
  timer.classList.toggle("done", now === "done");
  text(startStop, now === "running" ? "Pause" : now === "paused" ? "Resume" : "Start");
  startStop.disabled = now === "done";
  screens[current].view.render();
  requestAnimationFrame(frame);
}

show(Math.max(0, screens.findIndex(({ name }) => name.toLowerCase() === params.get("screen"))));
requestAnimationFrame(frame);
