// Top bar, keys, event log and the one render loop.
import "@fontsource/source-sans-3/400.css";
import "@fontsource/source-sans-3/600.css";
import "@fontsource/source-sans-3/700.css";
import "@fontsource/b612/400.css";
import "./ui/style.css";
import type { App } from "./app";
import { config, heartbeatTopic } from "./config";
import { FoxgloveSource } from "./data/foxglove";
import { Launcher, takeKey, withoutKey } from "./data/launcher";
import { MockSource, type Scenario } from "./data/mock";
import { type DriveKey, KeySender, NavRemote } from "./data/control";
import { Navigation } from "./data/navigation";
import { Store } from "./data/store";
import { BOARD_STATES, type Bool, type LinkStats, type Text } from "./data/types";
import { CHOICES, PANELS, SCREENS } from "./panels";
import { batteryWords, heardHealth } from "./panels/health";
import { mainCamera } from "./panels/camera";
import { benchRunning, benchShown } from "./panels/bench";
import { canBoards } from "./panels/systems";
import { type Action, Bindings, keyName, normalise } from "./ui/bindings";
import { controls } from "./ui/controls";
import { button, el, text } from "./ui/dom";
import { modeSwitch } from "./ui/mode";
import { openWindow } from "./ui/popout";
import { soundSwitch } from "./ui/sounds";
import { Countdown } from "./ui/timer";
import { workspace } from "./ui/workspace";
import "./panels/arm.css";
import "./panels/autonomy.css";
import "./panels/launch.css";
import "./panels/systems.css";

const t = config.topics;
const LAUNCHER_SCREENS = ["Launch", "Bench", "Health", "Parameters"];
const params = new URLSearchParams(location.search);
// live data from the bridge; ?source=mock or ?scenario= shows the made up rover instead
const mock = params.get("source") === "mock" || params.has("scenario")
  ? new MockSource((params.get("scenario") ?? "normal") as Scenario)
  : undefined;
const sent = {
  [t.keys]: "sensor_msgs/msg/Joy",
  [t.mode_request]: "std_msgs/msg/String",
  [t.goal_pose]: "geometry_msgs/msg/PoseStamped",
};
const source = mock ?? new FoxgloveSource(
  params.get("bridge") ?? `ws://${location.hostname}:${config.bridge_port}`, sent);
// only what is reported is listened to: hearing our own commands would hide a lost link
const commands = [...Object.keys(sent), t.camera_aim_request];
const reported = Object.values(t).filter((topic) => !commands.includes(topic));
const images = config.cameras.flatMap((c) => (c.image ? [c.image] : []));
const store = new Store(source, [...reported, ...images, ...config.boards.map(heartbeatTopic)], () => performance.now());
// wall clock and kept in the browser, so that every window counts the same time
const countdown = new Countdown(() => Date.now());
countdown.load(localStorage.getItem("timer"));
const keepTimer = (change: () => void) => {
  change();
  localStorage.setItem("timer", countdown.save());
};

const capital = (word: string) => word.charAt(0).toUpperCase() + word.slice(1);
const group = (name: string, entries: [string, string][]): Action[] =>
  entries.map(([id, label]) => ({ id, label, group: name }));
const bindings = new Bindings([
  ...group("Driving", [["forward", "Forward"], ["back", "Reverse"], ["left", "Left"], ["right", "Right"],
    ["boost", "Boost, while held"], ["stop", "Stop driving"], ["brake", "Brake and release"],
    ["faster", "Speed up"], ["slower", "Speed down"], ["input", "Keyboard or joystick"]]),
  ...group("Steering mode", config.modes.map((mode, i): [string, string] => [`mode_${i + 1}`, capital(mode)])),
  ...group("Screens and view", [
    ...Object.keys(SCREENS).map((name, i): [string, string] => [`screen_${i + 1}`, `${name} screen`]),
    ["next_camera", "Next camera, Shift for previous"], ["layout", "Lock or unlock the layout"],
    ["help", "Show these controls"]]),
], config.bindings, localStorage);

// the server of `rover up` gives its port and token in the address once; the browser keeps them
const launcher = new Launcher(takeKey(location.hash, localStorage));
if (location.hash.includes("launcher=")) history.replaceState(null, "", location.pathname + location.search + withoutKey(location.hash));
const sender = new KeySender(launcher, (reason) => store.log(`Not driving: ${reason}`, "warn"));
const app: App = {
  mock: !!mock,
  bindings,
  launcher,
  navigation: new Navigation(source, store, () => performance.now(), launcher.available ? new NavRemote(launcher) : undefined),
  source,
  store,
  drive: { input: "keyboard", scale: config.speed_scale },
  cameras: new Set(),
  linkLost: () => store.silence() > config.link_lost_after,
  chooseMode(name) {
    if (!launcher.available) source.publish(t.mode_request, { data: name });
    else launcher.post("/api/drive/mode", { mode: name }).catch((error) => store.log((error as Error).message, "warn"));
  },
  async request(service, request) {
    const reply = await source.call(service, request);
    store.log(reply.message, reply.success ? "info" : "warn");
  },
};
const state = app.drive;
app.navigation.autonomous = !!localStorage.getItem("autonomous");
const mode = modeSwitch(app);

// a window popped out of another shows one panel (?pop=) or a screen with a layout of its own (?win=)
const popped = params.get("pop");
const single = popped && popped in PANELS ? popped : undefined;
const shownCamera = config.cameras.find((c) => c.id === params.get("camera"));
const screens = single
  ? [{
      name: shownCamera?.name ?? PANELS[single].title,
      view: workspace(app, `pop:${single}:${shownCamera?.id ?? ""}`,
        [{ id: "pop", type: single, params: {
        camera: shownCamera?.id, hud: params.get("hud") === "1", topic: params.get("topic") ?? undefined,
      } }]),
    }]
  : Object.entries(SCREENS).map(([name, places]) => ({
      name,
      view: params.has("win") ? workspace(app, `${name}:window`, places, name) : workspace(app, name, places),
    }));
let current = 0;
let editing = false;
// the brake node takes a request and reports the result on its latched topic
// with the launcher server the request goes through it, else through the bridge (mock mode too)
async function toggleBrake() {
  if (!launcher.available) return app.request(config.services.brake_request, { data: !store.get<Bool>(t.brake)?.data });
  const now = launcher.state?.brake ?? store.get<Bool>(t.brake)?.data;
  try {
    store.log((await launcher.post<{ message: string }>("/api/brake", { engage: !now })).message);
  } catch (error) {
    store.log((error as Error).message, "warn");
  }
}
const brake = button("", toggleBrake, "brake");
const tabs = screens.map(({ name }, i) => {
  const tab = button(name, () => show(i));
  const key = el("small");
  const label = () => text(key, keyName(bindings.get(`screen_${i + 1}`)));
  bindings.onChange(label);
  label();
  tab.append(key);
  return tab;
});
const stat = (name: string) => {
  const value = el("b");
  return { value, root: el("span", {}, el("span", { class: "dim" }, name), value) };
};
const latency = stat("Latency"), loss = stat("Loss"), link = stat("Link"), battery = stat("Battery");

const minutes = el("input", {
  type: "number", min: "1", max: "999", step: "1", value: String(config.timer_minutes), "aria-label": "Timer minutes",
});
const timeLeft = el("b", { class: "time" });
const startStop = button("Start", () =>
  keepTimer(() => (countdown.state === "running" ? countdown.pause() : countdown.start(Number(minutes.value)))));
const resetTimer = button("Reset", () => keepTimer(() => countdown.reset()));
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
// a topic viewer can be added at any time, the layout need not be unlocked
const addTopic = button("+ Topic", () => screens[current].view.add(CHOICES.findIndex((c) => c.type === "topic")));
const newWindow = button("New window", () => {
  if (!openWindow({ screen: screens[current].name.toLowerCase(), win: "1" }))
    store.log("The browser blocked the new window, allow pop-ups", "warn");
});
editTools.hidden = true;
const advice = el("span");
const banner = el("div", { class: "banner", role: "alert" }, el("strong"), advice);

function setEditing(on: boolean) {
  editing = on;
  editTools.hidden = !on;
  // the button says what it will do; highlighted while the layout is open to changes
  text(editButton, on ? "Lock layout" : "Unlock layout");
  editButton.classList.toggle("sel", on);
  for (const { view } of screens) view.setEditing(on);
}

// a popped out window stays silent: the window it came from plays
const sounds = soundSwitch(launcher, benchShown, () => ({
  silence: store.silence(),
  brake: store.get<Bool>(t.brake)?.data,
  boards: canBoards(store).filter((b) => !b.stale && b.state !== 0).map((b): [string, boolean] => [b.name, b.state === 3]),
  ...heardHealth(store),
  ...launcher.heard(),
  bench: benchRunning(),
}));

const topbar = el("div", { class: "topbar" },
  brake,
  mode.root,
  single ? el("strong", {}, screens[0].name) : el("nav", {}, ...tabs),
  editButton,
  ...(single ? [] : [addTopic]),
  ...(single ? [] : [newWindow]),
  el("div", { class: "stats" }, ...(mock ? [el("span", { class: "warn" }, "Mock data")] : []), battery.root, latency.root, loss.root, link.root), ...(single ? [] : [sounds]), timer);
const help = controls(bindings, () => release());
const main = el("main", {}, ...screens.map(({ view }) => view.root), banner, editTools, ...help.nodes);
document.querySelector("#app")!.append(topbar, main);

function show(index: number) {
  if (!screens[index]) return;
  current = index;
  screens.forEach(({ view }, i) => (view.root.hidden = i !== index));
  screens[index].view.open();
  tabs.forEach((tab, i) => tab.setAttribute("aria-pressed", String(i === index)));
}

// -- keys ---------------------------------------------------------------------
// the keys that act while held, by the physical key, so that Shift cannot make a release go unnoticed
const held = new Map<string, string>();
const DRIVE = ["forward", "back", "left", "right", "boost"];
const holding = (action: string) => [...held.values()].includes(action);

/** Let go of everything. At once, not eased: it is called for a stop and when the window is left. */
function release() {
  if (held.size && launcher.available) sender.send({ keys: [], boost: false, scale: state.scale, stop: true });
  held.clear();
}

addEventListener("keydown", (event) => {
  if (event.ctrlKey || event.altKey || event.metaKey) return;
  if (help.take(event)) {
    event.preventDefault();
    return;
  }
  const action = bindings.actionFor(normalise(event.key));
  const screen = /^screen_(\d)$/.exec(action ?? "");
  // the bench panel has the keyboard: typing and Space are for it, only the screen keys still act
  if (benchShown()) {
    release();
    if (!screen) return;
  }
  // a field that takes text has the keyboard: an x typed there is no brake
  const typing = event.target instanceof HTMLInputElement && ["text", "search"].includes(event.target.type);
  if (typing && !screen) return;
  // while typing or choosing from a list, only the screen keys and the brake act
  if ((event.target === minutes || event.target instanceof HTMLSelectElement) && !screen && action !== "brake") {
    if (event.key === "Enter" && event.target === minutes) {
      keepTimer(() => countdown.start(Number(minutes.value)));
      minutes.blur();
    }
    return;
  }
  if (!action) return;
  const mode = /^mode_(\d)$/.exec(action);
  if (screen) show(Number(screen[1]) - 1);
  else if (DRIVE.includes(action)) {
    if (app.navigation.autonomous && !event.repeat && action !== "boost") store.log("Switch to Manual to drive", "warn");
    held.set(event.code, action);
  }
  else if (event.repeat) return;
  else if (action === "brake") toggleBrake();
  else if (action === "stop") release();
  else if (action === "input") {
    release();
    if (!launcher.available) state.input = state.input === "keyboard" ? "joystick" : "keyboard";
    else {
      // only one of them drives, so this starts or stops the joystick itself
      const joystick = state.input === "keyboard";
      store.log(joystick ? "Starting the joystick" : "Stopping the joystick");
      launcher.post("/api/input", { joystick }).then(() => launcher.refresh())
        .catch((error) => store.log((error as Error).message, "warn"));
    }
  } else if (mode) {
    app.chooseMode(config.modes[Number(mode[1]) - 1]);
  } else if (action === "faster" || action === "slower") {
    const step = action === "slower" ? -config.speed_scale_step : config.speed_scale_step;
    state.scale = Math.round(Math.min(1, Math.max(0.1, state.scale + step)) * 10) / 10;
  } else if (action === "layout") {
    release();
    setEditing(!editing);
  } else if (action === "help") {
    help.toggle();
  } else if (action === "next_camera") {
    const slot = mainCamera(app);
    const n = config.cameras.length;
    if (slot) {
      const now = config.cameras.findIndex((c) => c.id === slot.camera);
      slot.camera = config.cameras[(now + (event.shiftKey ? n - 1 : 1)) % n].id;
    }
  }
  event.preventDefault();
});
addEventListener("keyup", (event) => {
  held.delete(event.code);
});
// a key released while the window has no focus is never reported
addEventListener("blur", release);
minutes.addEventListener("focus", release);

if (launcher.available) {
  launcher.refresh();
  setInterval(() => document.hidden || launcher.refresh(), 1000);
}

// -- events the rover reports -------------------------------------------------
let seen: { brake?: boolean; mode?: string; lost?: boolean; boards: Map<string, number> } = { boards: new Map() };
function watch() {
  const stop = store.get<Bool>(t.brake)?.data;
  const mode = store.get<Text>(t.steer_mode)?.data;
  const lost = app.linkLost() && store.silence() < Infinity;
  if (stop !== seen.brake && seen.brake !== undefined) {
    store.log(stop ? "Brake on" : "Brake released", stop ? "bad" : "info");
  }
  if (mode !== seen.mode && seen.mode !== undefined) store.log(`Steering mode: ${mode}`);
  if (lost !== !!seen.lost) store.log(lost ? "Link lost" : "Link back", lost ? "bad" : "info");
  for (const board of canBoards(store)) {
    const before = seen.boards.get(board.name);
    if (before !== undefined && before !== board.state)
      store.log(`Board ${board.name}: ${BOARD_STATES[board.state]}`, board.state === 3 ? "bad" : "info");
    seen.boards.set(board.name, board.state);
  }
  seen = { brake: stop, mode, lost, boards: seen.boards };
}

// -- clocks -------------------------------------------------------------------
let last = performance.now();
let wasDriving = false;
let lastKeys = -Infinity;
setInterval(() => {
  // send while held, and once more as zero: if this stops, the rover stops by its command timeout
  const axis = (plus: string, minus: string) => Number(holding(plus)) - Number(holding(minus));
  const fwd = axis("forward", "back"), turn = axis("left", "right");
  const driving = state.input === "keyboard" && !app.navigation.autonomous && (fwd !== 0 || turn !== 0);
  if (launcher.available) {
    if (launcher.state) state.input = launcher.state.joystick ? "joystick" : "keyboard";
    const runs = !!(launcher.state?.parts.mobility || launcher.state?.parts.simulator);
    // now and then without a key: it keeps the sender ready, so that the first press acts at once
    const idle = runs && state.input === "keyboard" && !document.hidden && performance.now() - lastKeys > 10000;
    if (driving || wasDriving || idle) {
      const keys = (["forward", "back", "left", "right"] as DriveKey[]).filter((key) => driving && holding(key));
      sender.send({ keys, boost: holding("boost"), scale: state.scale, stop: false });
      lastKeys = performance.now();
    }
  } else if (driving || wasDriving) {
    source.publish(t.keys, {
      axes: driving ? [fwd, turn, state.scale] : [0, 0, state.scale], buttons: [Number(holding("boost"))],
    });
  }
  wasDriving = driving;
  const now = performance.now();
  mock?.step(Math.min(0.2, (now - last) / 1000));
  last = now;
}, 50);

function frame() {
  watch();
  const lost = app.linkLost();
  const stop = store.get<Bool>(t.brake)?.data;
  main.classList.toggle("stale", lost);
  // the button itself shows what the rover reports
  const stopped = !lost && !!stop;
  const stopKey = keyName(bindings.get("brake"));
  text(brake, stopped ? `Brake on, release (${stopKey})` : `Brake (${stopKey})`);
  brake.classList.toggle("on", stopped);
  // the screens that start the rover and test its wheels work without the stack's data: cover nothing there
  banner.hidden = !lost || LAUNCHER_SCREENS.includes(screens[current].name);
  if (lost) {
    const never = store.silence() === Infinity;
    text(banner.firstElementChild!, never ? "No data yet" : `Link lost ${Math.round(store.silence())} s ago`);
    text(advice, never
      ? app.launcher.available ? "Press Full stack on the Launch screen." : "Start the simulator or the rover."
      : "The rover stops itself when the link drops. When it returns, release the brake, then drive.");
  }
  const charge = batteryWords(store);
  battery.root.hidden = !charge; // nothing to say before the first word of a power box
  if (charge) {
    text(battery.value, charge.words);
    battery.value.className = charge.level;
  }
  const stats = store.get<LinkStats>(t.link);
  text(latency.value, lost ? "no reply" : stats ? `${stats.latency} ms` : "—");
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
  if (app.navigation.autonomous) release();
  mode.render();
  screens[current].view.render();
  app.navigation.dropUnwanted();
  requestAnimationFrame(frame);
}

// what another window of the dashboard changed
addEventListener("storage", (event) => {
  if (event.key === "timer") countdown.load(event.newValue);
  if (event.key === "bindings" || event.key === null) bindings.reload();
  if (event.key === "autonomous") app.navigation.autonomous = !!event.newValue;
});
show(Math.max(0, screens.findIndex(({ name }) => name.toLowerCase() === params.get("screen"))));
document.title = `${screens[current].name} - Rover base station`;
requestAnimationFrame(frame);
