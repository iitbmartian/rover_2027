// The wheel bench: duty runs and angle and speed setpoints for each wheel. Polling /api/bench is
// the deadman, so it runs only while this panel is on screen.
import type { App, Panel } from "../app";
import { type BenchState, NOT_RUNNING, readNumber } from "../data/launcher";
import { button, el, text } from "../ui/dom";
import type { Context } from ".";
import { notice } from "./launch";

type Mode = "duty" | "loops";
const WHEELS = ["fl", "fr", "bl", "br"];
const POLL = 200; // ms
const shown = new Set<() => boolean>();
/** True while a bench panel is on screen: typing and Space then belong to it, not to driving. */
export const benchShown = () => [...shown].some((visible) => visible());

export function benchPanel(app: App, { visible }: Context): Panel {
  const { launcher, store } = app;
  let mode: Mode = "duty";
  let data: BenchState | undefined;
  let failure = "";
  let busy = false;
  let last = 0, rendered = 0;

  const say = (wheel: string, words: string) => text(cards[wheel].message, words);
  const send = async (wheel: string | null, path: string, body: object) => {
    try {
      await launcher.post(`/api/bench/${path}`, body);
      if (wheel) say(wheel, "");
      return true;
    } catch (error) {
      if (wheel) say(wheel, (error as Error).message);
      else store.log((error as Error).message, "warn");
      return false;
    }
  };
  const stopAll = () => send(null, "stop", { wheel: null });
  /** Plain stops, no automatic brake: for when the operator looks away. */
  const stopActive = () => {
    for (const [wheel, now] of Object.entries(data?.wheels ?? {})) {
      if (!now.active) continue;
      now.active = false;
      send(null, "stop", { wheel });
    }
  };

  function card(wheel: string) {
    const lines = el("pre", { class: "bench-lines" });
    const message = el("span", { class: "bad" });
    const field = (name: string, value: string) => ({ name, input: el("input", { value, size: "6", "aria-label": `${wheel} ${name}` }) });
    const row = (fields: ReturnType<typeof field>[], buttons: [string, () => void][], stop: boolean) => {
      const root = el("div", { class: "bench-row" },
        ...fields.flatMap((f) => [el("label", {}, f.name, " ", f.input)]),
        el("div", { class: "buttons" }, ...buttons.map(([label, act]) => button(label, act)),
          ...(stop ? [button("Stop", () => { send(wheel, "stop", { wheel }); }, "bad")] : [])));
      return root;
    };
    const num = (f: ReturnType<typeof field>) => readNumber(f.name, f.input.value);
    const drive = field("drive", "0.20"), steer = field("steer", "0.20"), secs = field("s", "2");
    const theta = field("theta deg", "0"), omega = field("omega rad/s", "0.0");
    const attempt = (act: () => Promise<unknown> | void) => {
      try {
        const done = act();
        if (done) done.catch(() => undefined);
      } catch (error) {
        say(wheel, (error as Error).message);
      }
    };
    const duty = (what: "drive" | "steer" | "both") => attempt(() => {
      if (data?.blocker) throw new Error(data.blocker);
      if (data?.brake) throw new Error("the brake is engaged");
      return send(wheel, "duty", {
        wheel, drive: what !== "steer" ? num(drive) : 0, steer: what !== "drive" ? num(steer) : 0, seconds: num(secs),
      });
    });
    const setpoint = (what: "angle" | "speed" | "both") => attempt(async () => {
      if (data?.blocker) throw new Error(data.blocker);
      const body = { wheel, theta_deg: what !== "speed" ? num(theta) : null, omega: what !== "angle" ? num(omega) : null };
      if (await send(wheel, "setpoint", body) && data?.brake !== false) say(wheel, "the brake is engaged: the loops hold");
    });
    const dutyRow = row([drive, steer, secs], [["Drive", () => duty("drive")], ["Steer", () => duty("steer")], ["Both", () => duty("both")]], true);
    const loopRow = row([theta, omega], [["Send theta", () => setpoint("angle")], ["Send omega", () => setpoint("speed")], ["Send both", () => setpoint("both")]], true);
    const root = el("section", { class: "panel bench-card" },
      el("header", {}, el("h2", {}, wheel)),
      lines, dutyRow, loopRow,
      el("div", { class: "buttons" }, button("Check sensors", () => { send(wheel, "check", { wheel }); }), message));
    return { root, lines, message, dutyRow, loopRow };
  }
  const cards = Object.fromEntries(WHEELS.map((w) => [w, card(w)]));

  const stopButton = button("STOP ALL (Space)", () => { stopAll(); }, "bad big");
  const modeButton = (label: string, to: Mode) => button(label, async () => {
    if (mode === to) return;
    if (!confirm("This restarts what runs on the Pi. Continue?")) return;
    mode = to;
    data = undefined;
    try {
      await launcher.post("/api/action", { action: to === "duty" ? "bench" : "bench_loops" });
    } catch (error) {
      store.log((error as Error).message, "warn");
      failure = (error as Error).message;
    }
    launcher.refresh();
  });
  const duty = modeButton("Duty", "duty"), loops = modeButton("Angle and speed", "loops");
  const brakeText = el("b");
  const limits = el("span", { class: "meta" });
  const banner = el("div", { class: "bench-banner", role: "alert" });
  const body = el("div", { class: "column" },
    el("div", { class: "buttons" }, stopButton, duty, loops, limits,
      el("span", { class: "grow" }),
      brakeText, button("Engage brake", () => brake(true)), button("Release brake", () => brake(false))),
    banner,
    el("div", { class: "bench-grid" }, ...WHEELS.map((w) => cards[w].root)));
  const missing = notice(app);
  const root = el("section", { class: "panel" }, body, missing);

  async function brake(engage: boolean) {
    try {
      const reply = await launcher.post<{ message: string }>("/api/brake", { engage });
      store.log(reply.message);
    } catch (error) {
      store.log((error as Error).message, "warn");
    }
  }

  async function poll() {
    busy = true;
    const asked = mode;
    try {
      const reply = await launcher.get<BenchState>(`/api/bench?mode=${asked}`);
      if (asked === mode) data = reply;
      failure = "";
    } catch (error) {
      failure = (error as Error).message;
    } finally {
      busy = false;
    }
  }

  // looking away: the window loses focus, the tab is hidden, or the screen is left (nothing renders any more)
  const away = () => stopActive();
  const watchdog = setInterval(() => {
    if (performance.now() - rendered > 2 * POLL + 300) away();
  }, 300);
  const hidden = () => document.hidden && away();
  addEventListener("blur", away);
  document.addEventListener("visibilitychange", hidden);
  const keys = (event: KeyboardEvent) => {
    if (!visible() || (event.key !== " " && event.key !== "Escape") || event.repeat) return;
    event.preventDefault();
    stopAll();
  };
  addEventListener("keydown", keys);
  shown.add(visible);

  function render() {
    rendered = performance.now();
    const here = launcher.available;
    body.hidden = !here || !data;
    missing.hidden = !body.hidden;
    if (here && !document.hidden && !busy && rendered - last >= POLL) {
      last = rendered;
      poll();
    }
    if (!here || !data) {
      text(missing, here && !failure ? "Asking the server..." : failure || NOT_RUNNING);
      return;
    }
    duty.setAttribute("aria-pressed", String(mode === "duty"));
    loops.setAttribute("aria-pressed", String(mode === "loops"));
    const b = data.brake;
    text(brakeText, (b === null ? "brake: not heard" : b ? "BRAKE ENGAGED" : "brake released") +
      (data.brake_answer ? `  (${data.brake_answer})` : ""));
    brakeText.className = b === false ? "ok" : "bad";
    text(limits, mode === "duty" ? `max duty ${data.max_duty}` : `steer limit ${data.steer_limit_deg} deg, max ${data.max_wheel_speed} rad/s`);
    const words = failure || data.blocker;
    text(banner, words);
    banner.hidden = !words;
    for (const wheel of WHEELS) {
      const now = data.wheels[wheel], c = cards[wheel];
      c.root.hidden = !now;
      if (!now) continue;
      text(c.lines, now.lines.join("\n"));
      c.root.classList.toggle("active", now.active);
      c.dutyRow.hidden = mode !== "duty";
      c.loopRow.hidden = mode !== "loops";
    }
  }

  return {
    root,
    render,
    dispose() {
      clearInterval(watchdog);
      removeEventListener("blur", away);
      document.removeEventListener("visibilitychange", hidden);
      removeEventListener("keydown", keys);
      shown.delete(visible);
      away();
    },
  };
}
