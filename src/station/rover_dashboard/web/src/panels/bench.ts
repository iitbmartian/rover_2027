// The bench: any board by hand, raw, each with the same form, whose boxes the server gives
// (configs/bench/boards.yaml): motor1 and motor2 duty (sign: direction, size: PWM) or an ODrive axis's
// input_velocity, sent as typed. The server sends them as a goal of the bench node's bench/run; the
// node checks the limits and says the time left, who commands the board, and how the run ended.
// The readings are the raw fields of hw/<board>/state. Polling /api/bench is the deadman, so it
// runs only while this panel is on screen.
import type { App, Panel } from "../app";
import { type BenchBoard, type BenchState, NOT_RUNNING, readNumber } from "../data/launcher";
import { button, el, text } from "../ui/dom";
import type { Context } from ".";
import { notice } from "./launch";

const POLL = 200; // ms
const shown = new Set<() => boolean>();
/** True while a bench panel is on screen: typing and Space then belong to it, not to driving. */
export const benchShown = () => [...shown].some((visible) => visible());

/** The run as the bench node tells it: time left and who commands the board, or how it ended. */
export function runWords(now: BenchBoard): string {
  const source = now.source ? `, source ${now.source}` : "";
  if (now.active) return `running, ${now.remaining.toFixed(1)} s left${source}`;
  return now.outcome ? `last run ${now.outcome}${source}` : source.replace(/^, /, "");
}

export function benchPanel(app: App, { visible }: Context): Panel {
  const { launcher, store } = app;
  let data: BenchState | undefined;
  let failure = "";
  let busy = false;
  let last = 0, rendered = 0;

  const say = (board: string, words: string) => text(cards[board].message, words);
  const send = async (board: string | null, path: string, body: object) => {
    try {
      await launcher.post(`/api/bench/${path}`, body);
      if (board) say(board, "");
      return true;
    } catch (error) {
      if (board) say(board, (error as Error).message);
      else store.log((error as Error).message, "warn");
      return false;
    }
  };
  const stopAll = () => send(null, "stop", { board: null });
  /** Plain stops, no automatic brake: for when the operator looks away. */
  const stopActive = () => {
    for (const [board, now] of Object.entries(data?.boards ?? {})) {
      if (!now.active) continue;
      now.active = false;
      send(null, "stop", { board });
    }
  };

  function card(board: string, first: BenchBoard) {
    const lines = el("pre", { class: "bench-lines" });
    const message = el("span", { class: "bad" });
    const form = el("div");
    let drawn = "";

    /** The boxes and buttons of the form the server describes: one box and button for each motor. */
    function draw(now: BenchBoard) {
      const key = JSON.stringify([now.boxes, now.seconds]);
      if (key === drawn) return;
      drawn = key;
      const field = (name: string, unit: string, value: number) =>
        ({ name, unit, input: el("input", { value: String(value), size: "6", "aria-label": `${board} ${name}` }) });
      const fields = now.boxes.map((b) => field(b.name, b.unit, b.default));
      const seconds = field("seconds", "", now.seconds);
      const run = (chosen: typeof fields) => {
        try {
          if (data?.blocker) throw new Error(data.blocker);
          // the brake is above the Bench: the bench node refuses the run and gives the reason
          const values = Object.fromEntries(chosen.map((f) => [f.name, readNumber(f.name, f.input.value)]));
          send(board, "run", { board, values, seconds: readNumber("seconds", seconds.input.value) });
        } catch (error) {
          say(board, (error as Error).message);
        }
      };
      const buttons = fields.length > 1 ? fields.map((f) => button(f.name, () => run([f]))) : [];
      const limits = now.boxes.map((b) => `${b.name} at most ${Number(b.max.toPrecision(3))} ${b.unit}`).join(", ");
      form.replaceChildren(el("div", { class: "bench-row" },
        ...[...fields, seconds].flatMap((f) => [el("label", {}, `${f.name} ${f.unit}`.trim(), " ", f.input)]),
        el("div", { class: "buttons" }, ...buttons, button(buttons.length ? "Both" : "Run", () => run(fields)),
          button("Stop", () => { send(board, "stop", { board }); }, "bad")),
        el("span", { class: "meta" }, limits)));
    }
    const root = el("section", { class: "panel bench-card" },
      el("header", {}, el("h2", {}, board)),
      lines, form,
      el("div", { class: "buttons" },
        ...(first.checks ? [button("Check sensors", () => { send(board, "check", { board }); })] : []), message));
    return { root, lines, message, draw };
  }
  const cards: Record<string, ReturnType<typeof card>> = {}; // made when the server first names the board
  const grid = el("div", { class: "bench-grid" });

  const stopButton = button("STOP ALL (Space)", () => { stopAll(); }, "bad big");
  const brakeText = el("b");
  const banner = el("div", { class: "bench-banner", role: "alert" });
  const body = el("div", { class: "column" },
    el("div", { class: "buttons bench-top" }, stopButton,
      el("span", { class: "grow" }),
      brakeText, button("Engage brake", () => brake(true)), button("Release brake", () => brake(false))),
    banner,
    grid);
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
    try {
      data = await launcher.get<BenchState>("/api/bench");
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
    const b = data.brake;
    text(brakeText, b === null ? "brake: not heard" : b ? "BRAKE ENGAGED" : "brake released");
    brakeText.className = b === false ? "ok" : "bad";
    const words = failure || data.blocker;
    text(banner, words);
    banner.hidden = !words;
    for (const [board, now] of Object.entries(data.boards)) {
      if (!cards[board]) grid.append((cards[board] = card(board, now)).root);
      const c = cards[board];
      text(c.lines, [runWords(now), ...now.lines].filter(Boolean).join("\n"));
      c.root.classList.toggle("active", now.active);
      c.draw(now);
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
