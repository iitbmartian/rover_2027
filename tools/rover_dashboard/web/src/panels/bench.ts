// The bench: any board by hand, each with the same form, whose boxes the server gives
// (configs/bench/boards.yaml): M1 and M2 are motor 1 and 2 of the board. Polling /api/bench is the deadman, so it runs only while this panel is
// on screen.
import type { App, Panel } from "../app";
import { type BenchBoard, type BenchState, NOT_RUNNING, readNumber } from "../data/launcher";
import { button, el, text } from "../ui/dom";
import type { Context } from ".";
import { notice } from "./launch";

type Mode = "duty" | "loops";
const POLL = 200; // ms
const shown = new Set<() => boolean>();
/** True while a bench panel is on screen: typing and Space then belong to it, not to driving. */
export const benchShown = () => [...shown].some((visible) => visible());
const running = new Set<() => string[]>();
/** The boards that run, as the bench panel on screen last heard. */
export const benchRunning = () => [...running].flatMap((boards) => boards());

export function benchPanel(app: App, { visible }: Context): Panel {
  const { launcher, store } = app;
  let mode: Mode = "duty";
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

  function card(board: string) {
    const lines = el("pre", { class: "bench-lines" });
    const message = el("span", { class: "bad" });
    const form = el("div");
    let drawn = "";

    /** The boxes and buttons of the form the server describes: one box and button for each motor. */
    function draw(now: BenchBoard) {
      const key = JSON.stringify([now.boxes, now.timed, now.together, now.seconds]);
      if (key === drawn) return;
      drawn = key;
      const field = (name: string, unit: string, value: number) =>
        ({ name, unit, input: el("input", { value: String(value), size: "6", "aria-label": `${board} ${name}` }) });
      const fields = now.boxes.map((b) => field(b.name, b.unit, b.default));
      const seconds = now.timed ? field("seconds", "", now.seconds) : undefined;
      const run = (chosen: typeof fields) => {
        try {
          const blocker = data?.blocker || data?.boards[board]?.blocker;
          if (blocker) throw new Error(blocker);
          if (now.timed && data?.brake) throw new Error("the brake is engaged");
          const values = Object.fromEntries(chosen.map((f) => [f.name, readNumber(f.name, f.input.value)]));
          const body = { board, values, seconds: seconds ? readNumber("seconds", seconds.input.value) : null };
          send(board, "run", body).then((sent) => {
            if (sent && !now.timed && data?.brake !== false) say(board, "the brake is engaged: the loops hold");
          });
        } catch (error) {
          say(board, (error as Error).message);
        }
      };
      const buttons = fields.length > 1 && !now.together ? fields.map((f) => button(f.name, () => run([f]))) : [];
      const limits = now.boxes.map((b) => `${b.name} at most ${Number(b.max.toPrecision(3))} ${b.unit}`).join(", ");
      form.replaceChildren(el("div", { class: "bench-row" },
        ...[...fields, ...(seconds ? [seconds] : [])].flatMap((f) => [el("label", {}, `${f.name} ${f.unit}`.trim(), " ", f.input)]),
        el("div", { class: "buttons" }, ...buttons, button(buttons.length ? "Both" : "Run", () => run(fields)),
          button("Stop", () => { send(board, "stop", { board }); }, "bad")),
        el("span", { class: "meta" }, limits)));
    }
    const root = el("section", { class: "panel bench-card" },
      el("header", {}, el("h2", {}, board)),
      lines, form,
      message);
    return { root, lines, message, draw };
  }
  const cards: Record<string, ReturnType<typeof card>> = {}; // made when the server first names the board
  const grid = el("div", { class: "bench-grid" });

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
  const duty = modeButton("Duty", "duty"), loops = modeButton("Wheels by angle and speed", "loops");
  const brakeText = el("b");
  const banner = el("div", { class: "bench-banner", role: "alert" });
  const body = el("div", { class: "column" },
    el("div", { class: "buttons bench-top" }, stopButton, duty, loops,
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
  const active = () => (visible() ? Object.entries(data?.boards ?? {}).filter(([, b]) => b.active).map(([name]) => name) : []);
  running.add(active);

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
    const words = failure || data.blocker;
    text(banner, words);
    banner.hidden = !words;
    for (const [board, now] of Object.entries(data.boards)) {
      if (!cards[board]) grid.append((cards[board] = card(board)).root);
      const c = cards[board];
      text(c.lines, [...now.lines, ...(now.blocker && !data.blocker ? [now.blocker] : [])].join("\n"));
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
      running.delete(active);
      away();
    },
  };
}
