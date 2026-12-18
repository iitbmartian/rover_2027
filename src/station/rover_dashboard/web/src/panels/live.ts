// Saved YAML values on the running rover, through the server of `rover up`: what each save changed,
// what a node refused and why, and undo.
import type { App, Panel } from "../app";
import { NOT_RUNNING } from "../data/launcher";
import { button, el, text } from "../ui/dom";
import "./live.css";

export interface LiveChange {
  save: number; at: number; file: string; node: string; name: string; old: string; new: string;
  result: "applied" | "refused" | "restart" | "not running" | "note"; reason: string;
}
interface LiveView { problem: string; undoable: number[]; changes: LiveChange[] }
interface Compared { differences: LiveChange[]; silent: string[] }
const POLL = 700; // ms
const LOOK = { applied: "ok", refused: "bad", restart: "warn", "not running": "dim", note: "dim" } as const;

/** One block for each save, newest first. Nodes that do not run are named once, not per value. */
export function bySave(changes: LiveChange[]) {
  const saves = new Map<number, { save: number; at: number; lines: LiveChange[]; silent: string[] }>();
  for (const change of changes) {
    const block = saves.get(change.save) ?? { save: change.save, at: change.at, lines: [], silent: [] };
    saves.set(change.save, block);
    if (change.result === "not running") {
      if (!block.silent.includes(change.node)) block.silent.push(change.node);
    } else block.lines.unshift(change); // they come newest first, a save reads from its first value
  }
  return [...saves.values()].sort((a, b) => b.save - a.save);
}

export function livePanel(app: App): Panel {
  const { launcher, store } = app;
  let view: LiveView | undefined;
  let compared: Compared | undefined;
  let failure = "", drawn = "", busy = false, working = false, last = 0;

  const note = el("p", { class: "live-note" });
  const list = el("div", { class: "live-list" });
  const work = async (action: () => Promise<unknown>) => {
    working = true;
    try {
      await action();
    } catch (error) {
      store.log((error as Error).message, "warn");
      alert((error as Error).message);
    } finally {
      working = false;
      last = 0;
    }
  };
  const compare = button("Compare with the rover", () => work(async () => {
    compared = await launcher.post<Compared>("/api/live/compare", {});
  }));
  const sendAll = button("Send all file values", () => {
    if (!confirm("Every running node takes the values of the files on this laptop now, also while driving. Continue?")) return;
    work(async () => {
      await launcher.post("/api/live/apply", {});
      compared = undefined;
    });
  }, "warn");
  const save = button("Write into the files", () => {
    if (!confirm("The files on this laptop take the running values shown above. Nothing is committed. Continue?")) return;
    work(async () => {
      const { saved } = await launcher.post<{ saved: LiveChange[] }>("/api/live/save", {});
      const failed = saved.filter((c) => c.result === "refused");
      for (const c of failed) store.log(`${c.node} ${c.name} not written: ${c.reason}`, "warn");
      store.log(`${saved.length - failed.length} values written into the files`);
      compared = undefined;
    });
  });
  const root = el("section", { class: "panel live-panel" },
    el("header", {}, el("h2", {}, "Live parameters")),
    note, el("div", { class: "buttons" }, compare, sendAll), list);

  const line = (c: LiveChange) => el("div", { class: "live-line" },
    el("span", {}, c.node ? `${c.node} ${c.name}` : c.file),
    el("b", {}, c.node ? `${c.old || "—"} → ${c.new || "—"}` : ""),
    el("span", { class: `dot ${LOOK[c.result]}` }, c.result === "restart" ? "needs a restart" : c.result === "note" ? "" : c.result),
    ...(c.reason ? [el("small", { class: LOOK[c.result] }, c.reason)] : []));

  function draw() {
    const blocks: HTMLElement[] = [];
    if (compared) {
      const { differences, silent } = compared;
      blocks.push(el("div", { class: "live-save" },
        el("header", {}, el("b", {}, differences.length ? "Rover and files differ" : "The running nodes have the values of the files"),
          button("Close", () => { compared = undefined; })),
        ...differences.map((c) => el("div", { class: "live-line" }, el("span", {}, `${c.node} ${c.name}`),
          el("b", {}, `rover ${c.old}, file ${c.new}`), el("small", { class: "dim" }, c.file))),
        ...(differences.length ? [save] : []),
        ...(silent.length ? [el("small", { class: "dim" }, `Not running: ${silent.join(", ")}`)] : [])));
    }
    for (const { save, at, lines, silent } of bySave(view?.changes ?? [])) {
      const undo = button("Undo", () => work(() => launcher.post("/api/live/undo", { save })));
      undo.hidden = !view!.undoable.includes(save);
      blocks.push(el("div", { class: "live-save" },
        el("header", {}, el("b", {}, new Date(at * 1000).toLocaleTimeString()), undo),
        ...lines.map(line),
        ...(silent.length ? [el("small", { class: "dim" }, `Not running, nothing sent: ${silent.join(", ")}`)] : [])));
    }
    list.replaceChildren(...blocks);
  }

  async function poll() {
    busy = true;
    try {
      view = await launcher.get<LiveView>("/api/live");
      failure = "";
    } catch (error) {
      failure = (error as Error).message;
    } finally {
      busy = false;
    }
  }

  function render() {
    const now = performance.now();
    if (launcher.available && !busy && now - last >= POLL) {
      last = now;
      poll();
    }
    const words = !launcher.available ? NOT_RUNNING : failure || (view?.problem
      ? `Nothing is sent until the files can be read: ${view.problem}`
      : view?.changes.length ? "" : "Save a YAML file in configs/ on this laptop: the running nodes take the new values.");
    text(note, words);
    note.hidden = !words;
    note.className = `live-note ${failure || view?.problem ? "bad" : "dim"}`;
    compare.disabled = sendAll.disabled = !launcher.available || working || !!failure;
    const key = JSON.stringify([view, compared]);
    if (key !== drawn) {
      drawn = key;
      draw();
    }
  }
  return { root, render };
}
