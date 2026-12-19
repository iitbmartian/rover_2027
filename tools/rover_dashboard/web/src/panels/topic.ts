// Any topic as it arrives: pick one, see its rate, age and latest message. Open as many as wanted.
import type { App, Panel } from "../app";
import { format } from "../data/format";
import { button, el, text } from "../ui/dom";
import "./topic.css";

export interface TopicSlot { topic: string; choose(topic: string): void; close(): void }

const RATE_WINDOW_MS = 2000;
const DRAW_MS = 100; // text is rebuilt at most this often

export function topicPanel(app: App, slot: TopicSlot): Panel {
  const list = el("select", { "aria-label": "Topic" });
  const info = el("span", { class: "dim" });
  const body = el("pre", { class: "topic-body" });
  let paused = false;
  const pause = button("Pause", () => {
    paused = !paused;
    text(pause, paused ? "Resume" : "Pause");
  });
  const root = el("div", { class: "topic" },
    el("div", { class: "topic-bar" }, list, pause, button("Close", () => slot.close())), info, body);

  let stop = () => {};
  let latest: unknown;
  let arrivals: number[] = [];
  let listed = "";
  let drawn = 0;

  function listen(topic: string) {
    stop();
    latest = undefined;
    arrivals = [];
    drawn = 0;
    // the dashboard's own topic names have no leading slash, so that both share one subscription
    stop = topic ? app.source.subscribe(topic.replace(/^\//, ""), (msg) => {
      latest = msg;
      arrivals.push(performance.now());
    }) : () => {};
  }

  function options() {
    const names = app.source.topics().map((t) => t.name);
    if (slot.topic && !names.includes(slot.topic)) names.push(slot.topic);
    names.sort();
    if (names.join() === listed) return;
    listed = names.join();
    list.replaceChildren(el("option", { value: "" }, "Choose a topic"),
      ...names.map((name) => el("option", { value: name }, name)));
    list.value = slot.topic;
  }

  list.addEventListener("change", () => {
    slot.choose(list.value);
    listen(list.value);
    list.blur(); // the keys go back to driving
  });
  listen(slot.topic);

  return {
    root,
    render() {
      const now = performance.now();
      if (now - drawn < DRAW_MS) return;
      drawn = now;
      options();
      const last = arrivals.at(-1);
      arrivals = arrivals.filter((at) => now - at < RATE_WINDOW_MS);
      const type = app.source.topics().find((t) => t.name === slot.topic)?.type ?? "";
      text(info, !slot.topic ? "" : [type, `${(arrivals.length * 1000) / RATE_WINDOW_MS} Hz`,
        last === undefined && latest === undefined ? "no message yet" : ""].filter(Boolean).join(" · "));
      if (!paused) text(body, latest === undefined ? "" : format(latest));
    },
    dispose: () => stop(),
  };
}
