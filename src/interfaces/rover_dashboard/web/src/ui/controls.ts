// The button at the bottom right and its list of keys, where each one can be changed.
import { type Bindings, keyName, normalise } from "./bindings";
import { button, el, text } from "./dom";

export function controls(bindings: Bindings, onCapture: () => void) {
  let waiting: string | undefined; // the action whose new key is being waited for
  const message = el("p", { class: "dim", role: "status" });
  const keys = new Map<string, HTMLButtonElement>();
  const groups = [...new Set(bindings.actions.map((a) => a.group))].map((group) =>
    el("section", {}, el("h3", {}, group), ...bindings.actions.filter((a) => a.group === group).map((a) => {
      const key = button("", () => wait(a.id), "key");
      key.setAttribute("aria-label", `Change the key for ${a.label}`);
      keys.set(a.id, key);
      return el("div", { class: "binding" }, el("span", {}, a.label), key);
    })));
  const list = el("div", { class: "controls", role: "dialog", "aria-label": "Controls" },
    el("header", {}, el("h2", {}, "Controls"),
      button("Reset to default", () => { bindings.reset(); wait(); }),
      button("Close", () => open(false))),
    message,
    el("div", { class: "groups" }, ...groups),
    el("p", { class: "dim" }, "The joystick is set up in rover_mobility's config/teleop.yaml."));
  const toggle = button("", () => open(!!list.hidden), "controls-button");
  list.hidden = true;

  function show() {
    for (const [action, key] of keys) {
      text(key, action === waiting ? "Press a key" : keyName(bindings.get(action)));
      key.classList.toggle("sel", action === waiting);
    }
    text(toggle, `Controls (${keyName(bindings.get("help"))})`);
  }

  function wait(action?: string) {
    waiting = action;
    if (action) onCapture();
    text(message, action ? "Press the new key, or Escape to keep the old one." : "Click a key to change it.");
    show();
  }

  function open(on: boolean) {
    list.hidden = !on;
    wait();
  }

  bindings.onChange(show);
  wait();

  return {
    nodes: [toggle, list],
    toggle: () => open(!!list.hidden),
    /** True if the key was for the list, so that it must not act. */
    take(event: KeyboardEvent): boolean {
      const key = normalise(event.key);
      if (!waiting) {
        if (key !== "Escape" || list.hidden) return false;
        open(false);
        return true;
      }
      // the E-stop key still stops the rover while another key is being chosen
      if (waiting !== "estop" && key === bindings.get("estop")) {
        wait();
        return false;
      }
      if (key === "Escape") wait();
      else if (!event.repeat) {
        const refused = bindings.set(waiting, key);
        if (refused) text(message, `${refused}. Press another key, or Escape.`);
        else wait();
      }
      return true;
    },
  };
}
