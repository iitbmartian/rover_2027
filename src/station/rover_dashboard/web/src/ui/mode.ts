// The Manual / Autonomous switch, in the top bar and in the goal panel.
import type { App } from "../app";
import { button, el } from "./dom";

export function modeSwitch(app: App) {
  const nav = app.navigation;
  const set = (on: boolean) => {
    nav.setAutonomous(on);
    localStorage.setItem("autonomous", on ? "1" : "");
  };
  const manual = button("Manual", () => set(false));
  const auto = button("Autonomous", () => set(true));
  return {
    root: el("div", { class: "buttons mode-switch" }, manual, auto),
    render() {
      manual.setAttribute("aria-pressed", String(!nav.autonomous));
      auto.setAttribute("aria-pressed", String(nav.autonomous));
      // without a map there is nothing to be autonomous with
      auto.disabled = !nav.autonomous && !nav.pose();
      auto.title = auto.disabled ? "Navigation is not running (./rover sim --autonomy)" : "";
    },
  };
}
