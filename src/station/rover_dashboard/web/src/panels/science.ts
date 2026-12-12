import type { Panel } from "../app";
import { el } from "../ui/dom";
import "./arm.css";

export function sciencePanel(): Panel {
  const root = el("div", { class: "column fill" },
    el("section", { class: "panel empty" },
      el("h2", {}, "No science data yet"),
      el("p", { class: "dim" }, "Readings will show here once the bio package publishes them.")));
  return { root, render() {} };
}
