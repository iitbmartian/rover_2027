// Tiny DOM helpers. Screens build their elements once and then only change what differs.

export type Child = Node | string;

export function el<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  attrs: Record<string, string> = {},
  ...children: Child[]
): HTMLElementTagNameMap[K] {
  const node = document.createElement(tag);
  for (const [name, value] of Object.entries(attrs)) node.setAttribute(name, value);
  node.append(...children);
  return node;
}

/** Set the text only when it changed, so that redrawing every frame costs nothing. */
export function text(node: Element, value: string): void {
  if (node.textContent !== value) node.textContent = value;
}

/** Titled panel. `meta` is the small text at the right of the title. */
export function panel(title: string, ...children: Child[]) {
  const meta = el("span", { class: "meta" });
  const root = el("section", { class: "panel" }, el("header", {}, el("h2", {}, title), meta), ...children);
  return { root, meta };
}

/** Rows of name and value. `set` changes a value, `level` colours it. */
export function readout(names: string[]) {
  const values = new Map<string, HTMLElement>();
  const root = el("dl", { class: "readout" });
  for (const name of names) {
    const value = el("dd", {}, "—");
    values.set(name, value);
    root.append(el("div", {}, el("dt", {}, name), value));
  }
  return {
    root,
    show(name: string, on: boolean) {
      values.get(name)!.parentElement!.hidden = !on;
    },
    set(name: string, value: string, level: "" | "ok" | "warn" | "bad" | "sel" | "dim" = "") {
      const node = values.get(name)!;
      text(node, value);
      if (node.className !== level) node.className = level;
    },
  };
}

export function button(label: string, onClick: () => void, cls = "") {
  const node = el("button", { type: "button", class: cls }, label);
  node.addEventListener("click", () => {
    node.blur(); // Enter and Space belong to driving, not to the last clicked button
    onClick();
  });
  return node;
}

/** Placeholder for a camera until video exists. */
export function cameraView(name: string) {
  const label = el("span", { class: "chip top-left" }, name);
  const root = el("div", { class: "camera" }, label);
  return { root, label };
}
