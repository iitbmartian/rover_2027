// One screen: panels the operator can move, resize, tab and add. Each screen's layout is kept in the browser.
import { createDockview, themeAbyss, type DockviewApi } from "dockview";
import "dockview/dist/styles/dockview.css";
import type { App, Panel } from "../app";
import { CHOICES, PANELS, type Params, type Place } from "../panels";
import { button, el, text } from "./dom";
import { openWindow } from "./popout";

/** `starts` is the default layout. `like` names a layout to begin from when this one was never saved. */
export function workspace(app: App, name: string, starts: Place[], like?: string) {
  const root = el("div", { class: "dock" });
  const key = `layout:${name}`;
  const types = new Map<string, string>(); // panel id -> its type
  const live = new Map<string, { panel: Panel; visible(): boolean }>();
  let api: DockviewApi | undefined;
  let editing = false;
  let building = false;

  function save() {
    if (api && !building) localStorage.setItem(key, JSON.stringify(api.toJSON()));
  }

  function defaults(dock: DockviewApi) {
    for (const place of starts) {
      dock.addPanel({
        id: place.id,
        component: place.type,
        title: PANELS[place.type].title,
        params: place.params ?? {},
        position: place.at && { referencePanel: place.at[0], direction: place.at[1] },
        initialWidth: place.width,
        initialHeight: place.height,
      });
    }
    // later splits take room from earlier panels: give each the height it asked for once all are there
    for (const place of starts) if (place.height) dock.getPanel(place.id)?.api.setSize({ height: place.height });
  }

  /** Made when the screen is first shown, because sizes need a visible element. */
  function open(): DockviewApi {
    if (api) return api;
    const dock = createDockview(root, {
      theme: themeAbyss,
      disableDnd: !editing,
      // at the right of every panel's tab, also while the layout is locked
      createRightHeaderActionComponent: (group) => {
        const full = button("Full", () =>
          group.api.isMaximized() ? group.api.exitMaximized() : group.api.maximize(), "tile-action");
        const pop = button("Pop out", () => {
          const shown = group.activePanel;
          const type = shown && types.get(shown.id);
          if (!shown || !type) return;
          const { camera, hud, topic } = (shown.params ?? {}) as Params;
          const query = { pop: type, ...(camera && { camera }), ...(hud && { hud: "1" }), ...(topic && { topic }) };
          if (!openWindow(query)) app.store.log("The browser blocked the new window, allow pop-ups", "warn");
        }, "tile-action");
        const element = el("div", { class: "tile-actions" }, full, pop);
        let watch: { dispose(): void } | undefined;
        return {
          element,
          init({ containerApi }) {
            watch = containerApi.onDidMaximizedGroupChange(() =>
              text(full, group.api.isMaximized() ? "Restore" : "Full"));
          },
          dispose: () => watch?.dispose(),
        };
      },
      createComponent: ({ id, name: type }) => {
        types.set(id, type);
        const element = el("div", { class: "tile" });
        let panel: Panel | undefined;
        return {
          element,
          init({ params, api: own }) {
            const kept: Params = { ...(params as Params) };
            panel = PANELS[type].make(app, {
              params: kept,
              visible: () => root.offsetParent !== null && own.isVisible,
              rename: (title) => queueMicrotask(() => own.setTitle(title)),
              close: () => own.close(),
              save: (next) => {
                own.updateParameters(next);
                save();
              },
            });
            element.append(panel.root);
            live.set(id, { panel, visible: () => own.isVisible });
          },
          dispose() {
            panel?.dispose?.();
            live.delete(id);
          },
        };
      },
    });
    api = dock;
    building = true;
    try {
      const saved = localStorage.getItem(key) ?? (like ? localStorage.getItem(`layout:${like}`) : null);
      if (saved) dock.fromJSON(JSON.parse(saved));
      else defaults(dock);
    } catch {
      // a layout from an older version: start again from the default
      dock.clear();
      defaults(dock);
    }
    building = false;
    dock.onDidLayoutChange(save);
    return dock;
  }

  return {
    root,
    open,
    render() {
      for (const { panel, visible } of live.values()) if (visible()) panel.render();
    },
    setEditing(on: boolean) {
      editing = on;
      root.classList.toggle("editing", on);
      api?.updateOptions({ disableDnd: !on });
    },
    add(choice: number) {
      const { type, params } = CHOICES[choice];
      const dock = open();
      // split the biggest panel, so that a second camera comes up at a useful size
      const area = (g: (typeof dock.groups)[number]) => g.api.width * g.api.height;
      const biggest = [...dock.groups].sort((a, b) => area(b) - area(a))[0];
      dock.addPanel({
        id: `${type}-${Date.now()}`,
        component: type,
        title: PANELS[type].title,
        params,
        position: biggest && { referenceGroup: biggest, direction: "right" },
      });
    },
    reset() {
      const dock = open();
      building = true;
      dock.clear();
      defaults(dock);
      building = false;
      localStorage.removeItem(key);
    },
  };
}
