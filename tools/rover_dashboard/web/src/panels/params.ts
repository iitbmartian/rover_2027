// Every parameter in one tree: change, apply, save, or apply and restart. Through `rover up`.
import type { App, Panel } from "../app";
import { NOT_RUNNING } from "../data/launcher";
import { type Branch, differs, Edits, type Filter, inside, leaf, levels, restartWords, type Row, show, tree, visible } from "../data/params";
import { button, el, text } from "../ui/dom";
import "./params.css";

interface View { problem: string; waiting: string; rows: Row[] }
interface Result { id: string; name: string; result: string; reason: string }
const POLL = 4000; // ms
const MOST = 250; // rows drawn at once
const KINDS = { live: "live", rebuild: "restart", program: "restart", can: "CAN restart" } as const;

export function paramsPanel(app: App): Panel {
  const { launcher, store } = app;
  const edits = new Edits();
  let rows = new Map<string, Row>();
  let list: Row[] = [];
  let path = "Drive/Limits";
  const open = new Set(["Drive"]);
  const filter: Filter = { words: "", changed: false, differs: false };
  let failure = "", problem = "", waiting = "", busy = false, working = "", last = -Infinity, drawnTree = "", drawnRows = "";
  const results = new Map<string, Result>(); // what the last button did to each row

  const search = el("input", { type: "search", placeholder: "Search a name, a node or a meaning", "aria-label": "Search" });
  search.addEventListener("input", () => (filter.words = search.value));
  const check = (label: string, key: "changed" | "differs") => {
    const box = el("input", { type: "checkbox" });
    box.addEventListener("change", () => (filter[key] = box.checked));
    return el("label", {}, box, ` ${label}`);
  };
  const branches = el("div", { class: "param-tree" });
  const body = el("tbody");
  const heading = el("b");
  const table = el("table", { class: "param-table" },
    el("thead", {}, el("tr", {}, ...["Name", "Value", "On the rover", "In the file", ""].map((h) => el("th", {}, h)))), body);
  const note = el("p", { class: "live-note" });
  const count = el("span", { class: "dim" });

  async function act(what: "apply" | "save" | "restart") {
    const edited = edits.ids.map((id) => rows.get(id)!);
    if (what === "restart" && !confirm(restartWords(edited))) return;
    working = { apply: "Applying", save: "Saving", restart: "Saving and restarting" }[what];
    try {
      const { results: done } = await launcher.post<{ results: Result[] }>(`/api/params/${what}`, { changes: edits.changes(rows) });
      results.clear();
      for (const r of done) {
        results.set(r.id, r);
        // an applied value stays an edit: the file does not have it yet
        if (r.result !== "refused" && what !== "apply") edits.drop(r.id);
        store.log(`${r.name}: ${r.result}${r.reason ? `, ${r.reason}` : ""}`, ["refused", "not copied"].includes(r.result) ? "warn" : "info");
      }
      failure = "";
    } catch (error) {
      failure = (error as Error).message;
      store.log(failure, "warn");
    } finally {
      working = "";
      last = -Infinity;
    }
  }
  const apply = button("Apply", () => void act("apply"));
  const save = button("Save", () => void act("save"));
  const restart = button("Apply and restart", () => void act("restart"), "warn");
  const revert = button("Revert", () => {
    edits.clear();
    results.clear();
    failure = "";
  });
  apply.title = "The rover uses the values now. The files stay as they are";
  save.title = "Apply, and write the values into the files";
  restart.title = "Write the values into the files and restart what reads them when it starts";

  const content = el("div", { class: "param-body" }, branches,
    el("div", { class: "param-main" }, heading, el("div", { class: "param-scroll" }, table)));
  const root = el("section", { class: "panel param-page" },
    el("div", { class: "buttons param-tools" }, search, check("only changed", "changed"), check("rover differs from the file", "differs")),
    el("div", { class: "buttons param-actions" }, count, revert, apply, save, restart),
    note, content);

  function drawTree() {
    const draw = (branch: Branch, depth: number): HTMLElement[] => {
      const has = list.some((row) => edits.get(row.id) && inside(row, branch.path));
      const shut = !open.has(branch.path);
      const item = button("", () => {
        if (path === branch.path && branch.children.length) shut ? open.add(branch.path) : open.delete(branch.path);
        else open.add(branch.path);
        path = branch.path;
        search.value = filter.words = "";
      }, "param-branch");
      item.style.paddingLeft = `${8 + depth * 14}px`;
      item.setAttribute("aria-pressed", String(path === branch.path));
      item.append(el("span", { class: "twist" }, branch.children.length ? (shut ? "▸" : "▾") : ""), el("span", {}, branch.name),
        ...(has ? [el("span", { class: "dot sel" })] : []), el("small", {}, String(branch.count)));
      return [item, ...(shut ? [] : branch.children.flatMap((b) => draw(b, depth + 1)))];
    };
    branches.replaceChildren(...tree(list).flatMap((b) => draw(b, 0)));
  }

  function field(row: Row): HTMLElement {
    const edit = edits.get(row.id);
    const changed = (value: string) => {
      edits.set(row, value);
      results.delete(row.id);
      mark(row);
    };
    if (typeof row.value === "boolean") {
      const box = el("input", { type: "checkbox", "aria-label": row.name });
      box.checked = edit ? edit.text === "true" : row.value;
      box.addEventListener("change", () => changed(String(box.checked)));
      return box;
    }
    const input = el("input", { type: "text", spellcheck: "false", "aria-label": row.name, value: edit?.text ?? show(row.value === null ? "" : row.value) });
    input.addEventListener("input", () => changed(input.value));
    input.addEventListener("keydown", (event) => {
      if (event.key === "Escape") {
        edits.drop(row.id);
        input.value = show(row.value);
        mark(row);
      }
      if (event.key === "Enter" || event.key === "Escape") input.blur();
    });
    return input;
  }

  const drawn = new Map<string, { line: HTMLElement; running: HTMLElement; file: HTMLElement; said: HTMLElement }>();
  function mark(row: Row) {
    const now = drawn.get(row.id);
    if (!now) return;
    now.line.classList.toggle("edited", !!edits.get(row.id));
    text(now.running, show(row.running));
    now.running.className = differs(row) ? "warn" : row.running === null ? "dim" : "";
    text(now.file, show(row.value));
    const r = results.get(row.id);
    const words = edits.conflict(row) ? `The file was changed meanwhile: it now has ${show(row.value)}`
      : !r ? "" : r.reason || { applied: "applied", "not running": "not running" }[r.result] || r.result;
    text(now.said, words);
    now.said.className = `param-said ${edits.conflict(row) || ["refused", "not copied"].includes(r?.result ?? "") ? "bad" : "ok"}`;
  }

  function drawRows(shown: Row[]) {
    drawn.clear();
    let group = "";
    const out: HTMLElement[] = [];
    for (const row of shown.slice(0, MOST)) {
      const name = levels(row).join(" › ");
      if (name !== group) {
        group = name;
        out.push(el("tr", { class: "param-group" }, el("th", { colspan: "5" }, name)));
      }
      const running = el("td"), file = el("td"), said = el("div", { class: "param-said" });
      const by = row.kind === "can" ? row.file : `${row.file}, used by ${row.nodes.join(", ") || "what reads it at its start"}`;
      const line = el("tr", { title: by },
        el("td", {}, el("div", {}, leaf(row)), el("small", { class: "dim" }, row.comment), said),
        el("td", {}, field(row)), running, file,
        el("td", {}, el("span", { class: `param-kind ${row.kind}` }, KINDS[row.kind])));
      drawn.set(row.id, { line, running, file, said });
      out.push(line);
    }
    if (shown.length > MOST) out.push(el("tr", {}, el("td", { colspan: "5", class: "dim" }, `${shown.length - MOST} more: choose a smaller branch or search`)));
    if (!shown.length) out.push(el("tr", {}, el("td", { colspan: "5", class: "dim" }, "Nothing here")));
    body.replaceChildren(...out);
  }

  async function poll() {
    busy = true;
    try {
      const view = await launcher.get<View>("/api/params");
      problem = view.problem;
      waiting = view.waiting;
      if (!problem) {
        list = view.rows;
        rows = new Map(list.map((row) => [row.id, row]));
        edits.tidy(rows);
        for (const row of list) mark(row);
      }
    } catch (error) {
      problem = (error as Error).message;
    } finally {
      busy = false;
      last = performance.now();
    }
  }

  function render() {
    if (launcher.available && !busy && !working && performance.now() - last >= POLL) void poll();
    const { live, restart: needs, invalid } = edits.buttons(rows);
    const words = !launcher.available ? NOT_RUNNING : working ? `${working}...` : failure || (problem ? `The files cannot be read: ${problem}` : waiting || invalid)
      || (!list.length ? "Reading the files..." : "");
    text(note, words);
    note.hidden = !words;
    note.className = `live-note ${failure || problem || waiting || invalid ? "bad" : "dim"}`;
    content.hidden = !list.length;
    text(count, edits.size ? `${edits.size} changed${needs ? ", needs a restart" : ""}` : "Nothing changed");
    apply.disabled = save.disabled = !live || !!working;
    restart.disabled = !needs || !!working;
    revert.disabled = !edits.size || !!working;

    const shown = visible(list, filter, path, edits);
    const searching = !!filter.words || filter.changed || filter.differs;
    text(heading, searching ? `${shown.length} found` : path.replaceAll("/", " › "));
    const treeKey = JSON.stringify([path, [...open], edits.ids, list.length, searching]);
    if (treeKey !== drawnTree) {
      drawnTree = treeKey;
      drawTree();
    }
    // the fields are made again only when other rows are shown, so that typing is never interrupted
    const rowsKey = JSON.stringify([shown.map((r) => r.id), shown.filter((r) => !edits.get(r.id)).map((r) => r.value)]);
    const typing = body.contains(document.activeElement);
    if (rowsKey !== drawnRows && !(typing && filter.changed === false && sameIds(rowsKey, drawnRows))) {
      drawnRows = rowsKey;
      drawRows(shown);
    }
    for (const row of shown.slice(0, MOST)) mark(row);
  }
  return { root, render };
}

const sameIds = (a: string, b: string) => !!b && JSON.stringify(JSON.parse(a)[0]) === JSON.stringify(JSON.parse(b)[0]);
