// The tree of the Parameters page, the edits waiting in it, and which buttons they allow. No DOM.

export type Kind = "live" | "rebuild" | "program" | "can";
export type Value = boolean | number | string | null | Value[];
export interface Row {
  id: string; place: string; name: string; value: Value; file: string; nodes: string[];
  kind: Kind; comment: string; running: Value;
}
export interface Edit { text: string; base: Value } // base: what the file had when the edit began

const same = (a: Value | undefined, b: Value | undefined) => JSON.stringify(a) === JSON.stringify(b);
export const show = (value: Value | undefined) =>
  value === null || value === undefined ? "—" : typeof value === "string" ? value : JSON.stringify(value);

/** What a field holds, as the type the file has; the error names the value. */
export function parse(row: Row, text: string): Value {
  const words = text.trim();
  if (typeof row.value === "string" || row.value === null) return words;
  let value: Value;
  try {
    value = JSON.parse(typeof row.value === "number" ? words.replace(/^\+/, "").replace(/^(-?)\./, "$10.").replace(/\.$/, "") : words) as Value;
  } catch {
    throw new Error(`${row.name}: '${words}' is not ${kindOfValue(row.value)}`);
  }
  if (typeof value !== typeof row.value || Array.isArray(value) !== Array.isArray(row.value))
    throw new Error(`${row.name}: '${words}' is not ${kindOfValue(row.value)}`);
  return value;
}
const kindOfValue = (value: Value) =>
  Array.isArray(value) ? "a list such as [1, 2]" : typeof value === "number" ? "a number" : "true or false";

/** The levels of a row in the tree: its place, then the dots of its name but the last. */
export const levels = (row: Row) => [...row.place.split(" / "), ...row.name.split(".").slice(0, -1)];
export const leaf = (row: Row) => row.name.split(".").at(-1)!;

export interface Branch { name: string; path: string; children: Branch[]; count: number }

export function tree(rows: Row[]): Branch[] {
  const top: Branch = { name: "", path: "", children: [], count: 0 };
  for (const row of rows) {
    let at = top;
    for (const name of levels(row)) {
      const path = at.path ? `${at.path}/${name}` : name;
      let next = at.children.find((b) => b.name === name);
      if (!next) at.children.push((next = { name, path, children: [], count: 0 }));
      next.count++;
      at = next;
    }
  }
  return top.children;
}
export const inside = (row: Row, path: string) => `${levels(row).join("/")}/`.startsWith(`${path}/`);

export interface Filter { words: string; changed: boolean; differs: boolean }

/** True when the rover runs another value than the file has. */
export const differs = (row: Row) => row.running !== null && !same(row.running, row.value);

export class Edits {
  private edits = new Map<string, Edit>();

  get size() { return this.edits.size; }
  get ids() { return [...this.edits.keys()]; }
  get(id: string) { return this.edits.get(id); }

  /** A field was changed. Back at the value of the file it is no edit any more. */
  set(row: Row, text: string): void {
    const base = this.edits.get(row.id)?.base ?? row.value;
    let back = false;
    try {
      back = same(parse(row, text), row.value);
    } catch {
      // not finished typing: it stays an edit, and cannot be sent
    }
    if (back) this.edits.delete(row.id);
    else this.edits.set(row.id, { text, base });
  }
  drop(id: string): void { this.edits.delete(id); }
  clear(): void { this.edits.clear(); }

  /** The file got another value while the field was being edited. */
  conflict(row: Row): boolean {
    const edit = this.edits.get(row.id);
    return !!edit && !same(edit.base, row.value);
  }

  /** Rows that are gone, or that the file now has as edited, are no edits any more. */
  tidy(rows: Map<string, Row>): void {
    for (const id of this.ids) {
      const row = rows.get(id);
      if (row) this.set(row, this.edits.get(id)!.text);
      else this.drop(id);
    }
  }

  /** What to send; throws for the first value that cannot be. */
  changes(rows: Map<string, Row>): { id: string; value: Value }[] {
    return this.ids.map((id) => ({ id, value: parse(rows.get(id)!, this.edits.get(id)!.text) }));
  }

  /** Live values alone may be applied or saved; one that needs a restart leaves only the restart. */
  buttons(rows: Map<string, Row>): { live: boolean; restart: boolean; invalid: string } {
    if (!this.size) return { live: false, restart: false, invalid: "" };
    let invalid = "";
    try {
      this.changes(rows);
    } catch (error) {
      invalid = (error as Error).message;
    }
    const restart = this.ids.some((id) => rows.get(id)!.kind !== "live");
    return { live: !restart && !invalid, restart: restart && !invalid, invalid };
  }
}

export function visible(rows: Row[], filter: Filter, path: string, edits: Edits): Row[] {
  const words = filter.words.toLowerCase().split(/\s+/).filter(Boolean);
  const search = words.length > 0 || filter.changed || filter.differs;
  return rows.filter((row) => {
    if (filter.changed && !edits.get(row.id)) return false;
    if (filter.differs && !differs(row)) return false;
    const text = `${row.place} ${row.name} ${row.comment} ${row.nodes.join(" ")}`.toLowerCase();
    return words.every((word) => text.includes(word)) && (search || inside(row, path));
  });
}

/** What a restart of these rows does, for the question before it. */
export function restartWords(rows: Row[]): string {
  const lines = [];
  const nodes = [...new Set(rows.filter((r) => r.kind === "program").flatMap((r) => r.nodes))].sort();
  if (nodes.length) lines.push(`These programs restart and do nothing for a few seconds: ${nodes.join(", ")}.`);
  const parts = [...new Set(rows.filter((r) => r.kind === "rebuild").flatMap((r) => r.nodes))].sort();
  if (parts.length) lines.push(`${parts.join(", ")}: the motors stop, and move again after the sticks were let go.`);
  if (rows.some((r) => r.kind === "can")) {
    lines.push("The whole CAN system restarts: no board answers for about 15 seconds.");
    if (rows.some((r) => r.kind === "can" && r.file.endsWith("boards.yaml")))
      lines.push("Values of a wheel board are built into its firmware: after this change the board is refused until it is flashed.");
  }
  if (nodes.includes("brake")) lines.push("The brake node starts RELEASED.");
  lines.push("Nothing brakes by itself. Stop the rover first.", "The values are saved in the files. Continue?");
  return lines.join("\n\n");
}
