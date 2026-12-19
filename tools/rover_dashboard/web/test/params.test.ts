import { describe, expect, it } from "vitest";
import { differs, Edits, type Kind, parse, restartWords, type Row, tree, visible } from "../src/data/params";

const row = (id: string, kind: Kind = "live", value: Row["value"] = 2.5, more: Partial<Row> = {}): Row =>
  ({ id, place: "Drive / Wheel loops", name: `steer.${id}`, value, file: "loops.yaml", nodes: ["wheel_controller"], kind, comment: "", running: value, ...more });
const all = (...rows: Row[]) => new Map(rows.map((r) => [r.id, r]));

describe("the buttons of the Parameters page", () => {
  it("offers apply and save for live values, and only the restart once one needs it", () => {
    const kp = row("kp"), id = row("node_id", "can", 1), edits = new Edits(), rows = all(kp, id);
    expect(edits.buttons(rows)).toMatchObject({ live: false, restart: false });
    edits.set(kp, "3");
    expect(edits.buttons(rows)).toMatchObject({ live: true, restart: false });
    edits.set(id, "12");
    expect(edits.buttons(rows)).toMatchObject({ live: false, restart: true });
    expect(edits.changes(rows)).toEqual([{ id: "kp", value: 3 }, { id: "node_id", value: 12 }]);
  });

  it("offers nothing while a value cannot be read", () => {
    const kp = row("kp"), edits = new Edits();
    edits.set(kp, "3..1");
    expect(edits.buttons(all(kp))).toEqual({ live: false, restart: false, invalid: "steer.kp: '3..1' is not a number" });
  });
});

describe("edits", () => {
  it("is none once the field has the value of the file again", () => {
    const kp = row("kp"), edits = new Edits();
    edits.set(kp, "3");
    edits.set(kp, "2.50");
    expect(edits.size).toBe(0);
  });

  it("notices a file that changed meanwhile, and forgets an edit the file now has", () => {
    const kp = row("kp"), edits = new Edits();
    edits.set(kp, "3");
    const other = row("kp", "live", 4);
    edits.tidy(all(other));
    expect(edits.conflict(other)).toBe(true);
    edits.tidy(all(row("kp", "live", 3)));
    expect(edits.size).toBe(0);
  });

  it("reads each type as the file has it", () => {
    expect([parse(row("a"), ".5"), parse(row("b", "live", true), "false"), parse(row("c", "live", [1, 2]), "[3, 4]"), parse(row("d", "live", "x"), " y ")])
      .toEqual([0.5, false, [3, 4], "y"]);
    expect(() => parse(row("b", "live", true), "1")).toThrow("true or false");
    expect(() => parse(row("c", "live", [1]), "3")).toThrow("a list");
  });
});

describe("the tree", () => {
  it("has the place, then the dots of the name", () => {
    const [drive] = tree([row("kp"), row("ki"), row("x", "live", 1, { name: "update_rate" })]);
    expect([drive.name, drive.count, drive.children[0].name, drive.children[0].children.map((b) => [b.name, b.count])])
      .toEqual(["Drive", 3, "Wheel loops", [["steer", 2]]]);
  });

  it("finds by name, node and meaning, wherever it is", () => {
    const rows = [row("kp", "live", 1, { comment: "duty per rad" }), row("deadzone")];
    const find = (words: string) => visible(rows, { words, changed: false, differs: false }, "Arm", new Edits()).map((r) => r.id);
    expect([find("wheel_controller kp"), find("duty"), find("")]).toEqual([["kp"], ["kp"], []]);
  });

  it("knows a rover that runs another value, and one that is off", () => {
    expect([differs(row("a", "live", 1, { running: 2 })), differs(row("a", "live", 1, { running: null }))]).toEqual([true, false]);
  });
});

describe("the question before a restart", () => {
  it("says what stops, that nothing brakes, and what a board needs", () => {
    const words = restartWords([row("mode", "program"), row("node_id", "can", 1, { file: "configs/can/boards.yaml" })]);
    expect(words).toContain("wheel_controller");
    expect(words).toContain("flashed");
    expect(words).toContain("Nothing brakes by itself");
  });
});
