import { describe, expect, it } from "vitest";
import { config } from "../src/config";
import { Bindings } from "../src/ui/bindings";

const actions = Object.keys(config.bindings).map((id) => ({ id, label: id, group: "" }));
const memory = () => {
  const kept = new Map<string, string>();
  return {
    getItem: (k: string) => kept.get(k) ?? null,
    setItem: (k: string, v: string) => void kept.set(k, v),
    removeItem: (k: string) => void kept.delete(k),
  };
};

describe("key bindings", () => {
  it("gives every default its own key", () => {
    expect(new Set(Object.values(config.bindings)).size).toBe(actions.length);
  });

  it("turns the camera boards with the arrows", () => {
    const bindings = new Bindings(actions, config.bindings);
    expect(["ArrowLeft", "ArrowRight", "ArrowUp", "ArrowDown"].map((key) => bindings.actionFor(key)))
      .toEqual(["aim_left", "aim_right", "aim_up", "aim_down"]);
  });

  it("keeps a changed key over a reload, until reset", () => {
    const keep = memory();
    expect(new Bindings(actions, config.bindings, keep).set("forward", "i")).toBeUndefined();
    const again = new Bindings(actions, config.bindings, keep);
    expect(again.actionFor("i")).toBe("forward");
    expect(again.actionFor("w")).toBeUndefined();
    again.reset();
    expect(new Bindings(actions, config.bindings, keep).actionFor("w")).toBe("forward");
  });

  it("never puts two actions on one key", () => {
    const bindings = new Bindings(actions, config.bindings);
    expect(bindings.set("forward", "x")).toContain("already used");
    expect(bindings.get("brake")).toBe("x");
    expect(bindings.get("forward")).toBe("w");
  });
});
