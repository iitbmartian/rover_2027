import { expect, test } from "vitest";
import { format } from "../src/data/format";

test("nested fields are indented and short lists stay on one line", () => {
  const msg = { header: { frame_id: "base" }, name: ["a", "b"], effort: new Float64Array([0.5, -1]) };
  expect(format(msg)).toBe('header:\n  frame_id: "base"\nname: ["a", "b"]\neffort: [0.5, -1]');
});

test("a long array is cut and says how long it is", () => {
  expect(format({ data: new Uint8Array(1000) })).toContain("… (1000 items)");
});
