import { expect, it } from "vitest";
import { popoutAddress } from "../src/ui/popout";

it("gives a new window the same data source and nothing else of this one", () => {
  expect(popoutAddress("?bridge=ws://a:1&screen=drive", { pop: "camera", camera: "zed" }))
    .toBe("?pop=camera&camera=zed&bridge=ws%3A%2F%2Fa%3A1");
});
