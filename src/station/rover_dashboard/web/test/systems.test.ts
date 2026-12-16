import { describe, expect, it } from "vitest";
import type { CanHealth } from "../src/data/types";
import { boardSummary, canBoards, canBuses } from "../src/panels/systems";

const health = (...boards: [string, number][]) => ({
  connected: true, bus_state: "ok", driver_alive: true,
  boards: boards.map(([name, state]) => ({ name, state, node_id: 1, reason: "" })),
}) as unknown as CanHealth;
const reader = (topics: Record<string, { msg: CanHealth; age: number }>) => ({
  get: <T>(topic: string) => topics[topic]?.msg as T | undefined,
  age: (topic: string) => topics[topic]?.age ?? Infinity,
});

describe("the CAN buses", () => {
  it("finds the drive bus under the old and the new topic name", () => {
    for (const topic of ["can/health", "can/can0/health"]) {
      const buses = canBuses(reader({ [topic]: { msg: health(["fl", 1]), age: 0.2 } }));
      expect(buses.map((b) => b.name)).toEqual(["can0"]);
    }
  });

  it("does not keep a board healthy once its bus is silent", () => {
    const [board] = canBoards(reader({ "can/health": { msg: health(["fl", 1]), age: 10 } }));
    expect([board.state, board.stale]).toEqual([0, true]);
  });

  it("sums up the boards with the worst colour", () => {
    const store = reader({ "can/health": { msg: health(["fl", 1], ["fr", 3], ["br", 3]), age: 0.2 } });
    expect(boardSummary(store, "can0")).toEqual({ words: "fl healthy; fr, br lost", level: "bad" });
    expect(boardSummary(store, "can1").words).toBe("no data");
  });
});
