import { expect, it } from "vitest";
import { Launcher, type LaunchState } from "../src/data/launcher";
import { book, first, type Heard, SoundWatch } from "../src/data/sounds";

const calm: Heard = { silence: 0, boards: [], processes: [], failure: "", stopping: false, stopped: false, bench: [] };
function watcher() {
  let time = 0;
  const watch = new SoundWatch(() => time, book);
  return (change: Partial<Heard> = {}, after = 0.2) => {
    time += after;
    return [...watch.look({ ...calm, ...change })].sort();
  };
}

it("says nothing about what was so from the start", () => {
  const look = watcher();
  expect(look({ brake: true, boards: [["fl", true]], healthBad: true, processes: [["can", true]], failure: "old" })).toEqual([]);
});

it("sounds once for each change", () => {
  const look = watcher();
  look({ brake: false, boards: [["fl", false]], healthBad: false });
  expect(look({ brake: true })).toEqual(["brake_on"]);
  expect(look({ brake: true })).toEqual([]);
  expect(look({ brake: false, boards: [["fl", true]] })).toEqual(["board_lost", "brake_off"]);
  expect(look({ boards: [["fl", false]], healthBad: true })).toEqual(["board_back", "health_bad"]);
});

it("repeats a lost link until it is back", () => {
  const look = watcher();
  expect(look({ silence: Infinity })).toEqual([]); // never heard is not lost
  look();
  expect(look({ silence: 4 })).toEqual(["link_lost"]);
  expect(look({ silence: 6 }, 2)).toEqual([]);
  expect(look({ silence: 10 }, 4)).toEqual(["link_lost"]);
  expect(look()).toEqual(["link_back"]);
});

it("stays quiet when a person stopped the rover", () => {
  const look = watcher();
  look({ processes: [["mobility", true]] });
  look({ processes: [["mobility", true]], stopping: true });
  expect(look({ silence: 4, processes: [["mobility", false]], stopped: true })).toEqual([]);
  expect(look({ silence: 60, processes: [["mobility", false]], stopped: true }, 50)).toEqual([]);
  expect(look({ processes: [["mobility", true]] })).toEqual(["process_up"]);
});

it("sounds for a process that ends by itself and for a failed start", () => {
  const look = watcher();
  look({ processes: [["can", true]] });
  expect(look({ processes: [["can", false]] })).toEqual(["process_failed"]);
  expect(look({ failure: "full\nno CAN" })).toEqual(["process_failed"]);
  expect(look({ failure: "full\nno CAN" })).toEqual([]);
});

it("sounds for the bench and a low battery", () => {
  const look = watcher();
  expect(look({ bench: ["fl"], batteryLow: false })).toEqual(["bench_start"]);
  expect(look({ bench: [], batteryLow: true })).toEqual(["battery_low", "bench_stop"]);
  expect(look({ batteryLow: true })).toEqual([]);
  expect(look({ batteryLow: true }, 61)).toEqual(["battery_low"]);
});

it("plays the most important of several", () => {
  expect(first(new Set(["process_up", "link_lost"]))).toBe("link_lost");
  expect(first(new Set())).toBeUndefined();
});

it("reads from the server what runs, what failed and what is being stopped", () => {
  const launcher = new Launcher("1:a");
  expect(launcher.heard()).toEqual({ processes: [], failure: "", stopping: false, stopped: false });
  const job = { name: "stop", running: true, ok: null, lines: [] };
  launcher.state = { reachable: true, parts: { mobility: false }, job } as unknown as LaunchState;
  expect(launcher.heard()).toMatchObject({ stopping: true, stopped: true, failure: "" });
  launcher.state = { reachable: false, parts: { mobility: false }, job: { ...job, running: false, ok: false, lines: ["no"] } } as unknown as LaunchState;
  expect(launcher.heard()).toEqual({ processes: [], failure: "stop\nno", stopping: false, stopped: false });
});
