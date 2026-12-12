import { expect, it } from "vitest";
import { Countdown } from "../src/ui/timer";

it("counts down, pauses, finishes and resets", () => {
  let time = 0;
  const timer = new Countdown(() => time);
  timer.start(0);
  expect(timer.state).toBe("idle");
  timer.start(2);
  time = 30000;
  expect(timer.remaining()).toBe(90);
  timer.pause();
  time = 100000;
  expect(timer.remaining()).toBe(90);
  timer.start(5); // carries on, does not restart
  time = 200000;
  expect(timer.state).toBe("done");
  expect(timer.remaining()).toBe(0);
  timer.reset();
  expect(timer.state).toBe("idle");
});

it("is the same in a second window", () => {
  let time = 0;
  const first = new Countdown(() => time), second = new Countdown(() => time);
  first.start(1);
  time = 20000;
  second.load(first.save());
  expect([second.state, second.remaining()]).toEqual(["running", 40]);
  second.load(null);
  expect(second.state).toBe("idle");
});
