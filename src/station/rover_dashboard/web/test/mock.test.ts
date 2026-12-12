import { describe, expect, it } from "vitest";
import { config } from "../src/config";
import { MockSource } from "../src/data/mock";
import { Store } from "../src/data/store";
import type { Bool, CameraAims, Odometry } from "../src/data/types";

const t = config.topics;

function setup(scenario?: "link_lost") {
  let time = 0;
  const source = new MockSource(scenario);
  const store = new Store(source, Object.values(t), () => time);
  const run = (seconds: number, each?: () => void) => {
    for (let i = 0; i < Math.round(seconds / 0.05); i++) {
      time += 50;
      each?.();
      source.step(0.05);
    }
  };
  const drive = () => source.publish(t.keys, { axes: [1, 0, 0.5], buttons: [0] });
  const speed = () => store.get<Odometry>(t.wheel_odom)!.twist.linear.x;
  return { source, store, run, drive, speed };
}

describe("mock rover", () => {
  it("drives while keys arrive, and stops when they stop", () => {
    const { run, drive, speed } = setup();
    run(0.2, drive);
    expect(speed()).toBeGreaterThan(0);
    run(0.7);
    expect(speed()).toBe(0);
  });

  it("does not drive while the brake is on", async () => {
    const { source, store, run, drive, speed } = setup();
    await source.call(config.services.brake_request, { data: true });
    run(0.2, drive);
    expect(store.get<Bool>(t.brake)!.data).toBe(true);
    expect(speed()).toBe(0);
  });

  it("reports where a camera was aimed", () => {
    const { source, store, run } = setup();
    source.publish(t.camera_aim_request, { camera: "zed", tilt: 0.72 });
    source.publish(t.camera_aim_request, { camera: "zed", pan: -0.4 }); // before the tilt is reported back
    run(0.1);
    expect(store.get<CameraAims>(t.camera_aim)!.aims.find((a) => a.camera === "zed")).toMatchObject({ pan: -0.4, tilt: 0.72 });
  });

  it("goes silent when the link is lost", () => {
    const { store, run } = setup("link_lost");
    run(2);
    expect(store.silence()).toBeLessThan(config.link_lost_after);
    run(3);
    expect(store.silence()).toBeGreaterThan(config.link_lost_after);
  });
});
