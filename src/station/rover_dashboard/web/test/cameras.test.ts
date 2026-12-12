import { describe, expect, it } from "vitest";
import { config } from "../src/config";
import { CameraBoards, onPicture, PAN, TILT } from "../src/data/cameras";
import type { DataSource } from "../src/data/source";
import { Store } from "../src/data/store";
import type { ServiceReply } from "../src/data/types";

const t = config.topics;
const s = config.services;

/** A rover that records what it is asked and answers as `answer` says. */
function setup(answer: (service: string) => object = () => ({ accepted: true, success: true, message: "ok" })) {
  const listeners = new Map<string, (msg: unknown) => void>();
  const calls: [string, any][] = [];
  const source: DataSource = {
    subscribe: (topic, listener) => {
      listeners.set(topic, listener);
      return () => listeners.delete(topic);
    },
    topics: () => [],
    publish: () => {},
    call: async (service, request) => {
      calls.push([service, request]);
      return answer(service) as ServiceReply;
    },
  };
  const store = new Store(source, [t.camera_mode, t.camera_names, t.camera_joints], () => 0);
  const log: string[] = [];
  const boards = new CameraBoards(source, store, (text) => log.push(text));
  const emit = (topic: string, msg: unknown) => listeners.get(topic)!(msg);
  const show = (mode: number) => {
    emit(t.camera_names, { data: "cam1,cam2,cam3" });
    emit(t.camera_mode, { data: mode });
  };
  return { boards, calls, log, emit, show };
}

describe("a click on the picture", () => {
  const picture = { width: 1920, height: 1080 };

  it("is a fraction of the picture, not of the box around it", () => {
    // a square box: the picture is 400 by 225 in it, with a bar of 87.5 above and below
    expect(onPicture({ width: 400, height: 400 }, picture, 100, 200)).toEqual({ x_norm: 0.25, y_norm: 0.5 });
    expect(onPicture({ width: 800, height: 225 }, picture, 300, 45)).toEqual({ x_norm: 0.25, y_norm: 0.2 });
  });

  it("is nothing beside the picture", () => {
    expect(onPicture({ width: 400, height: 400 }, picture, 100, 40)).toBeUndefined();
    expect(onPicture({ width: 800, height: 225 }, picture, 100, 100)).toBeUndefined();
  });

  it("goes to the rover, and a refusal is logged", async () => {
    const { boards, calls, log } = setup(() => ({ success: false, message: "that point is not on a camera" }));
    await boards.click({ x_norm: 0.9, y_norm: 0.9 });
    expect(calls).toEqual([[s.camera_select, { x_norm: 0.9, y_norm: 0.9 }]]);
    expect(log).toEqual(["that point is not on a camera"]);
  });
});

describe("the camera shown large", () => {
  it("is named by the mode, none in the grid", () => {
    const { boards, show } = setup();
    expect(boards.large).toBeUndefined();
    show(2);
    expect(boards.large).toBe("cam2");
    show(0);
    expect(boards.large).toBeUndefined();
  });

  it("has the angles the rover reports, in degrees", () => {
    const { boards, emit } = setup();
    emit(t.camera_joints, { name: ["cam1_pan", "cam2_tilt", "cam2_pan"], position: [0, Math.PI / 4, Math.PI / 2] });
    expect(boards.angles("cam2")).toEqual({ pan: 90, tilt: 45 });
    expect(boards.angles("cam3")).toEqual({ pan: undefined, tilt: undefined });
  });
});

describe("a turn", () => {
  it("sends the goal of the large camera and then asks for its result", async () => {
    const { boards, calls, log, show } = setup();
    show(2);
    await boards.turn(PAN, -1);
    expect(calls.map(([service]) => service)).toEqual([s.camera_jog, s.camera_jog_result]);
    const goal = calls[0][1];
    expect(goal).toMatchObject({ camera: "cam2", servo: PAN, delta: -config.jog_step });
    expect(goal.goal_id.uuid).toHaveLength(16);
    expect(calls[1][1]).toEqual({ goal_id: goal.goal_id });
    expect(log).toEqual([]);
  });

  it("is not sent from the grid", async () => {
    const { boards, calls, show } = setup();
    show(0);
    await boards.turn(TILT, 1);
    expect(calls).toEqual([]);
  });

  it("is dropped while the one before still moves", async () => {
    const { boards, calls, show } = setup();
    show(1);
    await Promise.all([boards.turn(TILT, 1), boards.turn(TILT, 1)]);
    expect(calls).toHaveLength(2);
    await boards.turn(TILT, 1);
    expect(calls).toHaveLength(4);
  });

  it("says why the rover did not move", async () => {
    const { boards, log, show } = setup((service) =>
      service === s.camera_jog ? { accepted: true } : { success: false, message: "refused: the brake is on" });
    show(1);
    await boards.turn(PAN, 1);
    expect(log).toEqual(["cam1: refused: the brake is on"]);
  });

  it("asks for no result when the goal was not taken", async () => {
    const { boards, calls, log, show } = setup(() => ({ success: false, message: "Service is not available" }));
    show(1);
    await boards.turn(PAN, 1);
    expect(calls).toHaveLength(1);
    expect(log).toEqual(["cam1: Service is not available"]);
  });
});
