import { describe, expect, it } from "vitest";
import { config } from "../src/config";
import { compose, Navigation } from "../src/data/navigation";
import type { DataSource } from "../src/data/source";
import { Store } from "../src/data/store";

function setup() {
  let time = 0;
  const listeners = new Map<string, ((msg: unknown) => void)[]>();
  const sent: [string, any][] = [];
  const calls: [string, any][] = [];
  const source: DataSource = {
    subscribe: (topic, f) => {
      listeners.set(topic, [...(listeners.get(topic) ?? []), f]);
      return () => void listeners.set(topic, (listeners.get(topic) ?? []).filter((l) => l !== f));
    },
    topics: () => [],
    publish: (topic, msg) => void sent.push([topic, msg]),
    call: async (service, request) => {
      calls.push([service, request]);
      return { success: false, message: "" };
    },
  };
  const emit = (topic: string, msg: unknown) => listeners.get(topic)?.forEach((f) => f(msg));
  const store = new Store(source, [config.topics.plan], () => time);
  const navigation = new Navigation(source, store, () => time);
  const tf = (parent: string, child: string, x: number, y: number) => emit(config.topics.tf, {
    transforms: [{ header: { frame_id: parent }, child_frame_id: child,
      transform: { translation: { x, y }, rotation: { x: 0, y: 0, z: 0, w: 1 } } }],
  });
  const listening = (topic: string) => !!listeners.get(topic)?.length;
  return { navigation, emit, tf, sent, calls, listening, wait: (s: number) => (time += s * 1000) };
}

describe("navigation", () => {
  it("places a pose through a turned frame", () => {
    const p = compose({ x: 1, y: 2, yaw: Math.PI / 2 }, { x: 3, y: 0, yaw: 0.1 });
    expect([p.x, p.y, p.yaw]).toEqual([expect.closeTo(1), expect.closeTo(5), expect.closeTo(Math.PI / 2 + 0.1)]);
  });

  it("knows the pose only while both transforms are fresh, and sends no goal without it", () => {
    const { navigation, tf, sent, wait } = setup();
    navigation.send({ x: 1, y: 1 });
    expect(sent).toHaveLength(0);
    tf("map", "odom", 1, 0);
    tf("odom", "base_footprint", 2, 0);
    expect(navigation.pose()).toMatchObject({ x: 3, y: 0 });
    navigation.send({ x: 3, y: 4 });
    expect(sent[0][1].header.frame_id).toBe("map");
    wait(config.stale_after + 1);
    expect(navigation.pose()).toBeUndefined();
  });

  it("shows the path only while a goal is active", () => {
    const { navigation, emit } = setup();
    const status = (s: number) => emit(config.topics.nav_status,
      { status_list: [{ goal_info: { stamp: { sec: 1, nanosec: 0 } }, status: s }] });
    emit(config.topics.plan, { poses: [{ pose: { position: { x: 1, y: 1 } } }] });
    status(2);
    expect(navigation.path).toHaveLength(1);
    status(4);
    expect(navigation.path).toHaveLength(0);
    expect(navigation.state).toBe("Goal reached");
  });

  it("goes autonomous when a goal starts, and manual again by the switch", () => {
    const { navigation, emit } = setup();
    expect(navigation.autonomous).toBe(false);
    emit(config.topics.nav_status, { status_list: [{ goal_info: { stamp: { sec: 1, nanosec: 0 } }, status: 2 }] });
    expect(navigation.autonomous).toBe(true);
    navigation.setAutonomous(false);
    expect(navigation.autonomous).toBe(false);
  });

  it("follows a route as one thing, and cancels the route before the leg", async () => {
    const { navigation, emit, tf, calls } = setup();
    tf("map", "odom", 0, 0);
    tf("odom", "base_footprint", 0, 0);
    await navigation.follow([{ x: 1, y: 0 }, { x: 1, y: 1 }]);
    expect(calls[0][0]).toBe(config.services.route_start);
    expect(calls[0][1].poses).toHaveLength(2);
    const status = (topic: string, s: number) =>
      emit(topic, { status_list: [{ goal_info: { stamp: { sec: 1, nanosec: 0 } }, status: s }] });
    status(config.topics.route_status, 2);
    emit(config.topics.route_feedback, { current_waypoint: 1 });
    status(config.topics.nav_status, 4); // the first leg is done, the route is not
    expect([navigation.active, navigation.state]).toEqual([true, "Driving to waypoint 2"]);
    calls.length = 0;
    await navigation.cancel();
    expect(calls.map((c) => c[0])).toEqual([config.services.route_cancel, config.services.nav_cancel]);
    status(config.topics.route_status, 5);
    expect([navigation.active, navigation.state]).toEqual([false, "Route cancelled"]);
  });

  it("asks for a costmap only while it is shown, and places the local one on the map", () => {
    const { navigation, emit, tf, listening, wait } = setup();
    tf("map", "odom", 10, 0);
    expect(navigation.costmap("local")).toBeUndefined();
    expect(listening(config.topics.local_costmap)).toBe(true);
    emit(config.topics.local_costmap, { header: { frame_id: "odom" }, info: { origin: { position: { x: 1, y: 2 } } } });
    expect(navigation.costmap("local")?.origin).toEqual({ x: 11, y: 2, yaw: 0 });
    wait(3);
    navigation.dropUnwanted();
    expect(listening(config.topics.local_costmap)).toBe(false);
  });
});
