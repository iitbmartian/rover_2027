import { describe, expect, it } from "vitest";
import { config } from "../src/config";
import { BatteryJudge, batteryLimits } from "../src/data/battery";
import { batteryWords, driveVerdict, heardHealth, roverVerdict, verdict } from "../src/panels/health";
import { bySave, type LiveChange } from "../src/panels/live";
import { duration, number } from "../src/ui/format";

const t = config.topics;
const reader = (topics: Record<string, { msg: unknown; age: number }>) => ({
  get: <T>(topic: string) => topics[topic]?.msg as T | undefined,
  age: (topic: string) => topics[topic]?.age ?? Infinity,
});
const hot = { status: [{ name: "health/computers", level: 2, message: "jetson: CPU at 85 degC", values: [] }] };

describe("the health of the rover", () => {
  it("says the verdict in the words of rover_health", () => {
    expect(verdict(reader({ [t.health_computers]: { msg: hot, age: 0.5 } }), t.health_computers))
      .toEqual({ level: "bad", words: "jetson: CPU at 85 degC", known: true });
  });

  it("joins the verdicts: the worst one, and a silent computers verdict is not an ok", () => {
    const ok = { msg: { status: [{ name: "x", level: 0, message: "ok", values: [] }] }, age: 0.5 };
    const say = (topics: Parameters<typeof reader>[0]) => roverVerdict(reader(topics));
    expect(say({}).known).toBe(false);
    expect(say({ [t.health_computers]: ok })).toEqual({ level: "ok", words: "ok", known: true });
    expect(say({ [t.health_computers]: { msg: hot, age: 0.5 } }))
      .toEqual({ level: "bad", words: "computers: jetson: CPU at 85 degC", known: true });
    expect(say({ [t.health_mobility]: ok })).toEqual({ level: "dim", words: "computers: no data", known: true });
  });

  it("judges the drive from the joint health and from what the loops say", () => {
    const joints = (level: number, message: string) => ({ msg: { status: [{ name: "joint_states", level, message, values: [] }] }, age: 0.5 });
    const loops = (state: number, reason: string) => ({ msg: { state, brake: false, steer_mode: "crab", reason }, age: 0.5 });
    const say = (topics: Parameters<typeof reader>[0]) => driveVerdict(reader(topics));
    expect(say({}).known).toBe(false);
    expect(say({ [t.health_mobility]: joints(0, "ok"), [t.drive_state]: loops(1, "") }))
      .toEqual({ level: "ok", words: "ok", known: true });
    expect(say({ [t.health_mobility]: joints(2, "no joint states"), [t.drive_state]: loops(5, "no_joint_states") }))
      .toEqual({ level: "bad", words: "no joint states; no_joint_states", known: true });
    expect(say({ [t.health_mobility]: joints(0, "ok"), [t.drive_state]: loops(1, "fl_drive: no speed, feed forward only") }).level)
      .toBe("warn");
    expect(say({ [t.drive_state]: loops(3, "brake engaged, wheels held still") }).level).toBe("ok");
  });

  it("shows neither an old verdict nor an old battery voltage", () => {
    const old = reader({ [t.health_computers]: { msg: hot, age: 60 }, [t.power_box]: { msg: { battery_voltage: 24 }, age: 60 } });
    expect(verdict(old, t.health_computers).known).toBe(false);
    expect(batteryWords(old)).toEqual({ words: "no data", level: "dim" });
  });

  const box = (battery_voltage: number, age = 0.1) => ({ [t.power_box]: { msg: { battery_voltage }, age } });

  it("shows the battery by its limits, and no data for a voltage that is not known", () => {
    expect(batteryWords(reader({}))).toBeUndefined();
    expect(batteryWords(reader(box(NaN)))).toEqual({ words: "no data", level: "dim" });
    expect(batteryWords(reader(box(24.13)))).toEqual({ words: "24.1 V", level: "ok" });
    expect(batteryWords(reader(box(batteryLimits.warn - 0.1)))!.level).toBe("warn");
    expect(batteryWords(reader(box(batteryLimits.error - 0.1)))!.level).toBe("bad");
  });

  it("keeps a low battery low until the voltage is back by the margin", () => {
    const judge = new BatteryJudge({ warn: 22.5, error: 21.5, margin: 0.3 });
    expect([22.5, 22.4, 22.7, 22.8, 21.4, 21.7, 21.8, 23].map((v) => judge.judge(v)))
      .toEqual(["ok", "warn", "warn", "ok", "bad", "bad", "warn", "ok"]);
  });

  it("takes the battery into the verdict of the rover, but not into the sound of the health", () => {
    const ok = { [t.health_computers]: { msg: { status: [{ name: "x", level: 0, message: "ok", values: [] }] }, age: 0.5 } };
    const low = reader({ ...ok, ...box(20) });
    expect(roverVerdict(low)).toEqual({ level: "bad", words: "battery: 20.0 V is low", known: true });
    expect(heardHealth(low)).toEqual({ batteryLow: true, healthBad: false });
    expect(roverVerdict(reader({ ...ok, ...box(24) })).level).toBe("ok");
    expect(roverVerdict(reader({ ...ok, ...box(24, 60) }))).toEqual({ level: "dim", words: "battery: no data", known: true });
    expect(heardHealth(reader(ok)).batteryLow).toBeUndefined();
  });

  it("writes unknown values as a dash and times in words", () => {
    expect([number(NaN, 1, "V"), number(undefined, 1), number(24.13, 1, "V")]).toEqual(["—", "—", "24.1 V"]);
    expect([duration(40), duration(7500), duration(200000), duration(NaN)]).toEqual(["40 s", "2 h 5 min", "2 d 7 h", "—"]);
  });
});

describe("live parameters", () => {
  const change = (save: number, node: string, result: LiveChange["result"]) =>
    ({ save, at: save, node, result, name: "kp", old: "1", new: "2", file: "f", reason: "" });

  it("puts the newest save first and names a silent node once", () => {
    const blocks = bySave([change(1, "loops", "applied"), change(2, "brake", "not running"), change(2, "brake", "not running")]);
    expect(blocks.map((b) => [b.save, b.lines.length, b.silent])).toEqual([[2, 0, ["brake"]], [1, 1, []]]);
  });
});
