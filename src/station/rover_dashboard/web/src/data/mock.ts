// A made up rover that behaves like the real one: brake latch, stop on no command.
// Scenario from the URL: ?scenario=link_lost or board_lost, the default is a healthy rover.
import { config, limits } from "../config";
import type { DataSource } from "./source";
import type { BoardHealth, CameraAim, CameraAimRequest, CanHealth, Joy, ServiceReply, Twist, WheelFeedback } from "./types";
import { DRIVE_VALID, STEER_VALID } from "./types";

export type Scenario = "normal" | "link_lost" | "board_lost";
const COMMAND_TIMEOUT = 0.5; // s, as in rover_mobility
const WHEEL_RADIUS = 0.15; // m, only to make up wheel speeds

const BOARDS: [string, number][] = [
  ["fr", 1], ["fl", 2], ["br", 3], ["bl", 4], ["shoulder", 6],
  ["elbow", 7], ["base", 8], ["wrist", 9], ["gripper", 10],
];

export class MockSource implements DataSource {
  private subscribers = new Map<string, ((msg: unknown) => void)[]>();
  private brake = false;
  private mode = config.modes[0];
  private command: Twist = { linear: { x: 0, y: 0 }, angular: { z: 0 } };
  private commandAge = Infinity;
  private pose = { x: 0, y: 0, yaw: 0.6 };
  private stopped = new Set<string>(["gripper"]);
  private time = 0;
  private aims: CameraAim[] = config.cameras
    .filter((c) => c.pan || c.tilt)
    .map((c) => ({ camera: c.id, pan: 0, tilt: 0 }));

  constructor(public scenario: Scenario = "normal") {}

  subscribe(topic: string, onMessage: (msg: unknown) => void): () => void {
    this.subscribers.set(topic, [...(this.subscribers.get(topic) ?? []), onMessage]);
    return () => this.subscribers.set(topic, (this.subscribers.get(topic) ?? []).filter((l) => l !== onMessage));
  }

  topics() {
    return Object.values(config.topics).map((name) => ({ name: `/${name}`, type: "" }));
  }

  publish(topic: string, msg: unknown): void {
    if (this.scenario === "link_lost") return;
    const t = config.topics;
    if (topic === t.mode_request) {
      this.mode = (msg as { data: string }).data;
    } else if (topic === t.camera_aim_request) {
      const want = msg as CameraAimRequest;
      this.aims = this.aims.map((aim) => (aim.camera === want.camera ? { ...aim, ...want } : aim));
    } else if (topic === t.keys) {
      this.command = this.toTwist(msg as Joy);
      this.commandAge = 0;
    }
  }

  /** Stands in for rover_mobility's teleop_keys. */
  private toTwist({ axes: [fwd, turn, scale], buttons }: Joy): Twist {
    const boost = buttons[0];
    const speed = limits.max_speed * scale * (boost ? config.boost : 1);
    const twist: Twist = { linear: { x: 0, y: 0 }, angular: { z: 0 } };
    if (this.mode === "spot") twist.angular.z = turn * limits.max_spin_rate * scale;
    else if (this.mode === "crab") Object.assign(twist.linear, { x: fwd * speed, y: turn * speed });
    else {
      twist.linear.x = fwd * speed;
      twist.angular.z = turn * limits.max_yaw_rate * scale;
    }
    return twist;
  }

  async call(service: string, request: unknown): Promise<ServiceReply> {
    if (this.scenario === "link_lost") return { success: false, message: "No reply from the rover" };
    if (service === config.services.brake_request) {
      this.brake = (request as { data: boolean }).data;
      this.commandAge = Infinity;
      return { success: true, message: this.brake ? "brake on" : "brake released" };
    }
    if (service === config.services.can_boards) {
      const { boards, enable } = request as { boards: string[]; enable: boolean };
      for (const name of boards) enable ? this.stopped.delete(name) : this.stopped.add(name);
      return { success: true, message: `${boards.join(", ")} ${enable ? "started" : "stopped"}` };
    }
    if (service === config.services.can_control) {
      const { action } = request as { action: string };
      return { success: true, message: `CAN stack: ${action} done` };
    }
    return { success: false, message: `Unknown service ${service}` };
  }

  private emit(topic: string, msg: unknown): void {
    for (const onMessage of this.subscribers.get(topic) ?? []) onMessage(msg);
  }

  /** Advance the made up rover by dt seconds and publish. */
  step(dt: number): void {
    this.time += dt;
    this.commandAge += dt;
    // the link drops after a few seconds, so that there are old values to grey out
    if (this.scenario === "link_lost" && this.time > 3) return;

    const moving = !this.brake && this.commandAge <= COMMAND_TIMEOUT;
    const { x: vx, y: vy } = moving ? this.command.linear : { x: 0, y: 0 };
    const wz = moving ? this.command.angular.z : 0;
    this.pose.yaw += wz * dt;
    this.pose.x += (vx * Math.cos(this.pose.yaw) - vy * Math.sin(this.pose.yaw)) * dt;
    this.pose.y += (vx * Math.sin(this.pose.yaw) + vy * Math.cos(this.pose.yaw)) * dt;

    const t = config.topics;
    this.emit(t.link, { latency: 40 + Math.round(3 * Math.sin(this.time)), loss: 0, use: 31, rated: 50 });
    const lost = (name: string) => this.scenario === "board_lost" && name === "bl";
    const speed = Math.hypot(vx, vy);
    this.emit(t.camera_aim, { aims: this.aims });
    this.emit(t.brake, { data: this.brake });
    this.emit(t.steer_mode, { data: this.mode });
    this.emit(t.wheel_odom, { pose: { ...this.pose }, twist: { linear: { x: vx, y: vy }, angular: { z: wz } } });
    const feedback: WheelFeedback = {
      modules: (["fl", "fr", "bl", "br"] as const).map((wheel) => ({
        wheel,
        steer_position: this.mode === "crab" ? Math.atan2(vy, vx || 1e-9) : 0,
        drive_velocity: speed / WHEEL_RADIUS,
        drive_current: 0.4 + speed * 1.8,
        flags: lost(wheel) ? 0 : STEER_VALID | DRIVE_VALID,
      })),
    };
    this.emit(t.wheel_feedback, feedback);

    const boards: BoardHealth[] = BOARDS.map(([name, node_id]) => {
      const state = this.stopped.has(name) ? 4 : lost(name) ? 3 : 1;
      return {
        name,
        node_id,
        state,
        reason: state === 4 ? "Stopped by command" : state === 3 ? "No frames from the board" : "",
        rx_rate: state === 1 ? 98 + Math.round(Math.sin(this.time + node_id)) : 0,
        last_age: state === 1 ? 0.01 : state === 3 ? this.time : -1,
        longest_gap: state === 1 ? 0.03 : 0,
        heartbeat_delay: state === 1 && !["shoulder", "elbow"].includes(name) ? 0.002 : -1,
      };
    });
    const health: CanHealth = {
      connected: true, bus_state: "ok", bus_load: 0.34, error_frames: 0,
      kernel_dropped: 0, unknown_ids: 0, driver_alive: true, boards,
    };
    this.emit(t.can_health, health);

    for (const axis of ["shoulder", "elbow"]) {
      const ready = axis === "shoulder";
      this.emit(t.odrive_status, { axis, axis_error: 0, axis_state: ready ? 8 : 1, ready, heartbeat_lost: false });
    }
    this.emit(t.arm_command, { pos_vel: true, pos1: 0.42, pos2: 1.1, vel1: 0, vel2: 0 });
    this.emit(t.wrist, { quad_1: 10432, quad_2: 9981, current_1: 212, current_2: 208 });
    this.emit(t.base, { quad_1: 5120, quad_2: 2450, current: 190 });
    if (!this.stopped.has("gripper")) this.emit(t.gripper, { quad_1: 84, quad_2: 17, current_1: 12, current_2: 11 });
  }
}
