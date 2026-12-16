// What navigation reports (map, where the rover is on it, planned path, goal) and the two things it can be told:
// go to a point or along a route of points, and cancel.
import { config } from "../config";
import type { NavRemote } from "./control";
import type { DataSource } from "./source";
import type { Store } from "./store";
import type { OccupancyGrid, Path } from "./types";

export interface Point { x: number; y: number } // m, x east, y north
export interface Pose extends Point { yaw: number }

interface Transform {
  header: { frame_id: string };
  child_frame_id: string;
  transform: { translation: Point; rotation: { x: number; y: number; z: number; w: number } };
}
export type Costmap = "local" | "global";
/** A grid with where its south west corner is on the map, and which way it is turned. */
export interface Layer { grid: OccupancyGrid; origin: Pose }
const UNWANTED_MS = 2000;

interface GoalStatus { goal_info: { stamp: { sec: number; nanosec: number } }; status: number }
interface Feedback { distance_remaining: number; estimated_time_remaining: { sec: number } }

// action_msgs/GoalStatus: accepted, executing, canceling, succeeded, canceled, aborted
const STATES = ["Unknown", "Starting", "Driving to the goal", "Cancelling", "Goal reached", "Cancelled", "Failed"];
const ROUTE_STATES = ["Unknown", "Starting the route", "Driving the route", "Cancelling the route", "Route finished",
  "Route cancelled", "Route failed"];
const ACTIVE = [1, 2, 3];

/** The pose of `inner`, given in the frame that `outer` places. */
export function compose(outer: Pose, inner: Pose): Pose {
  const c = Math.cos(outer.yaw), s = Math.sin(outer.yaw);
  return { x: outer.x + c * inner.x - s * inner.y, y: outer.y + s * inner.x + c * inner.y, yaw: outer.yaw + inner.yaw };
}

export class Navigation {
  private transforms = new Map<string, { pose: Pose; at: number }>(); // by "parent child"
  private status?: number; // of the leg or single goal being driven
  private route?: number; // of the waypoint follower
  private next = 0; // index of the waypoint the follower is heading to
  private feedback?: Feedback;
  goal?: Point;
  private costmaps = new Map<Costmap, { stop: () => void; wanted: number; grid?: OccupancyGrid }>();
  /** The Manual / Autonomous switch of the dashboard. In Autonomous the drive keys do nothing. */
  autonomous = false;

  constructor(private source: DataSource, private store: Store, private now: () => number,
    private remote?: NavRemote) {
    const t = config.topics;
    source.subscribe(t.tf, (msg) => this.onTransforms((msg as { transforms: Transform[] }).transforms));
    const list = (msg: unknown) => (msg as { status_list: GoalStatus[] }).status_list;
    source.subscribe(t.nav_status, (msg) => this.onStatus("status", list(msg)));
    source.subscribe(t.route_status, (msg) => this.onStatus("route", list(msg)));
    source.subscribe(t.route_feedback, (msg) => {
      const m = msg as { current_waypoint?: number; feedback?: { current_waypoint: number } };
      this.next = m.feedback?.current_waypoint ?? m.current_waypoint ?? 0;
    });
    // foxglove_bridge describes the action's feedback message flat; in ROS the values are under `feedback`
    source.subscribe(t.nav_feedback, (msg) => (this.feedback = (msg as { feedback?: Feedback }).feedback ?? (msg as Feedback)));
  }

  private onTransforms(transforms: Transform[]): void {
    for (const { header, child_frame_id, transform: { translation, rotation: q } } of transforms) {
      const yaw = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
      this.transforms.set(`${header.frame_id} ${child_frame_id}`,
        { pose: { x: translation.x, y: translation.y, yaw }, at: this.now() });
    }
  }

  private onStatus(which: "status" | "route", list: GoalStatus[]): void {
    const age = (g: GoalStatus) => g.goal_info.stamp.sec + g.goal_info.stamp.nanosec * 1e-9;
    const latest = [...list].sort((a, b) => age(a) - age(b)).at(-1);
    const next = list.find((g) => ACTIVE.includes(g.status))?.status ?? latest?.status;
    const before = this[which];
    if (next === before) return;
    const route = which === "route";
    // the first message may be about a goal from before the page was opened: do not announce it
    if (before !== undefined || ACTIVE.includes(next ?? 0))
      this.store.log(`${route ? "Route" : "Navigation"}: ${route ? ROUTE_STATES[next ?? 0] : STATES[next ?? 0]}`,
        next === 6 ? "bad" : "info");
    // a goal that starts, whoever sent it, moves the switch: the keys must not fight it
    if (!this.active && ACTIVE.includes(next ?? 0)) this.autonomous = true;
    this[which] = next;
    if (which === "status" && !ACTIVE.includes(next ?? 0)) this.feedback = undefined;
  }

  /** Where the rover is on the map, or nothing when no map frame is being reported. */
  pose(): Pose | undefined {
    const { map, odom, base } = config.frames;
    const outer = this.transforms.get(`${map} ${odom}`), inner = this.transforms.get(`${odom} ${base}`);
    const fresh = (t?: { at: number }) => !!t && (this.now() - t.at) / 1000 <= config.stale_after;
    return fresh(outer) && fresh(inner) ? compose(outer!.pose, inner!.pose) : undefined;
  }

  /** A costmap placed on the map. Asking subscribes: they are large, so one nobody asks for is dropped again. */
  costmap(which: Costmap): Layer | undefined {
    let entry = this.costmaps.get(which);
    if (!entry) {
      const kept: { stop: () => void; wanted: number; grid?: OccupancyGrid } = { stop: () => {}, wanted: 0 };
      this.costmaps.set(which, (entry = kept));
      kept.stop = this.source.subscribe(config.topics[`${which}_costmap`], (msg) => (kept.grid = msg as OccupancyGrid));
    }
    entry.wanted = this.now();
    const grid = entry.grid;
    if (!grid) return;
    const { map, odom } = config.frames;
    const { x, y } = grid.info.origin.position;
    const corner = { x, y, yaw: 0 };
    if (grid.header?.frame_id === map) return { grid, origin: corner };
    const outer = this.transforms.get(`${map} ${odom}`);
    return grid.header?.frame_id === odom && outer ? { grid, origin: compose(outer.pose, corner) } : undefined;
  }

  /** Call regularly. */
  dropUnwanted(): void {
    for (const [which, entry] of this.costmaps) {
      if (this.now() - entry.wanted <= UNWANTED_MS) continue;
      entry.stop();
      this.costmaps.delete(which);
    }
  }

  get grid(): OccupancyGrid | undefined {
    return this.store.get<OccupancyGrid>(config.topics.map);
  }

  /** The index of the waypoint being driven to, while a route is running. */
  get waypoint(): number | undefined {
    return ACTIVE.includes(this.route ?? 0) ? this.next : undefined;
  }

  get active(): boolean {
    return this.waypoint !== undefined || ACTIVE.includes(this.status ?? 0);
  }

  get state(): string {
    if (this.waypoint !== undefined) return `Driving to waypoint ${this.waypoint + 1}`;
    if (this.route !== undefined) return ROUTE_STATES[this.route];
    return this.status === undefined ? "No goal" : STATES[this.status];
  }

  /** m and s still to go, while a goal is active. */
  get remaining(): { distance: number; seconds: number } | undefined {
    const f = ACTIVE.includes(this.status ?? 0) ? this.feedback : undefined;
    return f && { distance: f.distance_remaining, seconds: f.estimated_time_remaining.sec };
  }

  get path(): Point[] {
    if (!this.active) return [];
    return this.store.get<Path>(config.topics.plan)?.poses.map((p) => p.pose.position) ?? [];
  }

  /** Arrive facing the way it came. */
  private arrival(from: Point, to: Point): number {
    return Math.atan2(to.y - from.y, to.x - from.x);
  }

  private poseStamped(from: Point, to: Point) {
    const yaw = this.arrival(from, to);
    return {
      header: { stamp: { sec: 0, nanosec: 0 }, frame_id: config.frames.map },
      pose: {
        position: { x: to.x, y: to.y, z: 0 },
        orientation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) },
      },
    };
  }

  /** Ask navigation to drive to a point of the map. A route that is running is cancelled first. */
  async send(point: Point): Promise<void> {
    const from = this.pose();
    if (!from) {
      this.store.log("No map yet, goal not sent", "warn");
      return;
    }
    // otherwise the follower would take the new goal for a failed leg and carry on with the route
    if (this.remote) {
      try {
        if (this.waypoint !== undefined) await this.remote.cancel();
        await this.remote.goal([point.x, point.y, this.arrival(from, point)]);
      } catch (error) {
        this.store.log(`Goal not sent: ${(error as Error).message}`, "warn");
        return;
      }
    } else {
      if (this.waypoint !== undefined) await this.stop(config.services.route_cancel);
      this.source.publish(config.topics.goal_pose, this.poseStamped(from, point));
    }
    this.route = undefined;
    this.goal = point;
    this.store.log(`Goal sent: x ${point.x.toFixed(1)} m, y ${point.y.toFixed(1)} m`);
  }

  /** Hand the points to Nav2's waypoint follower, which drives them in order, with or without this page. */
  async follow(points: Point[]): Promise<void> {
    const from = this.pose();
    if (!from || !points.length) {
      this.store.log(from ? "No waypoints to drive" : "No map yet, route not sent", "warn");
      return;
    }
    this.goal = undefined;
    this.next = 0;
    if (this.remote) {
      try {
        await this.remote.route(points.map((p, i) => [p.x, p.y, this.arrival(i ? points[i - 1] : from, p)]));
        this.store.log(`Route sent: ${points.length} waypoints`);
      } catch (error) {
        this.store.log(`Route not sent: ${(error as Error).message}`, "warn");
      }
      return;
    }
    const goal = {
      number_of_loops: 0,
      goal_index: 0,
      poses: points.map((p, i) => this.poseStamped(i ? points[i - 1] : from, p)),
    };
    const uuid = Array.from(crypto.getRandomValues(new Uint8Array(16)));
    // the bridge may describe the request flat or with the goal under `goal`: give both
    const reply = (await this.source.call(config.services.route_start, { goal_id: { uuid }, goal, ...goal })) as
      { accepted?: boolean; message?: string };
    if (reply.accepted) this.store.log(`Route sent: ${points.length} waypoints`);
    else this.store.log(reply.message ?? "Navigation refused the route", "warn");
  }

  private async stop(service: string): Promise<{ return_code?: number; message?: string }> {
    const everything = { goal_info: { goal_id: { uuid: new Array(16).fill(0) }, stamp: { sec: 0, nanosec: 0 } } };
    return (await this.source.call(service, everything)) as { return_code?: number; message?: string };
  }

  /** Manual cancels whatever navigation is doing. */
  setAutonomous(on: boolean): void {
    if (on === this.autonomous) return;
    this.autonomous = on;
    this.store.log(on ? "Autonomous: the drive keys are off" : "Manual: the drive keys are on");
    if (!on && (this.active || this.pose())) void this.cancel();
  }

  /** Cancels the route and every navigation goal, whoever sent them. */
  async cancel(): Promise<void> {
    if (this.remote) {
      try {
        this.store.log((await this.remote.cancel()) ? "Cancel accepted" : "Nothing to cancel");
      } catch (error) {
        this.store.log(`Not cancelled: ${(error as Error).message}`, "warn");
      }
      return;
    }
    // the route first, or the follower moves on to its next point
    const route = await this.stop(config.services.route_cancel);
    const goal = await this.stop(config.services.nav_cancel);
    if (route.return_code === 0 || goal.return_code === 0) this.store.log("Cancel accepted");
    else this.store.log(goal.message ?? "Nothing to cancel", "warn");
  }
}
