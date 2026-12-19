// Client of the local server started by `rover up`: the page is opened with #launcher=<port>:<token>.

export const NOT_RUNNING = "Start the dashboard with: rover up";
const KEEP = "launcher";
type Keep = Pick<Storage, "getItem" | "setItem">;

export type Job = { name: string; running: boolean; ok: boolean | null; lines: string[] };
export interface LaunchState {
  host: string;
  sim: "" | "gazebo" | "unity"; // the simulator in the place of the Pi
  reachable: boolean;
  problem: string;
  can: Record<string, "up" | "down" | "missing">;
  parts: Record<string, boolean>;
  recording: boolean;
  joystick: boolean;
  brake: boolean | null;
  clock_behind: number; // s
  job: Job;
}
export interface BenchBox { name: string; unit: string; max: number; default: number }
export interface BenchBoard {
  lines: string[];
  active: boolean;
  remaining: number; // s left of the run, as the bench node said last
  source: string; // who commands the board now: brake, bench, controls or none
  outcome: string; // how the last run ended: finished, stopped or "refused: why"
  checks: boolean; // it answers a sensor check
  seconds: number;
  boxes: BenchBox[]; // motor1 and motor2 duty, or input_velocity of an ODrive axis, sent as typed
}
export interface BenchState {
  blocker: string; // why no board takes a command: the bench node is not running
  brake: boolean | null;
  boards: Record<string, BenchBoard>;
}

const valid = (key: string | null | undefined): key is string => !!key && /^\d{1,5}:[^\s:]+$/.test(key);
const fragment = (hash: string) => new URLSearchParams(hash.replace(/^#/, ""));

/** The key in the address if there is one (and keeps it), else the one kept earlier. */
export function takeKey(hash: string, keep: Keep): string | null {
  const fresh = fragment(hash).get("launcher");
  try {
    if (valid(fresh)) {
      keep.setItem(KEEP, fresh);
      return fresh;
    }
    const old = keep.getItem(KEEP);
    return valid(old) ? old : null;
  } catch {
    return valid(fresh) ? fresh : null;
  }
}

/** The address fragment without the key, so that it does not stay in the address bar. */
export function withoutKey(hash: string): string {
  const rest = fragment(hash);
  rest.delete("launcher");
  return rest.size ? `#${rest}` : "";
}

/** A number typed into a field; the error names the field. */
export function readNumber(name: string, value: string): number {
  const text = value.trim();
  const number = text === "" ? NaN : Number(text);
  if (!Number.isFinite(number)) throw new Error(`${name}: '${text}' is not a number`);
  return number;
}

export class Launcher {
  /** The last answer of /api/state, and why there is none. */
  state: LaunchState | null = null;
  error = "";
  private busy = false;

  constructor(private key: string | null, private fetcher: typeof fetch = (...args) => fetch(...args)) {}

  get available(): boolean {
    return this.key !== null;
  }

  async call<T>(method: "GET" | "POST", path: string, body?: unknown): Promise<T> {
    if (!this.key) throw new Error(NOT_RUNNING);
    const [port, token] = this.key.split(/:(.*)/s);
    let reply: Response;
    try {
      reply = await this.fetcher(`http://127.0.0.1:${port}${path}`, {
        method,
        headers: { "X-Rover-Token": token, ...(body !== undefined && { "Content-Type": "application/json" }) },
        body: body === undefined ? undefined : JSON.stringify(body),
      });
    } catch {
      throw new Error(NOT_RUNNING);
    }
    let data: { error?: unknown } = {};
    try {
      data = await reply.json();
    } catch {
      // no words came with it
    }
    if (!reply.ok) throw new Error(typeof data.error === "string" && data.error ? data.error : `The server answered ${reply.status}`);
    return data as T;
  }

  get<T>(path: string) {
    return this.call<T>("GET", path);
  }

  post<T = Record<string, never>>(path: string, body: unknown) {
    return this.call<T>("POST", path, body);
  }

  /** Reads /api/state; a call that is still going is not repeated. */
  async refresh(): Promise<void> {
    if (!this.key || this.busy) return;
    this.busy = true;
    try {
      this.state = await this.get<LaunchState>("/api/state");
      this.error = "";
    } catch (problem) {
      this.error = (problem as Error).message;
    } finally {
      this.busy = false;
    }
  }
}
