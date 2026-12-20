// What the page may ask the rover to do, through the server of `rover up`: drive, navigate, switch
// between the keys and the joystick. Without that server the old way over the bridge is kept.
import type { Launcher } from "./launcher";

export type DriveKey = "forward" | "back" | "left" | "right";
export interface Held { keys: DriveKey[]; boost: boolean; scale: number; stop: boolean }
type Place = [x: number, y: number, yaw: number]; // m, m, rad on the map

/** Sends the held keys, one request at a time. While one is under way only the newest state waits,
 * so a release is never overtaken by an older press. */
export class KeySender {
  private waiting: Held | null = null;
  private busy = false;

  /** `failed` hears the reason, once until it works again. */
  constructor(private launcher: Pick<Launcher, "post">, private failed: (reason: string) => void) {}
  private said = "";

  send(held: Held): void {
    // a stop that waits must not be lost to a later state without one
    this.waiting = { ...held, stop: held.stop || !!this.waiting?.stop };
    if (!this.busy) void this.run();
  }

  private async run(): Promise<void> {
    this.busy = true;
    while (this.waiting) {
      const next = this.waiting;
      this.waiting = null;
      try {
        await this.launcher.post("/api/drive", next);
        this.said = "";
      } catch (error) {
        const reason = (error as Error).message;
        if (reason !== this.said) this.failed(reason);
        this.said = reason;
      }
    }
    this.busy = false;
  }
}

/** Navigation through the server. */
export class NavRemote {
  constructor(private launcher: Pick<Launcher, "post">) {}
  goal(point: Place) {
    return this.launcher.post("/api/nav/goal", { point });
  }
  route(points: Place[]) {
    return this.launcher.post("/api/nav/route", { points });
  }
  async cancel(): Promise<boolean> {
    return (await this.launcher.post<{ cancelled: boolean }>("/api/nav/cancel", {})).cancelled;
  }
}
