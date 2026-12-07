// A countdown the operator sets in minutes.

export class Countdown {
  private left = 0; // ms still to go when paused
  private end: number | undefined; // set while running
  private started = false;

  constructor(private now: () => number) {}

  get state(): "idle" | "running" | "paused" | "done" {
    if (!this.started) return "idle";
    if (this.remaining() <= 0) return "done";
    return this.end === undefined ? "paused" : "running";
  }

  /** Seconds to go. */
  remaining(): number {
    return Math.max(0, this.end === undefined ? this.left : this.end - this.now()) / 1000;
  }

  /** Start with this many minutes, or carry on after a pause (then `minutes` is not used). */
  start(minutes: number): void {
    if (!this.started) {
      if (!(minutes > 0)) return;
      this.left = minutes * 60000;
      this.started = true;
    }
    this.end ??= this.now() + this.left;
  }

  pause(): void {
    if (this.end === undefined) return;
    this.left = this.end - this.now();
    this.end = undefined;
  }

  /** To hand to another window, which shares the clock `now` reads. */
  save(): string {
    return JSON.stringify([this.left, this.end ?? null, this.started]);
  }

  load(saved: string | null): void {
    try {
      const [left, end, started] = JSON.parse(saved ?? "") as [number, number | null, boolean];
      this.left = Number(left) || 0;
      this.end = typeof end === "number" ? end : undefined;
      this.started = !!started;
    } catch {
      this.reset();
    }
  }

  reset(): void {
    this.started = false;
    this.end = undefined;
    this.left = 0;
  }
}
