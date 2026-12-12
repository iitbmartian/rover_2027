// Latest value of each topic and when it arrived. Screens read it once per frame.
import type { DataSource } from "./source";

export interface Event { time: Date; text: string; level: "info" | "warn" | "bad" }

export class Store {
  private values = new Map<string, { msg: unknown; at: number }>();
  private newest = -Infinity;
  readonly events: Event[] = [];

  constructor(source: DataSource, topics: string[], private now: () => number) {
    for (const topic of topics) {
      source.subscribe(topic, (msg) => {
        this.newest = this.now();
        this.values.set(topic, { msg, at: this.newest });
      });
    }
  }

  get<T>(topic: string): T | undefined {
    return this.values.get(topic)?.msg as T | undefined;
  }

  /** Seconds since the last message on the topic, Infinity if there was none. */
  age(topic: string): number {
    const value = this.values.get(topic);
    return value ? (this.now() - value.at) / 1000 : Infinity;
  }

  /** Seconds since any message at all. */
  silence(): number {
    return (this.now() - this.newest) / 1000;
  }

  log(text: string, level: Event["level"] = "info"): void {
    this.events.unshift({ time: new Date(), text, level });
    this.events.length = Math.min(this.events.length, 50);
  }
}
