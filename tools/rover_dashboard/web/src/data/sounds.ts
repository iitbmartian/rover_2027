// Which sound the state of the rover asks for. The panel has the same rules in sound_watch.py.
import { parse } from "yaml";
import soundsText from "../../../../../configs/stack/sounds.yaml?raw";

export interface SoundBook {
  volume: number;
  link_lost_after: number;
  asked_for: number;
  page_alive: number;
  battery_low: number;
  sounds: Record<string, { tones: [number, number][]; again?: number }>; // the most important first
}
export const book = parse(soundsText) as SoundBook;

/** What is known now. Undefined, or a name left out, is not known: it keeps what it was before. */
export interface Heard {
  silence: number; // s since the last message, Infinity before the first
  brake?: boolean;
  boards: [string, boolean][]; // true: lost
  healthBad?: boolean;
  volts?: number; // of the battery
  processes: [string, boolean][]; // true: up
  failure: string; // the last failed start or stop
  stopping: boolean; // a person stops something now
  stopped: boolean; // the rover answers and runs nothing
  bench: string[]; // the boards that run
}

/** The most important of some sounds. */
export const first = (names: Set<string>, from = book) => Object.keys(from.sounds).find((name) => names.has(name));

/** Compares each look with the one before and names the sounds. now: in seconds. */
export class SoundWatch {
  private brake?: boolean;
  private healthBad?: boolean;
  private boards = new Map<string, boolean>();
  private processes = new Map<string, boolean>();
  private played = new Map<string, number>();
  private failure?: string;
  private bench: string[] = [];
  private lost = false;
  private quiet = false;
  private askedAt = -Infinity;

  constructor(private now: () => number, private book: SoundBook) {}

  look(heard: Heard): Set<string> {
    const now = this.now();
    const names = new Set<string>();
    if (heard.stopping) this.askedAt = now;
    const asked = now - this.askedAt <= this.book.asked_for;
    this.link(heard, asked || heard.stopped, now, names);
    for (const [name, lost] of heard.boards) {
      const before = this.boards.get(name);
      if (before !== undefined && before !== lost) names.add(lost ? "board_lost" : "board_back");
      this.boards.set(name, lost);
    }
    this.programs(heard, asked, names);
    this.levels(heard, now, names);
    return names;
  }

  private link({ silence }: Heard, asked: boolean, now: number, names: Set<string>) {
    if (silence === Infinity) return;
    const lost = silence > this.book.link_lost_after;
    if (lost && (!this.lost || asked)) this.quiet = asked; // the stack was stopped: silence is what was asked for
    if (this.lost && !lost && !this.quiet) names.add("link_back");
    this.lost = lost;
    if (lost && !this.quiet && this.due("link_lost", now)) names.add("link_lost");
  }

  /** True once in each `again` of a sound that lasts, however often it comes and goes. */
  private due(name: string, now: number): boolean {
    if (now - (this.played.get(name) ?? -Infinity) < this.book.sounds[name].again!) return false;
    this.played.set(name, now);
    return true;
  }

  private programs(heard: Heard, asked: boolean, names: Set<string>) {
    if (this.failure !== undefined && heard.failure && heard.failure !== this.failure) names.add("process_failed");
    this.failure = heard.failure;
    if (this.lost && !this.quiet) return; // without the link nothing is known of them
    for (const [name, up] of heard.processes) {
      const before = this.processes.get(name);
      if (before !== undefined && before !== up && (up || !(asked || this.quiet))) names.add(up ? "process_up" : "process_failed");
      this.processes.set(name, up);
    }
  }

  private levels({ brake, healthBad, volts, bench }: Heard, now: number, names: Set<string>) {
    if (brake !== undefined) {
      if (this.brake !== undefined && this.brake !== brake) names.add(brake ? "brake_on" : "brake_off");
      this.brake = brake;
    }
    if (healthBad !== undefined) {
      if (healthBad && this.healthBad === false) names.add("health_bad");
      this.healthBad = healthBad;
    }
    if (volts !== undefined && volts < this.book.battery_low && this.due("battery_low", now)) names.add("battery_low");
    if (bench.some((board) => !this.bench.includes(board))) names.add("bench_start");
    else if (this.bench.length && !bench.length) names.add("bench_stop");
    this.bench = bench;
  }
}
