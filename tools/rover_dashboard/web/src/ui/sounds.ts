// The sound button of the top bar, and the player behind it.
import type { Launcher } from "../data/launcher";
import { book, first, type Heard, SoundWatch } from "../data/sounds";
import { button, text } from "./dom";

const EDGE = 0.005; // s to rise and fall: a tone cut off at once clicks
const LOOK = 200; // ms. A timer, not the frames: a hidden tab draws none and must still sound

/** One sound at a time; a more important one cuts the other short. */
export class SoundPlayer {
  private audio?: AudioContext;
  private playing?: { name: string; end: number; out: GainNode };

  /** A browser plays nothing before the person has clicked or typed. */
  get ready(): boolean {
    return this.audio?.state === "running";
  }

  unlock(): void {
    this.audio ??= new AudioContext();
    if (this.audio.state !== "running") this.audio.resume().catch(() => {});
  }

  play(name: string): void {
    const audio = this.audio;
    if (!audio || !this.ready) return;
    const now = audio.currentTime;
    if (this.playing && now < this.playing.end) {
      if (first(new Set([name, this.playing.name])) === this.playing.name) return;
      this.playing.out.disconnect();
    }
    const out = audio.createGain();
    out.gain.value = 0;
    out.connect(audio.destination);
    let at = now + 0.01;
    for (const [hz, seconds] of book.sounds[name].tones) {
      if (hz) {
        const tone = audio.createOscillator();
        tone.frequency.value = hz;
        tone.connect(out);
        out.gain.setValueAtTime(0, at);
        out.gain.linearRampToValueAtTime(book.volume, at + EDGE);
        out.gain.setValueAtTime(book.volume, at + seconds - EDGE);
        out.gain.linearRampToValueAtTime(0, at + seconds);
        tone.start(at);
        tone.stop(at + seconds);
      }
      at += seconds;
    }
    this.playing = { name, end: at, out };
  }
}

/** The button. Only one window of this browser plays, and while one does the panel here is quiet. */
export function soundSwitch(launcher: Launcher, benchShown: () => boolean, heard: () => Heard) {
  const player = new SoundPlayer();
  const watch = new SoundWatch(() => performance.now() / 1000, book);
  let off = localStorage.getItem("sounds") === "off";
  let mine = !navigator.locks; // without locks (a page over the network) every window plays
  let asked = false, said = -Infinity;

  const unlock = () => {
    player.unlock();
    if (asked || !navigator.locks) return;
    asked = true;
    navigator.locks.request("rover-sounds", () => {
      mine = true;
      return new Promise(() => {}); // kept until this window closes
    }).catch(() => (mine = true));
  };
  const root = button("", () => {
    if (!player.ready && !off) return unlock();
    unlock();
    off = !off;
    localStorage.setItem("sounds", off ? "off" : "on");
  }, "sound");
  for (const kind of ["pointerdown", "keydown"])
    addEventListener(kind, (event) => root.contains(event.target as Node) || unlock());
  addEventListener("storage", (event) => {
    if (event.key === "sounds") off = event.newValue === "off";
  });

  setInterval(() => {
    text(root, off ? "Sound off" : player.ready ? "Sound on" : "Click for sound");
    root.classList.toggle("off", off || !player.ready);
    const name = first(watch.look(heard()));
    if (!mine || !(player.ready || off)) return;
    if (name && !off) player.play(name);
    // off counts too: who silences the page does not want the panel to take over
    if (launcher.available && performance.now() - said > (book.page_alive * 1000) / 3) {
      said = performance.now();
      launcher.post("/api/sounds", { bench: benchShown() }).catch(() => {});
    }
  }, LOOK);
  return root;
}
